#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/dma.h"
#include "FreeRTOS.h"
#include "task.h"
#include "math.h"
#include "semphr.h"
#include "hardware/adc.h"

// CONFIG MACROS
#define ENABLE_DEBUG_MODE 1
#define USE_HANN 0
#if ENABLE_DEBUG_MODE
    #define NDEBUG
#endif
#if defined(NDEBUG)
    #define configASSERT( x ) ((void)0)
#else
    #define configASSERT( x ) \
        if( ( x ) == 0 ) { \
            printf("ASSERTION FAILED: %s, file %s, line %d\n", #x, __FILE__, __LINE__); \
            __asm volatile("bkpt #0"); \
            while(1); \
        }
#endif

// IO MACROS
#define SPI_PORT spi0
#define CSN 1
#define SCK 2
#define MOSI 3
#define DC 12
#define RESET 13

#define ADC_PIN 26        // GPIO 26 = ADC0
#define ADC_CHANNEL 0

// NUM MACROS
#define SAMPLE_RATE 44100 // Target Hz

// SCREEN MACROS
#define HEIGHT 128
#define WIDTH 160
#define BYTES_PER_PIXEL 2
#define WINDOW_SIZE 160

// ADC MACROS
#define ADC_RING_BITS 10  // 512 * sizeof(uint16_t) = 1024 bytes
#define ADC_RING_SIZE (1 << (ADC_RING_BITS - 1))
#define DRUM_BUFFER_SIZE SAMPLE_RATE*2

// DOUBLE BUFFER & SYNC OBJECTS
typedef uint8_t (*frame_buf_ptr_t)[HEIGHT][BYTES_PER_PIXEL];

static uint8_t buf_a[WIDTH][HEIGHT][BYTES_PER_PIXEL];
static uint8_t buf_b[WIDTH][HEIGHT][BYTES_PER_PIXEL];
volatile frame_buf_ptr_t front_buf = buf_a; // Read by SPI DMA
volatile frame_buf_ptr_t back_buf  = buf_b; // Written by frame_buf_task

//FREERTOS OBJECTS
SemaphoreHandle_t spi_mtx;
SemaphoreHandle_t dma_sema;
SemaphoreHandle_t can_draw_sema;
TaskHandle_t spi_handle;
BaseType_t xHigherPriorityTaskWoken;

uint8_t zero_buf[HEIGHT * BYTES_PER_PIXEL] = {0};
int spi_dma_chan;

// Rotation Variables
volatile float rot_x = 0.0f;
volatile float rot_y = 0.0f;
volatile float rot_z = 0.0f;
volatile int8_t dir_x = 1;
volatile int8_t dir_y = 1;

volatile uint32_t debug_frame_counter = 0;
volatile float debug_current_angle_x = 0.0f;
volatile float debug_current_angle_y = 0.0f;

#define ROTATION_SPEED_PER_FRAME 0.05f

// OSCILLOSCOPE RING BUFFER & SYNTH PALETTE (RGB565)
#define RING_SIZE 512 // Power of 2 for fast bitmask wrap (& 511)
#define COL_GRID  0x18E3 // Subtle dark slate
#define COL_AXIS  0x3186 // Center axis gray
#define COL_TRACE 0xB1FD // Bright synth cyan
#define COL_GLOW  0x228A // Dimmer cyan for vertical fill
#define COL_LOCK  0x07E0 // Green trigger lock indicator
#define COL_PEAK  0xFD20 // Amber peak-fallback indicator
#define COL_AUTO  0x7BEF // Gray auto/free-run indicator
#define COL_CLIP  0xF800 // Red headroom clip bar

typedef enum {
    TRIG_LOCK = 0,
    TRIG_PEAK = 1,
    TRIG_AUTO = 2
} trig_mode_t;

volatile int8_t audio_ring[RING_SIZE]; // Signed samples (-56 to +56 fit inside HUD)
volatile uint16_t ring_write_idx = 0;

// DMA ring addressing requires alignment to the ring's byte size.
uint16_t adc_ring[ADC_RING_SIZE] __attribute__((aligned(1 << ADC_RING_BITS)));
static int adc_dma_chan;
float average = 0;
#define DRUM_BUFFER_SIZE (SAMPLE_RATE * 2)
int8_t drum_buffer[DRUM_BUFFER_SIZE];// LINEAR ALGEBRA STRUCTS

typedef struct {
    int8_t x;
    int8_t y;
} point_t;

typedef struct {
    int8_t x;
    int8_t y;
    int8_t z;
} point3d_t;

// TASKS
void spi_task(void *pvParams);
void frame_buf_task(void *pvParams);
void button_task(void *pvParams);
#if ENABLE_DEBUG_MODE
void debug_diagnostic_task(void *pvParams);
#endif

// INTERRUPT CALLBACKS
void __isr spi_dma_callback(void);
void __isr adc_dma_callback(void);

// SPI DISPLAY HELPERS
void send_command(uint8_t cmd);
void send_data(uint8_t* data, size_t length);
void write_frame_buffer(uint8_t frame_buffer[WIDTH][HEIGHT][BYTES_PER_PIXEL]);
void set_address_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);

// SETUP FUNCTIONS
void spi_dma_init(void);
void gpio_setup(void);
void adc_dma_init(void);
void drum_buffer_init(void);

// BASIC DRAWING FUNCTIONS
void draw_pixel(point_t point, uint16_t val, uint8_t dst_buf[WIDTH][HEIGHT][BYTES_PER_PIXEL]);
void draw_line(point_t p0, point_t p1, uint8_t dst_buf[WIDTH][HEIGHT][BYTES_PER_PIXEL], uint16_t val);

// 3D LINEAR ALGEBRA FUNCTIONS
point3d_t rotate3d_x(point3d_t p3, float theta);
point3d_t rotate3d_y(point3d_t p3, float theta);
point3d_t rotate3d_z(point3d_t p3, float theta);

// ANIMATIONS
void draw_cube(void);
static void draw_synth_hud(trig_mode_t mode, bool clipped, uint8_t dst_buf[WIDTH][HEIGHT][BYTES_PER_PIXEL]);
void render_waveform_hann(const int8_t samples[WIDTH], uint8_t dst[WIDTH][HEIGHT][BYTES_PER_PIXEL]);
void draw_oscilloscope_hann(void);

// DATA FUNCS
void read_adc_ring_slice(int8_t out_slice[WINDOW_SIZE]);
void read_drum_slice(int8_t out_slice[WINDOW_SIZE]);
void capture_random_160_samples(int8_t out_slice[WIDTH]);

// MAIN FUNC
int main(void) {
    stdio_init_all();
    gpio_setup();
    spi_dma_init();
    adc_dma_init();
    drum_buffer_init();

    spi_mtx = xSemaphoreCreateMutex();
    can_draw_sema = xSemaphoreCreateBinary();
    configASSERT(spi_mtx != NULL && can_draw_sema != NULL);

    int status;
    status = xTaskCreate(spi_task, "SPI_Task", 1024, NULL, 2, &spi_handle);
    configASSERT(status == pdPASS);

    status = xTaskCreate(frame_buf_task, "Frame_task", 512, NULL, 1, NULL);
    configASSERT(status == pdPASS);

    #if ENABLE_DEBUG_MODE
        status = xTaskCreate(debug_diagnostic_task, "DebugTask", 512, NULL, 0, NULL);
        configASSERT(status == pdPASS);
    #endif

    vTaskStartScheduler();
    while (true);
}

// TASK FUNCS
void spi_task(void *pvParams) {
    uint8_t buf = 0x05;
    spi_init(SPI_PORT, 20 * 1000 * 1000);
    spi_set_format(SPI_PORT, 8, 0, 1, SPI_MSB_FIRST);
    send_command(0x11);
    send_command(0x3a);
    send_data(&buf, 1);
    for (uint8_t i = 0; i < 160; i++) {
        send_data(zero_buf, sizeof(zero_buf));
    }
    send_command(0x29);

    while (true) {
        frame_buf_ptr_t temp = front_buf;
        front_buf = back_buf;
        back_buf = temp;

        xSemaphoreGive(can_draw_sema);

        write_frame_buffer((uint8_t (*)[HEIGHT][BYTES_PER_PIXEL])front_buf);
    }
}
void frame_buf_task(void *pvParams) {
    draw_oscilloscope_hann();
}
#if ENABLE_DEBUG_MODE
    void debug_diagnostic_task(void *pvParams) {
    absolute_time_t last_log_time = get_absolute_time();
    uint32_t last_frames = debug_frame_counter;

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        absolute_time_t now = get_absolute_time();
        int64_t elapsed_us = absolute_time_diff_us(last_log_time, now);
        last_log_time = now;

        uint32_t current_frames = debug_frame_counter;
        uint32_t frames_drawn = current_frames - last_frames;
        last_frames = current_frames;

        double elapsed_seconds = (double)elapsed_us / 1000000.0;
        float precise_fps = (elapsed_seconds > 0.0) ? (float)((double)frames_drawn / elapsed_seconds) : 0.0f;
        size_t free_heap = xPortGetFreeHeapSize();

        printf("\n--- RP2350 SYSTEM DIAGNOSTICS ---\n");
        printf("Performance Metrics  : %.2f FPS (Actual Window: %.3f sec)\n", precise_fps, (float)elapsed_seconds);
        printf("Free Memory Heap     : %u Bytes\n", free_heap);
        printf("Current Angular State: X: %.2f rad | Y: %.2f rad\n", debug_current_angle_x, debug_current_angle_y);
        printf("Hardware Input Vector: DirX: %d | DirY: %d\n", dir_x, dir_y);
        printf("Average window value: %f", average);
    }
}
#endif

// ANIMATION FUNCS
void draw_cube(void){
    uint16_t offset = 0xb1fd;
    #define COL_RED    0xF800
    #define COL_YELLOW 0xFFE0
    #define COL_BLUE   0x001F
    static float local_rot_x = 0.0f;
    static float local_rot_y = 0.0f;

    while (true) {
        // Wait until spi_task swaps buffers and frees back_buf for drawing
        if (xSemaphoreTake(can_draw_sema, portMAX_DELAY) == pdTRUE) {
            uint8_t (*dst)[HEIGHT][BYTES_PER_PIXEL] = (uint8_t (*)[HEIGHT][BYTES_PER_PIXEL])back_buf;

            memset(dst, 0, HEIGHT * WIDTH * BYTES_PER_PIXEL);
            local_rot_x += (dir_x * ROTATION_SPEED_PER_FRAME);
            local_rot_y += (dir_y * ROTATION_SPEED_PER_FRAME);

            #if ENABLE_DEBUG_MODE
                debug_frame_counter++;
                debug_current_angle_x = local_rot_x;
                debug_current_angle_y = local_rot_y;

                draw_line((point_t){0, -64}, (point_t){0, 63}, dst, 0x3186); // Axes
                draw_line((point_t){-80, 0}, (point_t){79, 0}, dst, 0x3186);
            #endif

            point3d_t points[8] = {
                {40, 40, -40},
                {40, -40, -40},
                {40, -40, 40},
                {40, 40, 40},
                {-40, 40, -40},
                {-40, -40, -40},
                {-40, -40, 40},
                {-40, 40, 40},
            };

            point3d_t p_points[8];
            for (int p = 0; p < 8; p++) {
                point3d_t p3d = points[p];
                p3d = rotate3d_x(p3d, local_rot_x);
                p3d = rotate3d_y(p3d, local_rot_y);
                p_points[p] = p3d;
            }
            for (int p = 0; p < 4; p++) {
                point3d_t p1 = p_points[p];
                point3d_t p2 = p_points[(p + 1) % 4];
                draw_line((point_t){p1.x, p1.y}, (point_t){p2.x, p2.y}, dst, COL_RED);
            }
            for (int p = 0; p < 4; p++) {
                point3d_t p1 = p_points[p + 4];
                point3d_t p2 = p_points[(p + 1) % 4 + 4];
                draw_line((point_t){p1.x, p1.y}, (point_t){p2.x, p2.y}, dst, COL_YELLOW);
            }
            for (int p = 0; p < 4; p++) {
                point3d_t p1 = p_points[p];
                point3d_t p2 = p_points[(p + 4) % 8];
                draw_line((point_t){p1.x, p1.y}, (point_t){p2.x, p2.y}, dst, COL_BLUE);
            }
        }
    }
}
static void draw_synth_hud(trig_mode_t mode, bool clipped, uint8_t dst_buf[WIDTH][HEIGHT][BYTES_PER_PIXEL]) {
    // Center 0V axis & vertical trigger crosshair
    draw_line((point_t){-80, 0}, (point_t){79, 0}, dst_buf, COL_AXIS);
    draw_line((point_t){0, -54}, (point_t){0, 54}, dst_buf, COL_GRID);

    // Center inflection target diamond around (0, 0)
    draw_line((point_t){0, -3}, (point_t){3, 0}, dst_buf, COL_LOCK);
    draw_line((point_t){3, 0}, (point_t){0, 3}, dst_buf, COL_LOCK);
    draw_line((point_t){0, 3}, (point_t){-3, 0}, dst_buf, COL_LOCK);
    draw_line((point_t){-3, 0}, (point_t){0, -3}, dst_buf, COL_LOCK);

    // Top-left trigger status pill (Green = LOCK, Amber = PEAK, Gray = AUTO)
    uint16_t badge_col = (mode == TRIG_LOCK) ? COL_LOCK :
                         (mode == TRIG_PEAK) ? COL_PEAK : COL_AUTO;
    for (int8_t y = -60; y <= -57; y++) {
        draw_line((point_t){-76, y}, (point_t){-62, y}, dst_buf, badge_col);
    }

    // Top & bottom headroom clip rails
    uint16_t rail_col = clipped ? COL_CLIP : COL_GRID;
    draw_line((point_t){-80, -55}, (point_t){79, -55}, dst_buf, rail_col);
    draw_line((point_t){-80,  55}, (point_t){79,  55}, dst_buf, rail_col);
}
void render_waveform_hann(const int8_t samples[WIDTH], uint8_t dst[WIDTH][HEIGHT][BYTES_PER_PIXEL]) {
    #if USE_HANN
    static float hann_win[WIDTH];
    static bool hann_ready = false;
    if (!hann_ready) {
        for (int16_t sx = 0; sx < WIDTH; sx++) {
            float u = (float)sx / (float)(WIDTH - 1);
            hann_win[sx] = 0.5f * (1.0f - cosf(2.0f * M_PI * u));
        }
        hann_ready = true;
    }
    #endif

    bool clipped = false;
    int8_t max_amp = 0;
    int8_t prev_sig_y = 0;

    for (int16_t sx = 0; sx < WIDTH; sx++) {
        float val = (float)samples[sx];

        #if USE_HANN
        val *= hann_win[sx];
        #endif

        int8_t sig_y = (int8_t)(-val); // Invert so positive audio goes UP

        int8_t abs_y = (sig_y < 0) ? -sig_y : sig_y;
        if (abs_y > max_amp) max_amp = abs_y;

        if (sig_y <= -55 || sig_y >= 55) clipped = true;
        if (sig_y < -55) sig_y = -55;
        if (sig_y >  55) sig_y =  55;

        int8_t x = (int8_t)(sx - 80);

        if (sx > 0) {
            draw_line((point_t){(int8_t)(x - 1), prev_sig_y}, (point_t){x, sig_y}, dst, COL_TRACE);
        }

        prev_sig_y = sig_y;
    }

    // Derive HUD trigger badge from slice peak energy and draw HUD overlay
    trig_mode_t mode = (max_amp >= 45) ? TRIG_PEAK :
                       (max_amp >  4)  ? TRIG_LOCK : TRIG_AUTO;

    draw_synth_hud(mode, clipped, dst);
}
void draw_oscilloscope_hann(void) {
    int8_t sample_slice[WIDTH];
    while (true) {

        if (xSemaphoreTake(can_draw_sema, portMAX_DELAY) == pdTRUE) {

            uint8_t (*dst)[HEIGHT][BYTES_PER_PIXEL] =
                (uint8_t (*)[HEIGHT][BYTES_PER_PIXEL])back_buf;

            memset(dst, 0, HEIGHT * WIDTH * BYTES_PER_PIXEL);

            read_adc_ring_slice(sample_slice);

            render_waveform_hann(sample_slice, dst);
        }
    }
}

void read_adc_ring_slice(int8_t out_slice[WINDOW_SIZE]) {
    static float dc_estimate = 934.0f; //baseline estimate
    uintptr_t write_addr = dma_channel_hw_addr(adc_dma_chan)->write_addr;
    average = 0;

    uint16_t head_idx = ((write_addr - (uintptr_t)adc_ring) / sizeof(uint16_t)) & (ADC_RING_SIZE - 1);
    uint16_t start = (head_idx - WINDOW_SIZE) & (ADC_RING_SIZE - 1);

    for (int i = 0; i < WINDOW_SIZE; i++) {
        uint16_t raw =
            adc_ring[(start + i) & (ADC_RING_SIZE - 1)];

        average += raw;
        dc_estimate += 0.001f * ((float)raw - dc_estimate);

        // Remove estimated DC offset.
        float centered = (float)raw - dc_estimate;

        // Scale into display units.
        float scaled = centered * 55.0f / 2048.0f;

        if (scaled > 55.0f) scaled = 55.0f;
        if (scaled < -55.0f) scaled = -55.0f;

        out_slice[i] = (int8_t)scaled;
    }

    average /= WINDOW_SIZE;
}
void capture_random_160_samples(int8_t out_slice[WIDTH]) {
    for (int16_t i = 0; i < WIDTH; i++) {
        // Uniform random values in [-50, +50]
        out_slice[i] = (int8_t)((rand() % 101) - 50);
    }
}
void read_drum_slice(int8_t out_slice[WINDOW_SIZE]) {

    static uint16_t read_index = 0;

    for (int i = 0; i < WINDOW_SIZE; i++) {

        out_slice[i] = drum_buffer[read_index];

        read_index = (read_index + 1) % DRUM_BUFFER_SIZE;
    }
}
// ISR FUNCS
void __isr spi_dma_callback(void) {
    dma_hw->ints0 = 1 << spi_dma_chan;
    while (spi_is_busy(SPI_PORT));
    gpio_put(CSN, 1);
    xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(dma_sema, &xHigherPriorityTaskWoken);
    gpio_put(PICO_DEFAULT_LED_PIN, 0);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
void __isr adc_dma_callback(void) {

    dma_hw->ints1 = 1u << adc_dma_chan;

    // Reload transfer count and restart DMA.
    dma_channel_set_trans_count(
        adc_dma_chan,
        0xFFFFFFFF,
        true
    );
}

// SETUP FUNCS
void gpio_setup(void) {
    gpio_set_function(MOSI, GPIO_FUNC_SPI);
    gpio_set_function(SCK, GPIO_FUNC_SPI);
    gpio_init(DC);
    gpio_init(CSN);
    gpio_init(RESET);
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_set_dir(DC, GPIO_OUT);
    gpio_set_dir(CSN, GPIO_OUT);
    gpio_set_dir(RESET, GPIO_OUT);
    gpio_put(CSN, 1);
    gpio_put(RESET, 0);
    sleep_ms(100);
    gpio_put(RESET, 1);
    sleep_ms(100);
}
void spi_dma_init(void) {
    spi_dma_chan = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(spi_dma_chan);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_dreq(&c, spi_get_dreq(SPI_PORT, true));
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    dma_channel_set_irq0_enabled(spi_dma_chan, true);
    irq_set_exclusive_handler(DMA_IRQ_0, spi_dma_callback);
    irq_set_enabled(DMA_IRQ_0, true);
    dma_channel_configure(
        spi_dma_chan, &c,
        &spi_get_hw(SPI_PORT)->dr,
        NULL, 0, false
    );

    dma_sema = xSemaphoreCreateBinary();
    configASSERT(dma_sema != NULL);
}
void adc_dma_init(void) {
    adc_init();
    adc_gpio_init(ADC_PIN);
    adc_select_input(ADC_CHANNEL);

    adc_fifo_drain();

    adc_fifo_setup(
        true,   // Enable FIFO
        true,   // Enable DMA DREQ
        1,      // DREQ threshold: 1 sample
        false,  // No error bit
        false   // Keep full 12-bit samples
    );

    float clkdiv = (48000000.0f / SAMPLE_RATE) - 1.0f;
    adc_set_clkdiv(clkdiv);

    adc_dma_chan = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(adc_dma_chan);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_ADC);
    // Hardware circular addressing on WRITE address.
    // 10 bits = 1024 bytes = 512 uint16_t samples.
    channel_config_set_ring(&c, true, ADC_RING_BITS);
    dma_channel_set_irq1_enabled(adc_dma_chan, true);

    irq_set_exclusive_handler(DMA_IRQ_1, adc_dma_callback);
    irq_set_enabled(DMA_IRQ_1, true);

    dma_channel_configure(
        adc_dma_chan,
        &c,
        adc_ring,
        &adc_hw->fifo,
        0xFFFFFFFF,
        true
    );

    adc_run(true);
}
void drum_buffer_init(void) {
    const float kick_times[] = {
        0.0f, 0.45f, 0.85f, 1.0f, 1.45f, 1.75f
    };

    const float snare_times[] = {
        0.30f, 1.15f, 1.55f
    };

    const float hat_times[] = {
        0.15f, 0.40f, 0.65f, 0.95f,
        1.25f, 1.50f, 1.75f, 1.90f
    };

    uint32_t noise_state = 12345;

    for (int i = 0; i < DRUM_BUFFER_SIZE; i++) {
        float t = (float)i / SAMPLE_RATE;
        float sample = 0.0f;

        // KICK: original descending pitch, louder.
        for (int j = 0; j < 6; j++) {
            float age = t - kick_times[j];

            if (age >= 0.0f && age < 0.22f) {
                float phase = 2.0f * M_PI *
                    (55.0f * age +
                     2.5f * (1.0f - expf(-25.0f * age)));

                float envelope = expf(-20.0f * age);

                sample += sinf(phase) * envelope * 90.0f;
            }
        }

        // SNARE: original tonal/noise balance, louder.
        for (int j = 0; j < 3; j++) {
            float age = t - snare_times[j];

            if (age >= 0.0f && age < 0.16f) {
                float envelope = expf(-25.0f * age);

                float tone = sinf(2.0f * M_PI * 190.0f * age)
                           * envelope * 45.0f;

                noise_state ^= noise_state << 13;
                noise_state ^= noise_state >> 17;
                noise_state ^= noise_state << 5;

                float noise = ((float)(noise_state & 0xFFFF)
                              / 32767.5f) - 1.0f;

                sample += tone + noise * envelope * 7.0f;
            }
        }

        // HI-HAT: original short tone, slightly louder.
        for (int j = 0; j < 8; j++) {
            float age = t - hat_times[j];

            if (age >= 0.0f && age < 0.055f) {
                float envelope = expf(-65.0f * age);

                sample += sinf(2.0f * M_PI * 3500.0f * age)
                        * envelope * 14.0f;
            }
        }

        // Clamp to signed 8-bit range.
        if (sample > 127.0f) sample = 127.0f;
        if (sample < -128.0f) sample = -128.0f;

        drum_buffer[i] = (int8_t)sample;
    }
}

// SPI DISPLAY HELPER FUNCS
void set_address_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    send_command(0x2A);
    uint8_t col_data[] = {x0 >> 8, x0 & 0xFF, x1 >> 8, x1 & 0xFF};
    send_data(col_data, sizeof(col_data));

    send_command(0x2B);
    uint8_t row_data[] = {y0 >> 8, y0 & 0xFF, y1 >> 8, y1 & 0xFF};
    send_data(row_data, sizeof(row_data));

    send_command(0x2C);
}
void send_command(uint8_t cmd) {
    gpio_put(DC, 0);
    gpio_put(CSN, 0);
    spi_write_blocking(SPI_PORT, &cmd, 1);
    gpio_put(CSN, 1);
}
void send_data(uint8_t* data, size_t length) {
    gpio_put(DC, 1);
    gpio_put(CSN, 0);
    spi_write_blocking(SPI_PORT, data, length);
    gpio_put(CSN, 1);
}
void write_frame_buffer(uint8_t frame_buffer[WIDTH][HEIGHT][BYTES_PER_PIXEL]) {
    int status = xSemaphoreTake(spi_mtx, portMAX_DELAY);
    configASSERT(status == pdTRUE);

    set_address_window(0, 0, 127, 159);
    gpio_put(DC, 1);
    dma_channel_set_read_addr(spi_dma_chan, frame_buffer, false);
    dma_channel_set_trans_count(spi_dma_chan, 128 * 160 * 2, false);
    gpio_put(CSN, 0);
    gpio_put(PICO_DEFAULT_LED_PIN, 1);
    dma_channel_start(spi_dma_chan);

    xSemaphoreTake(dma_sema, portMAX_DELAY);
    xSemaphoreGive(spi_mtx);
}

// DRAWING FUNCS
void draw_pixel(point_t point, uint16_t val, uint8_t dst_buf[WIDTH][HEIGHT][BYTES_PER_PIXEL]) {
    int16_t x = 80 + point.x;
    int16_t y = 64 + point.y;
    if (x >= 0 && x < WIDTH && y >= 0 && y < HEIGHT) {
        dst_buf[x][y][0] = (uint8_t)(val >> 8);
        dst_buf[x][y][1] = (uint8_t)(val & 0xFF);
    }
}
void draw_line(point_t p0, point_t p1, uint8_t dst_buf[WIDTH][HEIGHT][BYTES_PER_PIXEL], uint16_t val) {
    int16_t x0 = p0.x, y0 = p0.y;
    int16_t x1 = p1.x, y1 = p1.y;
    int16_t dx = abs(x1 - x0);
    int16_t sx = x0 < x1 ? 1 : -1;
    int16_t dy = -abs(y1 - y0);
    int16_t sy = y0 < y1 ? 1 : -1;
    int16_t err = dx + dy;

    while (1) {
        draw_pixel((point_t){(int8_t)x0, (int8_t)y0}, val, dst_buf);
        if (x0 == x1 && y0 == y1) break;

        int16_t e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

// LINALG FUNCS
point3d_t rotate3d_x(point3d_t p3, float theta) {
    float c = cosf(theta);
    float s = sinf(theta);
    return (point3d_t){
        p3.x,
        p3.y * c - p3.z * s,
        p3.y * s + p3.z * c
    };
}
point3d_t rotate3d_y(point3d_t p3, float theta) {
    float c = cosf(theta);
    float s = sinf(theta);
    return (point3d_t){
        p3.x * c + p3.z * s,
        p3.y,
        -p3.x * s + p3.z * c
    };
}
point3d_t rotate3d_z(point3d_t p3, float theta) {
    float c = cosf(theta);
    float s = sinf(theta);
    return (point3d_t){
        p3.x * c - p3.y * s,
        p3.x * s + p3.y * c,
        p3.z
    };
}