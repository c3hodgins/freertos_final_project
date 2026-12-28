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

#define ENABLE_DEBUG_MODE 1

#define SPI_PORT spi0
#define CSN 1
#define SCK 2
#define MOSI 3
#define DC 12
#define RESET 13

#define HEIGHT 128
#define WIDTH 160
#define BYTES_PER_PIXEL 2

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

// DOUBLE BUFFER & SYNC OBJECTS
typedef uint8_t (*frame_buf_ptr_t)[HEIGHT][BYTES_PER_PIXEL];

static uint8_t buf_a[WIDTH][HEIGHT][BYTES_PER_PIXEL];
static uint8_t buf_b[WIDTH][HEIGHT][BYTES_PER_PIXEL];
volatile frame_buf_ptr_t front_buf = buf_a; // Read by SPI DMA
volatile frame_buf_ptr_t back_buf  = buf_b; // Written by frame_buf_task

SemaphoreHandle_t spi_mtx;
SemaphoreHandle_t dma_sema;
SemaphoreHandle_t can_draw_sema;

TaskHandle_t spi_handle;
BaseType_t xHigherPriorityTaskWoken;

uint8_t zero_buf[HEIGHT * BYTES_PER_PIXEL] = {0};
int dma_tx_chan;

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

volatile int8_t audio_ring[RING_SIZE]; // Signed samples (-56 to +56 fit inside HUD)
volatile uint16_t ring_write_idx = 0;

typedef enum {
    TRIG_LOCK = 0,
    TRIG_PEAK = 1,
    TRIG_AUTO = 2
} trig_mode_t;

// LINEAR ALGEBRA STRUCTS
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
void __isr dma_callback(void);

// SPI DISPLAY HELPERS
void send_command(uint8_t cmd);
void send_data(uint8_t* data, size_t length);
void write_frame_buffer(uint8_t frame_buffer[WIDTH][HEIGHT][BYTES_PER_PIXEL]);
void set_address_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);

// SETUP FUNCTIONS
void dma_init(void);
void gpio_setup(void);

// BASIC DRAWING FUNCTIONS
void draw_pixel(point_t point, uint16_t val, uint8_t dst_buf[WIDTH][HEIGHT][BYTES_PER_PIXEL]);
void draw_line(point_t p0, point_t p1, uint8_t dst_buf[WIDTH][HEIGHT][BYTES_PER_PIXEL], uint16_t val);

// 3D LINEAR ALGEBRA FUNCTIONS
point3d_t rotate3d_x(point3d_t p3, float theta);
point3d_t rotate3d_y(point3d_t p3, float theta);
point3d_t rotate3d_z(point3d_t p3, float theta);

// ANIMATIONS
void draw_cube(void);

// MAIN FUNC
int main(void) {
    stdio_init_all();
    gpio_setup();
    dma_init();

    spi_mtx = xSemaphoreCreateMutex();
    can_draw_sema = xSemaphoreCreateBinary();
    configASSERT(spi_mtx != NULL && can_draw_sema != NULL);

    int status;
    status = xTaskCreate(spi_task, "SPI_Task", 1024, NULL, 2, &spi_handle);
    configASSERT(status == pdPASS);

    status = xTaskCreate(frame_buf_task, "Frame_task", 512, NULL, 1, NULL);
    configASSERT(status == pdPASS);

    // status = xTaskCreate(button_task, "ButtonTask", 256, NULL, 1, NULL);
    // configASSERT(status == pdPASS);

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

    //SIN WAVE
static void push_sine_samples(uint32_t frame_num) {
    static float phase = 0.0f;
    // Gently sweep frequency so you can see the trigger lock hold the inflection steady
    float freq_step = 0.14f + 0.05f * sinf((float)frame_num * 0.02f);

    for (int i = 0; i < 64; i++) {
        float val = 44.0f * sinf(phase);
        audio_ring[ring_write_idx] = (int8_t)val;
        ring_write_idx = (ring_write_idx + 1) & (RING_SIZE - 1);

        phase += freq_step;
        if (phase > 6.2831853f) phase -= 6.2831853f;
    }
}
    //DRUM WAVE
#define DRUM_LEN 1536 // 24 frames at 64 samples/frame (~0.39s cycle = ~152 BPM at 61 FPS)
static int8_t drum_wavetable[DRUM_LEN];
static bool drum_table_ready = false;

static void init_drum_wavetable(void) {
    float phase = 0.0f;
    const int active_len = 650; // Fast ~10-frame decay (~165 ms)

    for (int i = 0; i < DRUM_LEN; i++) {
        if (i < active_len) {
            float u = (float)i / (float)active_len;

            // Steep exponential dampening for a tight, punchy cutoff
            float env = expf(-8.5f * u);

            // Fast pitch drop from snappy high-mid (0.68 rad) down to punchy low (0.14 rad)
            float pitch_env = expf(-18.0f * u);
            float freq = 0.14f + 0.54f * pitch_env;
            phase += freq;

            // Gritty transient noise burst over the first 75 samples
            float grit = (i < 75) ? ((float)((rand() % 57) - 28) * (1.0f - (float)i / 75.0f)) : 0.0f;

            // Overdrive the core sine (2.2x gain) so the attack hard-clips into a crunchy square-ish wave
            float raw = (115.0f * env * sinf(phase)) + grit;

            // Subtle bit-crush step quantization (steps of 4) for extra digital crunch
            int16_t quantized = ((int16_t)raw / 4) * 4;

            // Hard clip at +/-54 so it stays just inside the +/-55 HUD rails
            if (quantized > 54) quantized = 54;
            if (quantized < -54) quantized = -54;

            drum_wavetable[i] = (int8_t)quantized;
        } else {
            // Crisp inter-beat silence (samples 650–1535)
            drum_wavetable[i] = 0;
        }
    }
    drum_table_ready = true;
}

static void push_drum_samples(void) {
    static uint16_t read_cursor = 0;

    if (!drum_table_ready) {
        init_drum_wavetable();
    }

    // 64 samples/frame -> 24 frames per beat (~152 BPM)
    for (int i = 0; i < 64; i++) {
        audio_ring[ring_write_idx] = drum_wavetable[read_cursor];
        ring_write_idx = (ring_write_idx + 1) & (RING_SIZE - 1);

        read_cursor++;
        if (read_cursor >= DRUM_LEN) {
            read_cursor = 0;
        }
    }
}

static uint16_t find_trigger_index(uint16_t head, trig_mode_t *mode_out) {
    // Search up to head - 40 so new hits don't sneak across half the screen before locking
    uint16_t search_len = 200;
    uint16_t start = (head - 240) & (RING_SIZE - 1);

    int8_t max_val = -128;
    uint16_t max_idx = (head - 80) & (RING_SIZE - 1);
    uint8_t quiet_count = 0;

    for (uint16_t i = 0; i < search_len; i++) {
        uint16_t idx  = (start + i) & (RING_SIZE - 1);
        uint16_t prev = (idx - 1) & (RING_SIZE - 1);
        uint16_t next = (idx + 1) & (RING_SIZE - 1);

        // 3-tap smoothed sidechain (filters out crunchy grit for rock-solid trigger lock)
        int16_t f0 = (audio_ring[(prev - 1) & (RING_SIZE - 1)] + audio_ring[prev] + audio_ring[idx]) / 3;
        int16_t f1 = (audio_ring[prev] + audio_ring[idx] + audio_ring[next]) / 3;

        if (f1 > max_val) {
            max_val = (int8_t)f1;
            max_idx = idx;
        }

        // Track quiet stretch before a drum hit (detects clean transient onset)
        if (abs(f0) < 6) {
            if (quiet_count < 255) quiet_count++;
        } else if (quiet_count >= 12 && f1 >= 12) {
            // Transient attack emerging from silence -> lock exact impact onset!
            *mode_out = TRIG_LOCK;
            return idx;
        } else if (abs(f0) > 18) {
            quiet_count = 0;
        }
    }

    // Continuous wave / decaying tail: lock on smoothed rising zero-crossing
    bool armed = false;
    for (uint16_t i = 0; i < 160; i++) {
        uint16_t idx  = (start + i) & (RING_SIZE - 1);
        uint16_t prev = (idx - 1) & (RING_SIZE - 1);
        int16_t f0 = (audio_ring[(prev - 1) & (RING_SIZE - 1)] + audio_ring[prev] + audio_ring[idx]) / 3;
        int16_t f1 = (audio_ring[prev] + audio_ring[idx] + audio_ring[(idx + 1) & (RING_SIZE - 1)]) / 3;

        if (f0 < -6) armed = true;
        if (armed && f0 <= 0 && f1 > 0) {
            *mode_out = TRIG_LOCK;
            return idx;
        }
    }

    // Asymmetric crest fallback
    if (max_val > 10) {
        *mode_out = TRIG_PEAK;
        return max_idx;
    }

    // Silence fallback
    *mode_out = TRIG_AUTO;
    return (head - 80) & (RING_SIZE - 1);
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

void draw_oscilloscope(void) {
    uint32_t local_frame = 0;

    while (true) {
        if (xSemaphoreTake(can_draw_sema, portMAX_DELAY) == pdTRUE) {
            uint8_t (*dst)[HEIGHT][BYTES_PER_PIXEL] = (uint8_t (*)[HEIGHT][BYTES_PER_PIXEL])back_buf;

            memset(dst, 0, HEIGHT * WIDTH * BYTES_PER_PIXEL);

            push_drum_samples();

            #if ENABLE_DEBUG_MODE
                debug_frame_counter++;
            #endif

            trig_mode_t mode;
            uint16_t trig_idx = find_trigger_index(ring_write_idx, &mode);
            bool clipped = false;
            int8_t prev_y = 0;

            for (int16_t sx = 0; sx < WIDTH; sx++) {
                uint16_t sample_idx = (trig_idx - 80 + sx) & (RING_SIZE - 1);
                int8_t y = -audio_ring[sample_idx];

                if (y <= -55 || y >= 55) clipped = true;
                if (y < -55) y = -55;
                if (y >  55) y =  55;

                int8_t x = (int8_t)(sx - 80);

                // Connected waveform trace only (vertical stem lines removed)
                if (sx > 0) {
                    draw_line((point_t){(int8_t)(x - 1), prev_y}, (point_t){x, y}, dst, COL_TRACE);
                }
                prev_y = y;
            }

            draw_synth_hud(mode, clipped, dst);
        }
    }
}

#define USE_HANN 1 // Set to 1 for Hann-windowed envelope, 0 for raw full-width signal

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

void draw_oscilloscope_hann(void) {
    // 16-step beat pattern (Kick on 1,5,9,13; Snare on 5,13)
    const uint8_t kick_steps[16]  = {1,0,0,0, 1,0,0,0, 1,0,0,0, 1,0,0,0};
    const uint8_t snare_steps[16] = {0,0,0,0, 1,0,0,0, 0,0,0,0, 1,0,0,0};

    #if USE_HANN
    // Precompute Hann window lookup table once before the RTOS loop
    float hann_win[WIDTH];
    for (int16_t sx = 0; sx < WIDTH; sx++) {
        float u = (float)sx / (float)(WIDTH - 1);
        hann_win[sx] = 0.5f * (1.0f - cosf(2.0f * M_PI * u));
    }
    #endif

    uint32_t frame_tick = 0;
    uint8_t step = 0;

    // Live oscillator & envelope state
    float wave_phase = 0.0f;
    float kick_env = 0.0f;
    float snare_env = 0.0f;

    while (true) {
        if (xSemaphoreTake(can_draw_sema, portMAX_DELAY) == pdTRUE) {
            uint8_t (*dst)[HEIGHT][BYTES_PER_PIXEL] = (uint8_t (*)[HEIGHT][BYTES_PER_PIXEL])back_buf;
            memset(dst, 0, HEIGHT * WIDTH * BYTES_PER_PIXEL);

            #if ENABLE_DEBUG_MODE
                debug_frame_counter++;
            #endif

            // --- A. TIMING & SEQUENCER CLOCK ---
            // At ~58 FPS (~17.2 ms/frame), 8 frames per 16th-note step ≈ 138 ms/step (~109 BPM)
            if ((frame_tick % 8) == 0) {
                if (kick_steps[step])  kick_env = 1.0f;
                if (snare_steps[step]) snare_env = 1.0f;
                step = (step + 1) & 15;
            }
            frame_tick++;

            // Per-frame exponential decay
            kick_env  *= 0.89f;
            snare_env *= 0.80f;

            // Advance internal wave phase
            wave_phase += 0.42f;
            if (wave_phase > 2.0f * M_PI) wave_phase -= 2.0f * M_PI;

            // Derive HUD trigger badge state from active drum envelopes
            trig_mode_t mode = (snare_env > 0.30f) ? TRIG_PEAK :
                               (kick_env  > 0.15f) ? TRIG_LOCK : TRIG_AUTO;
            bool clipped = false;

            // Zero-DC idle gate: completely flat at y = 0 when envelopes drop below threshold
            float combined_env = kick_env + (0.45f * snare_env);
            float vca_gain = (combined_env < 0.01f) ? 0.0f : combined_env;
            if (vca_gain > 1.25f) vca_gain = 1.25f;

            // --- B. SIGNAL MIXING ---
            int8_t prev_sig_y = 0;

            for (int16_t sx = 0; sx < WIDTH; sx++) {
                float u = (float)sx / (float)(WIDTH - 1);

                int8_t sig_y = 0;
                if (vca_gain > 0.0f) {
                    // Fundamental wave (3.5 cycles across screen) + 3rd harmonic overtone
                    float fundamental = sinf((u * 7.0f * M_PI) + wave_phase);
                    float harmonic    = 0.30f * sinf((u * 21.0f * M_PI) - (wave_phase * 1.5f)) * kick_env;

                    // High-frequency snare snap/grit scaled by snare envelope
                    float grit = (snare_env > 0.25f)
                                 ? (((float)((rand() % 31) - 15) / 100.0f) * snare_env)
                                 : 0.0f;

                    float mixed = ((fundamental + harmonic) * vca_gain) + grit;

                    #if USE_HANN
                    mixed *= hann_win[sx];
                    #endif

                    // Soft-clip saturation
                    if (mixed > 1.0f)  mixed = 1.0f - 0.15f * (mixed - 1.0f);
                    if (mixed < -1.0f) mixed = -1.0f - 0.15f * (mixed + 1.0f);

                    sig_y = (int8_t)(-48.0f * mixed);
                    if (sig_y <= -55 || sig_y >= 55) clipped = true;
                    if (sig_y < -55) sig_y = -55;
                    if (sig_y >  55) sig_y =  55;
                }

                int8_t x = (int8_t)(sx - 80);

                if (sx > 0) {
                    draw_line((point_t){(int8_t)(x - 1), prev_sig_y}, (point_t){x, sig_y}, dst, COL_TRACE);
                }

                prev_sig_y = sig_y;
            }

            // --- C. SYNTH HUD (Crosshair, Target Diamond, Trigger Pill, Clip Rails) ---
            draw_synth_hud(mode, clipped, dst);
        }
    }
}

void draw_oscilloscope_synth(void) {
    // 16-step beat pattern (Kick on 1,5,9,13; Snare on 5,13)
    const uint8_t kick_steps[16]  = {1,0,0,0, 1,0,0,0, 1,0,0,0, 1,0,0,0};
    const uint8_t snare_steps[16] = {0,0,0,0, 1,0,0,0, 0,0,0,0, 1,0,0,0};

    uint32_t frame_tick = 0;
    uint8_t step = 0;

    // Live oscillator & envelope state
    float scroll_phase = 0.0f; // Drives horizontal wave motion across frames
    float kick_env = 0.0f;     // Sub-bass VCA envelope (0.0 -> 1.0)
    float snare_env = 0.0f;    // High-frequency transient/ripple envelope (0.0 -> 1.0)

    while (true) {
        if (xSemaphoreTake(can_draw_sema, portMAX_DELAY) == pdTRUE) {
            uint8_t (*dst)[HEIGHT][BYTES_PER_PIXEL] = (uint8_t (*)[HEIGHT][BYTES_PER_PIXEL])back_buf;
            memset(dst, 0, HEIGHT * WIDTH * BYTES_PER_PIXEL);

            #if ENABLE_DEBUG_MODE
                debug_frame_counter++;
            #endif

            // --- A. TIMING & SEQUENCER CLOCK ---
            // At ~58 FPS (~17.2 ms/frame), 8 frames per 16th-note step ≈ 138 ms/step (~109 BPM)
            if ((frame_tick % 8) == 0) {
                if (kick_steps[step])  kick_env = 1.0f;
                if (snare_steps[step]) snare_env = 1.0f;
                step = (step + 1) & 15;
            }
            frame_tick++;

            // Per-frame exponential decay (~220 ms kick decay, ~120 ms snare decay)
            kick_env  *= 0.90f;
            snare_env *= 0.82f;

            // Advance horizontal phase each frame so the sawtooth flows smoothly left-to-right
            scroll_phase -= 0.035f;
            if (scroll_phase < 0.0f) scroll_phase += 1.0f;

            // Derive HUD trigger badge state from active drum envelopes
            trig_mode_t mode = (snare_env > 0.30f) ? TRIG_PEAK :
                               (kick_env  > 0.15f) ? TRIG_LOCK : TRIG_AUTO;
            bool clipped = false;

            // --- B. SIGNAL MIXING ACROSS 160 PIXELS ---
            int8_t prev_ref_y = 0;
            int8_t prev_sig_y = 0;

            for (int16_t sx = 0; sx < WIDTH; sx++) {
                float u = (float)sx / (float)WIDTH; // Screen X normalized: 0.0 -> 1.0

                // 1. Carrier Phase: 2.5 sawtooth cycles across screen + continuous scroll offset
                float cycles = (u * 2.5f) + scroll_phase;
                float frac = cycles - floorf(cycles); // Wraps cleanly 0.0 -> 1.0 every cycle

                // Curved synth sawtooth (-1.0 to +1.0)
                float saw = (2.0f * sqrtf(frac)) - 1.0f;

                // Ghost reference curve (unmodulated carrier at fixed 55% height)
                int8_t ref_y = (int8_t)(-24.0f * saw);

                // 2. Drum VCA Gain + Drive Modulation
                float vca_gain = 0.22f + (0.78f * kick_env) + (0.35f * snare_env);
                if (vca_gain > 1.25f) vca_gain = 1.25f;

                // 3. Harmonic Ripple (FM/additive overtone riding on the sawtooth slope)
                float ripple = 0.24f * sinf(cycles * 25.1327f); // 4x harmonic locked to saw phase

                // 4. Snare Grit (high-frequency noise burst during snare attack)
                float grit = (snare_env > 0.30f)
                             ? (((float)((rand() % 25) - 12) / 100.0f) * snare_env)
                             : 0.0f;

                // Mix carrier + harmonic ripple + transient grit, then scale by VCA envelope
                float mixed = ((saw + ripple) * vca_gain) + grit;

                // Soft-clip / overdrive saturation (simulates synth Drive knob)
                if (mixed > 1.0f)  mixed = 1.0f - 0.15f * (mixed - 1.0f);
                if (mixed < -1.0f) mixed = -1.0f - 0.15f * (mixed + 1.0f);

                int8_t sig_y = (int8_t)(-44.0f * mixed);
                if (sig_y <= -55 || sig_y >= 55) clipped = true;
                if (sig_y < -55) sig_y = -55;
                if (sig_y >  55) sig_y =  55;

                int8_t x = (int8_t)(sx - 80);

                if (sx > 0) {
                    draw_line((point_t){(int8_t)(x - 1), prev_sig_y}, (point_t){x, sig_y}, dst, COL_TRACE);
                }

                prev_ref_y = ref_y;
                prev_sig_y = sig_y;
            }

            // --- C. SYNTH HUD (Crosshair, Target Diamond, Trigger Pill, Clip Rails) ---
            draw_synth_hud(mode, clipped, dst);
        }
    }
}

// Renders 1 exact phase-locked cycle across all 160 pixels (zero horizontal drift)
void draw_single_cycle_scope(void) {
    const float sample_rate = 48000.0f;
    float freq_hz = 110.0f; // Fundamental pitch (can sweep across octaves!)
    float morph = 0.0f;

    while (true) {
        if (xSemaphoreTake(can_draw_sema, portMAX_DELAY) == pdTRUE) {
            uint8_t (*dst)[HEIGHT][BYTES_PER_PIXEL] = (uint8_t (*)[HEIGHT][BYTES_PER_PIXEL])back_buf;
            memset(dst, 0, HEIGHT * WIDTH * BYTES_PER_PIXEL);

            #if ENABLE_DEBUG_MODE
                debug_frame_counter++;
            #endif

            // Sweep pitch (80 Hz -> 440 Hz) and wavefold morph to demonstrate phase lock
            morph += 0.04f;
            freq_hz = 220.0f + 140.0f * sinf(morph * 0.35f);
            float fold_drive = 1.0f + 1.8f * (0.5f + 0.5f * sinf(morph));

            // Center crosshair axes (inflection pinned at x = 0)
            draw_line((point_t){0, -64}, (point_t){0, 63}, dst, COL_AXIS);
            draw_line((point_t){-80, 0}, (point_t){79, 0}, dst, COL_AXIS);

            int8_t prev_y = 0;
            for (int16_t sx = 0; sx < WIDTH; sx++) {
                // Normalized phase across 1 exact cycle: -0.5 -> +0.5 (rising zero-crossing at center x = 0)
                float phase = ((float)sx / (float)WIDTH) - 0.5f;
                float rad = phase * 6.2831853f;

                // Example wave: fundamental sine morphing into wavefolded harmonic
                float raw = sinf(rad) * fold_drive;
                // Wavefolder reflection at +/- 1.0
                if (raw > 1.0f)  raw = 2.0f - raw;
                if (raw < -1.0f) raw = -2.0f - raw;

                int8_t y = (int8_t)(-46.0f * raw);
                if (y < -55) y = -55;
                if (y >  55) y =  55;

                int8_t x = (int8_t)(sx - 80);
                if (sx > 0) {
                    draw_line((point_t){(int8_t)(x - 1), prev_y}, (point_t){x, y}, dst, COL_TRACE);
                }
                prev_y = y;
            }
        }
    }
}

void draw_drum_sampler(void) {
    if (!drum_table_ready) {
        init_drum_wavetable();
    }

    // 1. Pre-compute 160 min/max peak columns across the entire drum sample buffer
    int8_t col_min[WIDTH];
    int8_t col_max[WIDTH];
    const uint16_t samples_per_px = DRUM_LEN / WIDTH; // 1536 / 160 = 9 samples per column

    for (int16_t sx = 0; sx < WIDTH; sx++) {
        uint16_t start = sx * samples_per_px;
        int8_t cmin = 0;
        int8_t cmax = 0;

        for (uint16_t k = 0; k < samples_per_px; k++) {
            uint16_t idx = start + k;
            if (idx < DRUM_LEN) {
                int8_t v = drum_wavetable[idx];
                if (v < cmin) cmin = v;
                if (v > cmax) cmax = v;
            }
        }
        col_min[sx] = cmin;
        col_max[sx] = cmax;
    }

    uint16_t playhead_sample = 0;

    while (true) {
        if (xSemaphoreTake(can_draw_sema, portMAX_DELAY) == pdTRUE) {
            uint8_t (*dst)[HEIGHT][BYTES_PER_PIXEL] = (uint8_t (*)[HEIGHT][BYTES_PER_PIXEL])back_buf;
            memset(dst, 0, HEIGHT * WIDTH * BYTES_PER_PIXEL);

            #if ENABLE_DEBUG_MODE
                debug_frame_counter++;
            #endif

            // Advance playhead across the drum sample (64 samples/frame = ~152 BPM)
            playhead_sample += 64;
            if (playhead_sample >= DRUM_LEN) {
                playhead_sample = 0;
            }
            int16_t playhead_sx = (playhead_sample * WIDTH) / DRUM_LEN;

            // 2. Subtle center 0V axis & top/bottom headroom rails
            draw_line((point_t){-80, 0}, (point_t){79, 0}, dst, COL_AXIS);
            draw_line((point_t){-80, -55}, (point_t){79, -55}, dst, COL_GRID);
            draw_line((point_t){-80,  55}, (point_t){79,  55}, dst, COL_GRID);

            // 3. Draw the full attack-and-decay drum silhouette across all 160 columns
            for (int16_t sx = 0; sx < WIDTH; sx++) {
                int8_t x = (int8_t)(sx - 80);
                int8_t y_top = -col_max[sx]; // Positive peak goes UP
                int8_t y_bot = -col_min[sx]; // Negative peak goes DOWN

                if (y_top < -55) y_top = -55;
                if (y_bot >  55) y_bot =  55;

                // Highlight already-played portion in bright cyan, upcoming portion in dim slate
                uint16_t bar_col = (sx <= playhead_sx) ? COL_TRACE : COL_GLOW;
                draw_line((point_t){x, y_top}, (point_t){x, y_bot}, dst, bar_col);
            }

            // 4. Draw crisp vertical playhead sweep cursor
            int8_t px = (int8_t)(playhead_sx - 80);
            draw_line((point_t){px, -54}, (point_t){px, 54}, dst, COL_LOCK);
        }
    }
}

void button_task(void *pvParams) {
    const uint button_pins[] = {21, 22, 26, 27};
    for (int i = 0; i < 4; i++) {
        gpio_init(button_pins[i]);
        gpio_set_dir(button_pins[i], GPIO_IN);
        gpio_pull_up(button_pins[i]);
    }

    while (true) {
        if (!gpio_get(21))      dir_x = 1;
        else if (!gpio_get(27)) dir_x = -1;
        else                    dir_x = 0;

        if (!gpio_get(22))      dir_y = 1;
        else if (!gpio_get(26)) dir_y = -1;
        else                    dir_y = 0;

        vTaskDelay(pdMS_TO_TICKS(20));
    }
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
    }
}
#endif

// ISR FUNCS
void __isr dma_callback(void) {
    dma_hw->ints0 = 1 << dma_tx_chan;
    while (spi_is_busy(SPI_PORT));
    gpio_put(CSN, 1);
    xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(dma_sema, &xHigherPriorityTaskWoken);
    gpio_put(PICO_DEFAULT_LED_PIN, 0);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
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

void dma_init(void) {
    dma_tx_chan = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(dma_tx_chan);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_dreq(&c, spi_get_dreq(SPI_PORT, true));
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    dma_channel_set_irq0_enabled(dma_tx_chan, true);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_callback);
    irq_set_enabled(DMA_IRQ_0, true);
    dma_channel_configure(
        dma_tx_chan, &c,
        &spi_get_hw(SPI_PORT)->dr,
        NULL, 0, false
    );

    dma_sema = xSemaphoreCreateBinary();
    configASSERT(dma_sema != NULL);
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
    dma_channel_set_read_addr(dma_tx_chan, frame_buffer, false);
    dma_channel_set_trans_count(dma_tx_chan, 128 * 160 * 2, false);
    gpio_put(CSN, 0);
    gpio_put(PICO_DEFAULT_LED_PIN, 1);
    dma_channel_start(dma_tx_chan);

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