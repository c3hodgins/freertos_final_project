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
        // 1. Swap front and back buffer pointers
        frame_buf_ptr_t temp = front_buf;
        front_buf = back_buf;
        back_buf = temp;

        // 2. Wake frame_buf_task to draw the next cube frame into back_buf during DMA
        xSemaphoreGive(can_draw_sema);

        // 3. Stream the completed front_buf out over SPI0 DMA
        write_frame_buffer((uint8_t (*)[HEIGHT][BYTES_PER_PIXEL])front_buf);
    }
}

void frame_buf_task(void *pvParams) {
    uint16_t offset = 0xb1fd;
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
                draw_line((point_t){p1.x, p1.y}, (point_t){p2.x, p2.y}, dst, offset);
            }
            for (int p = 0; p < 4; p++) {
                point3d_t p1 = p_points[p + 4];
                point3d_t p2 = p_points[(p + 1) % 4 + 4];
                draw_line((point_t){p1.x, p1.y}, (point_t){p2.x, p2.y}, dst, offset);
            }
            for (int p = 0; p < 4; p++) {
                point3d_t p1 = p_points[p];
                point3d_t p2 = p_points[(p + 4) % 8];
                draw_line((point_t){p1.x, p1.y}, (point_t){p2.x, p2.y}, dst, offset);
            }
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

        printf("\n--- RP2040 SYSTEM DIAGNOSTICS ---\n");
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
    uint8_t x = 80 + point.x;
    uint8_t y = 64 + point.y;
    if (x >= 0 && x < WIDTH && y >= 0 && y < HEIGHT) {
        dst_buf[x][y][0] = (uint8_t)(val >> 8);
        dst_buf[x][y][1] = (uint8_t)(val & 0xFF);
    }
}

void draw_line(point_t p0, point_t p1, uint8_t dst_buf[WIDTH][HEIGHT][BYTES_PER_PIXEL], uint16_t val) {
    int8_t x0 = p0.x, y0 = p0.y;
    int8_t x1 = p1.x, y1 = p1.y;
    int dx = abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (1) {
        point_t curr = {(int8_t)x0, (int8_t)y0};
        draw_pixel(curr, val, dst_buf);
        if (x0 == x1 && y0 == y1) break;

        int e2 = 2 * err;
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