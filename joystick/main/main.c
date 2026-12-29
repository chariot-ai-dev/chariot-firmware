/* Force joystick firmware, ESP32-C3. Reads two HX711 (80 SPS, shared SCK), runs the pure logic
 * in ../logic (zero, plausibility, matrix, shaping, mode), sends JOY_STATE frames at 100 Hz on
 * UART1 to the R5F (docs/JOYSTICK-FRAME.md) and offers a text console on the USB port. */
#include <string.h>
#include "app.h"
#include "board.h"
#include "hx711.h"
#include "ws2812.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/task.h"
#include "freertos/queue.h"

joy_core_t g_core;
SemaphoreHandle_t g_lock;
volatile bool g_stream;
volatile int g_stream_div = 10;
volatile bool g_log;
bool g_cal_refused;
joy_status_t g_r5f;
volatile uint32_t g_r5f_ms;
joy_state_t g_last;
static QueueHandle_t s_streamq;
typedef struct { uint32_t t; int32_t a, b; uint32_t dropped; bool grip; } raw_t;
static QueueHandle_t s_rawq;

uint32_t app_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* ms since the last R5F_STATUS, UINT32_MAX = never. The stamp is read before the time: the other
 * way round, a status arriving in between would wrap the age. */
uint32_t r5f_age_ms(void)
{
    uint32_t t = g_r5f_ms;
    return t ? app_ms() - t : UINT32_MAX;
}

/* ---- calibration in NVS ---- */
int cal_load(joy_cal_t *cal)
{
    nvs_handle_t h; size_t n = sizeof *cal;
    if (nvs_open("joy", NVS_READONLY, &h) != ESP_OK) return -1;
    esp_err_t e = nvs_get_blob(h, "cal", cal, &n);
    nvs_close(h);
    return (e == ESP_OK && n == sizeof *cal && cal->valid) ? 0 : -1;
}
int cal_save(const joy_cal_t *cal)
{
    if (!joy_cal_usable(cal)) return -1;     /* keep what is stored */
    nvs_handle_t h;
    if (nvs_open("joy", NVS_READWRITE, &h) != ESP_OK) return -1;
    esp_err_t e = nvs_set_blob(h, "cal", cal, sizeof *cal);
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e == ESP_OK ? 0 : -1;
}
int cal_erase(void)
{
    nvs_handle_t h;
    if (nvs_open("joy", NVS_READWRITE, &h) != ESP_OK) return -1;
    nvs_erase_key(h, "cal"); nvs_commit(h); nvs_close(h);
    return 0;
}

/* ---- HX711 reader: polls DOUT every 1 ms, reads both chips when both are ready ---- */
static void hx_task(void *arg)
{
    esp_task_wdt_add(NULL);
    for (;;) {
        if (hx711_both_ready()) {
            int32_t a, b;
            hx711_read_both(&a, &b);
            uint32_t t = app_ms();
            xSemaphoreTake(g_lock, portMAX_DELAY);
            joy_core_sample(&g_core, 0, a, t);
            joy_core_sample(&g_core, 1, b, t);
            xSemaphoreGive(g_lock);
            static uint32_t dropped;
            if (g_log) {
                raw_t r = { .t = t, .a = a, .b = b, .dropped = dropped, .grip = gpio_get_level(PIN_GRIP) == 1 };
                if (xQueueSend(s_rawq, &r, 0) != pdTRUE) dropped++;   /* never wait for USB */
            } else dropped = 0;
        }
        esp_task_wdt_reset();
        vTaskDelay(1);            /* 1 ms at CONFIG_FREERTOS_HZ=1000 */
    }
}

static int16_t clamp16(float v, float lo, float hi)
{
    if (v < lo) v = lo;
    if (v > hi) v = hi;
    return (int16_t)(v < 0 ? v - 0.5f : v + 0.5f);
}

static void led_update(const joy_out_t *o, uint32_t now)
{
    static const uint8_t col[3][3] = { { 0, 255, 0 }, { 255, 140, 0 }, { 0, 80, 255 } }; /* FWD BACK PIVOT */
    bool blink = (now / 250) & 1;
    if (o->flags & JOY_F_FAULT) { ws2812_set(blink ? 255 : 0, 0, 0); return; }
    if (o->flags & JOY_F_MODE_REJECTED) { ws2812_set(blink ? 200 : 0, blink ? 200 : 0, blink ? 200 : 0); return; }
    if (o->flags & JOY_F_ZEROING) { ws2812_set(20, 20, 20); return; }
    bool r5f_fresh = r5f_age_ms() < 1000;
    if (r5f_fresh && (g_r5f.state & (JOY_S_REMOTE_STOP | JOY_S_ESTOP_OPEN))) {   /* chair stopped from outside */
        ws2812_set(blink ? 200 : 40, 0, blink ? 200 : 40); return;
    }
    if (r5f_fresh && (o->flags & JOY_F_GRIP) && (g_r5f.state & JOY_S_NEED_NEUTRAL) && blink) {
        ws2812_set(0, 0, 0); return;                                          /* blink: let go of the stick */
    }
    int div = (o->flags & JOY_F_GRIP) ? 1 : 8;          /* dim while the hand is off the grip */
    const uint8_t *c = col[o->mode % 3];
    ws2812_set((uint8_t)(c[0] / div), (uint8_t)(c[1] / div), (uint8_t)(c[2] / div));
}

/* ---- 100 Hz: inputs -> logic -> frame on UART1 (+ text copy on USB) ---- */
static void frame_task(void *arg)
{
    esp_task_wdt_add(NULL);
    TickType_t wake = xTaskGetTickCount();
    uint8_t seq = 0, buf[JOY_STATE_FRAME_BYTES];
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
        bool grip = gpio_get_level(PIN_GRIP) == 1;
        bool button = gpio_get_level(PIN_BUTTON) == 0;
        joy_out_t o;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        uint32_t now = app_ms();     /* under the lock: no stored sample can be newer */
        joy_core_step(&g_core, now, grip, button, &o);
        xSemaphoreGive(g_lock);
        joy_state_t s = { .seq = seq++, .flags = o.flags, .mode = o.mode, .fault = o.fault,
                          .fx_cN = clamp16(o.fx * 100.0f, -32767, 32767),
                          .fy_cN = clamp16(o.fy * 100.0f, -32767, 32767),
                          .throttle = clamp16(o.throttle * 1000.0f, -1000, 1000),
                          .steering = clamp16(o.steering * 1000.0f, -1000, 1000), .age_ms = o.age_ms };
        size_t n = joy_encode_state(&s, buf);
        uart_write_bytes(JOY_UART, buf, n);
        g_last = s;
        if (g_stream && (s.seq % (g_stream_div > 0 ? g_stream_div : 1)) == 0)
            xQueueSend(s_streamq, &s, 0);    /* never block the 100 Hz loop on USB */
        if ((s.seq % 10) == 0) led_update(&o, now);
        esp_task_wdt_reset();
    }
}

/* ---- text copy of the frames on USB, low priority (a stalled host cannot block frames) ---- */
static void stream_task(void *arg)
{
    joy_state_t s;
    for (;;)
        if (xQueueReceive(s_streamq, &s, portMAX_DELAY) == pdTRUE)
            printf("J seq=%u fl=0x%02x mode=%u fault=%u fx=%.2f fy=%.2f thr=%d str=%d age=%u r5f=0x%02x\n",
                   s.seq, s.flags, s.mode, s.fault, s.fx_cN / 100.0, s.fy_cN / 100.0, s.throttle, s.steering,
                   s.age_ms, r5f_age_ms() < 1000 ? g_r5f.state : 0xFF);
}

/* ---- every raw sample on USB, to record on the bench; also in its own low-priority task ---- */
static void log_task(void *arg)
{
    raw_t r;
    for (;;)
        if (xQueueReceive(s_rawq, &r, portMAX_DELAY) == pdTRUE)
            printf("R,%lu,%ld,%ld,%d,%u,%d,%d,%lu\n", (unsigned long)r.t, (long)r.a, (long)r.b, r.grip,
                   g_last.fault, g_last.throttle, g_last.steering, (unsigned long)r.dropped);
}

/* ---- R5F_STATUS receiver (informational) ---- */
static void rx_task(void *arg)
{
    joy_parser_t p; joy_parser_init(&p);
    uint8_t b[32];
    for (;;) {
        int n = uart_read_bytes(JOY_UART, b, sizeof b, pdMS_TO_TICKS(100));
        for (int i = 0; i < n; i++)
            if (joy_parser_push(&p, b[i]) == JOY_TYPE_STATUS) {
                joy_status_t st;
                if (joy_decode_status(joy_parser_payload(&p), joy_parser_len(&p), &st) == 0) {
                    g_r5f = st; g_r5f_ms = app_ms();
                }
            }
    }
}

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { nvs_flash_erase(); nvs_flash_init(); }

    gpio_config_t grip = { .pin_bit_mask = 1ULL << PIN_GRIP, .mode = GPIO_MODE_INPUT,
                           .pull_down_en = GPIO_PULLDOWN_ENABLE };     /* open cable = released */
    gpio_config(&grip);
    gpio_config_t btn = { .pin_bit_mask = 1ULL << PIN_BUTTON, .mode = GPIO_MODE_INPUT,
                          .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&btn);
    hx711_init();
    ws2812_init(PIN_LED);
    ws2812_set(20, 0, 0);

    uart_config_t uc = { .baud_rate = JOY_BAUD, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                         .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                         .source_clk = UART_SCLK_DEFAULT };
    uart_driver_install(JOY_UART, 256, 0, 0, NULL, 0);
    uart_param_config(JOY_UART, &uc);
    uart_set_pin(JOY_UART, PIN_UART_TX, PIN_UART_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    g_lock = xSemaphoreCreateMutex();
    s_streamq = xQueueCreate(8, sizeof(joy_state_t));
    s_rawq = xQueueCreate(40, sizeof(raw_t));      /* half a second */
    joy_core_init(&g_core);
    joy_cal_t cal;
    if (cal_load(&cal) == 0) {
        joy_core_set_cal(&g_core, &cal);
        g_cal_refused = !g_core.cal.valid;
    }

    xTaskCreate(hx_task, "hx711", 3072, NULL, 10, NULL);
    xTaskCreate(frame_task, "frame", 4096, NULL, 9, NULL);
    xTaskCreate(rx_task, "r5f_rx", 3072, NULL, 5, NULL);
    xTaskCreate(console_task, "console", 6144, NULL, 3, NULL);
    xTaskCreate(stream_task, "stream", 4096, NULL, 2, NULL);
    xTaskCreate(log_task, "log", 4096, NULL, 2, NULL);
}
