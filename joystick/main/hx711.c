#include "hx711.h"
#include "board.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

void hx711_init(void)
{
    gpio_config_t out = { .pin_bit_mask = 1ULL << PIN_HX_SCK, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&out);
    gpio_set_level(PIN_HX_SCK, 0);          /* SCK high > 60 us would power the chips down */
    gpio_config_t in = { .pin_bit_mask = (1ULL << PIN_HX_A_DT) | (1ULL << PIN_HX_B_DT),
                         .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&in);                       /* pull-up: a missing board reads 'not ready' */
}

bool hx711_ready(int ch) { return gpio_get_level(ch == 0 ? PIN_HX_A_DT : PIN_HX_B_DT) == 0; }
bool hx711_both_ready(void) { return hx711_ready(0) && hx711_ready(1); }

static int32_t sign24(uint32_t v) { return (v & 0x800000u) ? (int32_t)(v | 0xFF000000u) : (int32_t)v; }

void hx711_read_both(int32_t *a, int32_t *b)
{
    uint32_t va = 0, vb = 0;
    portENTER_CRITICAL(&s_mux);             /* ~50 us: keeps every SCK high phase short */
    for (int i = 0; i < 24; i++) {
        gpio_set_level(PIN_HX_SCK, 1);
        esp_rom_delay_us(1);
        va = (va << 1) | (uint32_t)gpio_get_level(PIN_HX_A_DT);
        vb = (vb << 1) | (uint32_t)gpio_get_level(PIN_HX_B_DT);
        gpio_set_level(PIN_HX_SCK, 0);
        esp_rom_delay_us(1);
    }
    gpio_set_level(PIN_HX_SCK, 1);          /* 25th pulse: channel A, gain 128 */
    esp_rom_delay_us(1);
    gpio_set_level(PIN_HX_SCK, 0);
    portEXIT_CRITICAL(&s_mux);
    *a = sign24(va);
    *b = sign24(vb);
}
