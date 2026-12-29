#include "ws2812.h"
#include "driver/rmt_tx.h"

static rmt_channel_handle_t s_chan;
static rmt_encoder_handle_t s_enc;

void ws2812_init(int gpio)
{
    rmt_tx_channel_config_t cc = { .gpio_num = gpio, .clk_src = RMT_CLK_SRC_DEFAULT,
                                   .resolution_hz = 10000000, .mem_block_symbols = 48,
                                   .trans_queue_depth = 2 };
    if (rmt_new_tx_channel(&cc, &s_chan) != ESP_OK) { s_chan = NULL; return; }
    rmt_bytes_encoder_config_t ec = {
        .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },   /* 0.3 / 0.9 us */
        .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },   /* 0.9 / 0.3 us */
        .flags.msb_first = 1 };
    rmt_new_bytes_encoder(&ec, &s_enc);
    rmt_enable(s_chan);
}

void ws2812_set(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_chan) return;
    static uint8_t grb[3];
    grb[0] = g; grb[1] = r; grb[2] = b;
    rmt_transmit_config_t tc = { .loop_count = 0 };
    rmt_transmit(s_chan, s_enc, grb, sizeof grb, &tc);
}
