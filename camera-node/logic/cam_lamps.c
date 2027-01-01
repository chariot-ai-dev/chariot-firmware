#include "cam_lamps.h"
#include <string.h>

uint8_t cam_node_lamps(uint8_t node)
{
    switch (node) {
    case CAM_NODE_FL: return CAM_L_LEFT;
    case CAM_NODE_FR: return CAM_L_RIGHT;
    case CAM_NODE_RL: return CAM_L_LEFT | CAM_L_STOP | CAM_L_TAIL | CAM_L_BACK;
    case CAM_NODE_RR: return CAM_L_RIGHT | CAM_L_STOP | CAM_L_TAIL | CAM_L_BACK;
    default: return 0;
    }
}

void cam_lamps_init(cam_lamps_t *s, uint8_t node)
{
    memset(s, 0, sizeof *s);
    s->node = node;
}

/* Losing the link is latched here, so that a wrapped clock cannot bring it back. */
static void check_link(cam_lamps_t *s, uint32_t now_us)
{
    int32_t age = (int32_t)(now_us - s->last_us);        /* < 0: a tick that read the clock before the frame came */
    if (s->link == CAM_LINK_OK && age >= (int32_t)CAM_LINK_LOST_US) s->link = CAM_LINK_LOST;
}

int cam_lamps_rx(cam_lamps_t *s, const cam_down_t *d, uint32_t rx_us)
{
    if (d->node != s->node || cam_node_lamps(s->node) == 0) return 0;
    check_link(s, rx_us);
    if (!cam_seq_accept(&s->seq, d->seq)) return 0;
    s->want = *d;
    s->last_us = rx_us;
    s->on_start_us = rx_us - 1000u * d->phase_ms;
    s->link = CAM_LINK_OK;
    return 1;
}

void cam_lamps_tick(cam_lamps_t *s, uint32_t now_us, cam_out_t *out)
{
    memset(out, 0, sizeof *out);
    check_link(s, now_us);
    if (s->link == CAM_LINK_BOOT) return;

    uint8_t lamps = s->want.lamps, level = s->want.brightness;
    if (s->link == CAM_LINK_LOST) {
        lamps = CAM_L_LEFT | CAM_L_RIGHT | CAM_L_TAIL;   /* the blink schedule goes on, so the nodes stay in step */
        level = 255;
    }
    lamps &= cam_node_lamps(s->node);
    if (level < CAM_BRIGHTNESS_MIN) level = CAM_BRIGHTNESS_MIN;

    /* keep the start of the period close behind now, so that it survives the wrap of the clock */
    uint32_t period = 1000u * s->want.period_ms, since = now_us - s->on_start_us;
    if ((int32_t)since < 0) since = 0;
    else if (since >= period) { s->on_start_us += since - since % period; since %= period; }
    if (since >= 1000u * s->want.on_ms) lamps &= (uint8_t)~(CAM_L_LEFT | CAM_L_RIGHT);

    if (lamps & (CAM_L_LEFT | CAM_L_RIGHT)) out->blink = level;
    if (lamps & CAM_L_BACK) out->back = level;
    if (lamps & CAM_L_TAIL) {
        uint8_t tail = level / CAM_TAIL_DIV;
        out->red = tail < CAM_BRIGHTNESS_MIN ? CAM_BRIGHTNESS_MIN : tail;
    }
    if (lamps & CAM_L_STOP) out->red = 255;
    out->lamps = lamps;
}
