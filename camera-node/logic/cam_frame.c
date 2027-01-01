#include "cam_frame.h"
#include <string.h>

uint16_t cam_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;               /* CRC-16/CCITT-FALSE, as the joystick link */
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)(data[i] << 8);
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p) { return get16(p) | ((uint32_t)get16(p + 2) << 16); }

static void start(uint8_t *out, uint8_t type, uint8_t node, uint8_t seq, uint8_t ack)
{
    memset(out, 0, CAM_FRAME_BYTES);
    out[0] = CAM_MAGIC; out[1] = CAM_VERSION; out[2] = type; out[3] = node; out[4] = seq; out[5] = ack;
}

static void finish(uint8_t *out) { put16(&out[CAM_FRAME_BYTES - 2], cam_crc16(out, CAM_FRAME_BYTES - 2)); }

static cam_err_t check(const uint8_t *in, uint8_t type, uint8_t node)
{
    if (in[0] == 0x00 || in[0] == 0xFF) {
        size_t i = 1;
        while (i < CAM_FRAME_BYTES && in[i] == in[0]) i++;
        if (i == CAM_FRAME_BYTES) return CAM_E_SILENT;
    }
    if (in[0] != CAM_MAGIC) return CAM_E_MAGIC;
    if (in[1] != CAM_VERSION) return CAM_E_VERSION;
    if (get16(&in[CAM_FRAME_BYTES - 2]) != cam_crc16(in, CAM_FRAME_BYTES - 2)) return CAM_E_CRC;
    if (in[2] != type) return CAM_E_TYPE;
    if (in[3] != node) return CAM_E_NODE;
    return CAM_OK;
}

void cam_encode_down(const cam_down_t *d, uint8_t out[CAM_FRAME_BYTES])
{
    start(out, CAM_TYPE_DOWN, d->node, d->seq, d->ack);
    out[6] = d->lamps; out[7] = d->brightness;
    put16(&out[8], d->period_ms); put16(&out[10], d->on_ms); put16(&out[12], d->phase_ms);
    finish(out);
}

cam_err_t cam_decode_down(const uint8_t in[CAM_FRAME_BYTES], uint8_t node, cam_down_t *d)
{
    cam_err_t e = check(in, CAM_TYPE_DOWN, node);
    if (e != CAM_OK) return e;
    uint16_t period = get16(&in[8]), on = get16(&in[10]), phase = get16(&in[12]);
    if (period < CAM_PERIOD_MIN_MS || period > CAM_PERIOD_MAX_MS || on < CAM_ON_MIN_MS ||
        on > period - CAM_ON_MIN_MS || phase >= period) return CAM_E_VALUE;
    d->node = in[3]; d->seq = in[4]; d->ack = in[5];
    d->lamps = in[6]; d->brightness = in[7];
    d->period_ms = period; d->on_ms = on; d->phase_ms = phase;
    return CAM_OK;
}

enum { IMU_AT = 48, AUDIO_AT = IMU_AT + 12 * CAM_IMU_MAX };
_Static_assert(AUDIO_AT + 2 * CAM_AUDIO_MAX <= CAM_FRAME_BYTES - 2, "the UP frame is too short");

void cam_encode_up(const cam_up_t *u, uint8_t out[CAM_FRAME_BYTES])
{
    uint8_t n = u->imu_n > CAM_IMU_MAX ? CAM_IMU_MAX : u->imu_n;
    uint16_t m = u->audio_n > CAM_AUDIO_MAX ? CAM_AUDIO_MAX : u->audio_n;
    start(out, CAM_TYPE_UP, u->node, u->seq, u->ack);
    out[6] = u->flags; out[7] = u->boot;
    put16(&out[8], u->faults);
    out[10] = u->lamps; out[11] = u->rx_seq;
    put32(&out[12], u->t_us); put32(&out[16], u->rx_us);
    put16(&out[20], (uint16_t)u->temp_cC);
    out[22] = n; out[23] = u->imu_type;
    put32(&out[24], u->imu_t_us);
    put16(&out[28], u->imu_index); put16(&out[30], u->imu_period_dus);
    put32(&out[32], u->audio_index); put32(&out[36], u->audio_t_us);
    put16(&out[40], m); put16(&out[42], u->audio_left);
    for (unsigned i = 0; i < n; i++)
        for (unsigned a = 0; a < 3; a++) {
            put16(&out[IMU_AT + 12 * i + 2 * a], (uint16_t)u->imu[i].gyro[a]);
            put16(&out[IMU_AT + 6 + 12 * i + 2 * a], (uint16_t)u->imu[i].accel[a]);
        }
    for (unsigned i = 0; i < m; i++) put16(&out[AUDIO_AT + 2 * i], (uint16_t)u->audio[i]);
    finish(out);
}

cam_err_t cam_decode_up(const uint8_t in[CAM_FRAME_BYTES], uint8_t node, cam_up_t *u)
{
    cam_err_t e = check(in, CAM_TYPE_UP, node);
    if (e != CAM_OK) return e;
    if (in[22] > CAM_IMU_MAX || (in[22] > 0 && get16(&in[30]) == 0) || get16(&in[40]) > CAM_AUDIO_MAX) return CAM_E_VALUE;
    memset(u, 0, sizeof *u);
    u->node = in[3]; u->seq = in[4]; u->ack = in[5]; u->flags = in[6]; u->boot = in[7];
    u->faults = get16(&in[8]);
    u->lamps = in[10]; u->rx_seq = in[11];
    u->t_us = get32(&in[12]); u->rx_us = get32(&in[16]);
    u->temp_cC = (int16_t)get16(&in[20]);
    u->imu_n = in[22]; u->imu_type = in[23];
    u->imu_t_us = get32(&in[24]);
    u->imu_index = get16(&in[28]); u->imu_period_dus = get16(&in[30]);
    u->audio_index = get32(&in[32]); u->audio_t_us = get32(&in[36]);
    u->audio_n = get16(&in[40]); u->audio_left = get16(&in[42]);
    for (unsigned i = 0; i < u->imu_n; i++)
        for (unsigned a = 0; a < 3; a++) {
            u->imu[i].gyro[a] = (int16_t)get16(&in[IMU_AT + 12 * i + 2 * a]);
            u->imu[i].accel[a] = (int16_t)get16(&in[IMU_AT + 6 + 12 * i + 2 * a]);
        }
    for (unsigned i = 0; i < u->audio_n; i++) u->audio[i] = (int16_t)get16(&in[AUDIO_AT + 2 * i]);
    return CAM_OK;
}

int cam_seq_accept(cam_seq_t *s, uint8_t seq)
{
    uint8_t step = (uint8_t)(seq - s->last);
    int fresh = s->have && step >= 1 && step <= 5;
    s->have = 1;
    s->last = seq;
    return fresh;
}
