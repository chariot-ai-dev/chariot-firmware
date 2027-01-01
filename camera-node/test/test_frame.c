#include "tiny_test.h"
#include "cam_frame.h"
#include "golden.h"
#include <string.h>

static cam_down_t sample_down(void)
{
    return (cam_down_t){ .node = CAM_NODE_RL, .seq = 200, .ack = 77, .lamps = CAM_L_LEFT | CAM_L_STOP | CAM_L_TAIL,
        .period_ms = 667, .on_ms = 333, .phase_ms = 500, .brightness = 128 };
}

static cam_up_t sample_up(void)
{
    return (cam_up_t){ .node = CAM_NODE_RR, .seq = 17, .ack = 200,
        .flags = CAM_U_LINKED | CAM_U_RX_VALID | CAM_U_TEMP_VALID, .boot = 0xA7,
        .faults = CAM_F_AUDIO_LOST | CAM_F_DOWN_BAD, .lamps = CAM_L_RIGHT | CAM_L_TAIL, .t_us = 0xFFFFFF00,
        .rx_us = 0xFFFFD000, .rx_seq = 199, .temp_cC = -512, .imu_n = 2, .imu_type = CAM_IMU_LSM6DS3,
        .imu_t_us = 0xFFFFE000, .imu_index = 65534, .imu_period_dus = 24038,
        .audio_index = 0xFFFFFFF0, .audio_t_us = 0xFFFFE100, .audio_n = 3, .audio_left = 40,
        .imu = { { { 1, -2, 300 }, { -400, 5000, -32768 } }, { { 32767, -1, 0 }, { 16384, -16384, 7 } } },
        .audio = { -32768, 1, 32767 } };
}

static void recrc(uint8_t *f)
{
    uint16_t c = cam_crc16(f, CAM_FRAME_BYTES - 2);
    f[CAM_FRAME_BYTES - 2] = (uint8_t)c; f[CAM_FRAME_BYTES - 1] = (uint8_t)(c >> 8);
}

static void crc_check_value(void) { CHECK(cam_crc16((const uint8_t *)"123456789", 9) == 0x29B1); }

static void golden_down_both_ways(void)
{
    uint8_t buf[CAM_FRAME_BYTES];
    cam_down_t s = sample_down(), d;
    memset(buf, 0xEE, sizeof buf);                  /* old bytes must not survive */
    cam_encode_down(&s, buf);
    CHECK(memcmp(buf, golden_down, sizeof buf) == 0);
    CHECK(cam_decode_down(golden_down, CAM_NODE_RL, &d) == CAM_OK);
    CHECK(d.node == s.node && d.seq == s.seq && d.ack == s.ack && d.lamps == s.lamps);
    CHECK(d.period_ms == s.period_ms && d.on_ms == s.on_ms && d.phase_ms == s.phase_ms);
    CHECK(d.brightness == s.brightness);
}

static void golden_up_both_ways(void)
{
    uint8_t buf[CAM_FRAME_BYTES];
    cam_up_t s = sample_up(), d;
    memset(buf, 0xEE, sizeof buf);
    cam_encode_up(&s, buf);
    CHECK(memcmp(buf, golden_up, sizeof buf) == 0);
    CHECK(cam_decode_up(golden_up, CAM_NODE_RR, &d) == CAM_OK);
    CHECK(d.node == s.node && d.seq == s.seq && d.ack == s.ack && d.flags == s.flags && d.boot == s.boot);
    CHECK(d.faults == s.faults && d.lamps == s.lamps && d.temp_cC == s.temp_cC);
    CHECK(d.t_us == s.t_us && d.rx_us == s.rx_us && d.rx_seq == s.rx_seq);
    CHECK(d.imu_n == 2 && d.imu_type == s.imu_type);
    CHECK(d.imu_t_us == s.imu_t_us && d.imu_index == s.imu_index && d.imu_period_dus == s.imu_period_dus);
    CHECK(d.audio_index == s.audio_index && d.audio_t_us == s.audio_t_us);
    CHECK(d.audio_n == 3 && d.audio_left == s.audio_left && memcmp(d.audio, s.audio, sizeof d.audio) == 0);
    CHECK(memcmp(d.imu, s.imu, sizeof d.imu) == 0);  /* int16_t only: no padding */
}

static void full_frame(void)
{
    uint8_t buf[CAM_FRAME_BYTES];
    cam_up_t s = sample_up(), d;
    s.imu_n = 99; s.audio_n = 9999;                 /* the encoder caps them */
    for (int i = 0; i < CAM_IMU_MAX; i++)
        for (int a = 0; a < 3; a++) { s.imu[i].gyro[a] = (int16_t)(100 * i + a); s.imu[i].accel[a] = (int16_t)(-100 * i - a); }
    for (int i = 0; i < CAM_AUDIO_MAX; i++) s.audio[i] = (int16_t)(i * 331 - 30000);
    cam_encode_up(&s, buf);
    CHECK(cam_decode_up(buf, CAM_NODE_RR, &d) == CAM_OK && d.imu_n == CAM_IMU_MAX && d.audio_n == CAM_AUDIO_MAX);
    CHECK(memcmp(d.imu, s.imu, sizeof d.imu) == 0 && memcmp(d.audio, s.audio, sizeof d.audio) == 0);
    for (int i = 504; i < CAM_FRAME_BYTES - 2; i++) CHECK(buf[i] == 0);
}

static void every_damaged_byte_is_found(void)
{
    int passed = 0;
    for (int i = 0; i < CAM_FRAME_BYTES; i++)
        for (int x = 1; x < 256; x++) {
            uint8_t a[CAM_FRAME_BYTES], b[CAM_FRAME_BYTES];
            cam_down_t d; cam_up_t u;
            memcpy(a, golden_down, sizeof a); memcpy(b, golden_up, sizeof b);
            a[i] ^= (uint8_t)x; b[i] ^= (uint8_t)x;
            passed += cam_decode_down(a, CAM_NODE_RL, &d) == CAM_OK;
            passed += cam_decode_up(b, CAM_NODE_RR, &u) == CAM_OK;
        }
    CHECK(passed == 0);
}

static void shifted_and_cut_frames(void)
{
    /* the node joined late or the transfer broke off: a part of the frame, the rest idle */
    int passed = 0;
    for (int n = 1; n < CAM_FRAME_BYTES; n++)
        for (int idle = 0; idle < 2; idle++) {
            uint8_t a[CAM_FRAME_BYTES], b[CAM_FRAME_BYTES];
            cam_up_t u;
            memset(a, idle ? 0xFF : 0, sizeof a); memcpy(b, a, sizeof b);
            memcpy(a, golden_up, (size_t)(CAM_FRAME_BYTES - n));
            memcpy(b + n, golden_up, (size_t)(CAM_FRAME_BYTES - n));
            passed += cam_decode_up(a, CAM_NODE_RR, &u) == CAM_OK;
            passed += cam_decode_up(b, CAM_NODE_RR, &u) == CAM_OK;
        }
    for (int s = 1; s < 8; s++) {                   /* a lost clock edge shifts all bits */
        uint8_t a[CAM_FRAME_BYTES]; cam_up_t u;
        for (int i = 0; i < CAM_FRAME_BYTES; i++)
            a[i] = (uint8_t)((golden_up[i] << s) | (i + 1 < CAM_FRAME_BYTES ? golden_up[i + 1] >> (8 - s) : 0));
        passed += cam_decode_up(a, CAM_NODE_RR, &u) == CAM_OK;
    }
    CHECK(passed == 0);
}

static void refused_frames_say_why(void)
{
    uint8_t f[CAM_FRAME_BYTES];
    cam_down_t d = { .seq = 99 }; cam_up_t u;
    memset(f, 0x00, sizeof f); CHECK(cam_decode_down(f, 0, &d) == CAM_E_SILENT && cam_decode_up(f, 0, &u) == CAM_E_SILENT);
    memset(f, 0xFF, sizeof f); CHECK(cam_decode_down(f, 0, &d) == CAM_E_SILENT && cam_decode_up(f, 0, &u) == CAM_E_SILENT);
    f[300] = 0; CHECK(cam_decode_up(f, 0, &u) == CAM_E_MAGIC);
    memcpy(f, golden_down, sizeof f);
    CHECK(cam_decode_down(f, CAM_NODE_RR, &d) == CAM_E_NODE);
    CHECK(cam_decode_down(f, CAM_NODE_NONE, &d) == CAM_E_NODE);
    CHECK(cam_decode_up(f, CAM_NODE_RL, &u) == CAM_E_TYPE);   /* an echo of the own frame: MOSI on MISO */
    f[1] = 2; recrc(f); CHECK(cam_decode_down(f, CAM_NODE_RL, &d) == CAM_E_VERSION);
    memcpy(f, golden_down, sizeof f); f[300] = 1; CHECK(cam_decode_down(f, CAM_NODE_RL, &d) == CAM_E_CRC);
    recrc(f); CHECK(d.seq == 99);                             /* untouched so far */
    CHECK(cam_decode_down(f, CAM_NODE_RL, &d) == CAM_OK);     /* reserved bytes are ignored */
}

static cam_err_t blink(unsigned period, unsigned on, unsigned phase)
{
    uint8_t f[CAM_FRAME_BYTES];
    cam_down_t s = sample_down(), d;
    s.period_ms = (uint16_t)period; s.on_ms = (uint16_t)on; s.phase_ms = (uint16_t)phase;
    cam_encode_down(&s, f);
    return cam_decode_down(f, CAM_NODE_RL, &d);
}

static void values_out_of_range(void)
{
    CHECK(blink(400, 100, 0) == CAM_OK && blink(2000, 1900, 1999) == CAM_OK);
    CHECK(blink(0, 0, 0) == CAM_E_VALUE && blink(399, 200, 0) == CAM_E_VALUE && blink(2001, 200, 0) == CAM_E_VALUE);
    CHECK(blink(667, 99, 0) == CAM_E_VALUE && blink(667, 568, 0) == CAM_E_VALUE && blink(667, 333, 667) == CAM_E_VALUE);
    uint8_t f[CAM_FRAME_BYTES]; cam_up_t u;
    memcpy(f, golden_up, sizeof f); f[22] = CAM_IMU_MAX + 1; recrc(f);
    CHECK(cam_decode_up(f, CAM_NODE_RR, &u) == CAM_E_VALUE);
    memcpy(f, golden_up, sizeof f); f[30] = f[31] = 0; recrc(f);
    CHECK(cam_decode_up(f, CAM_NODE_RR, &u) == CAM_E_VALUE);
    memcpy(f, golden_up, sizeof f); f[40] = CAM_AUDIO_MAX + 1; recrc(f);
    CHECK(cam_decode_up(f, CAM_NODE_RR, &u) == CAM_E_VALUE);
}

static void sequence_rule(void)
{
    cam_seq_t s = { 0, 0 };
    CHECK(!cam_seq_accept(&s, 1));                  /* the first only sets the count */
    CHECK(cam_seq_accept(&s, 2));
    CHECK(!cam_seq_accept(&s, 2));                  /* stuck sender, or the slave's old bytes again */
    CHECK(cam_seq_accept(&s, 7));                   /* four lost */
    CHECK(!cam_seq_accept(&s, 13));                 /* five lost: count again */
    CHECK(cam_seq_accept(&s, 14));
    CHECK(!cam_seq_accept(&s, 13));                 /* backwards */
    CHECK(!cam_seq_accept(&s, 253)); CHECK(cam_seq_accept(&s, 255)); CHECK(cam_seq_accept(&s, 0));
}

static void node_time_to_host_time(void)
{
    const uint64_t h = 5000000000ull;
    CHECK(cam_to_host_us(h, 1000, 3500) == h + 2500);
    CHECK(cam_to_host_us(h, 1000, 400) == h - 600);
    CHECK(cam_to_host_us(h, 0xFFFFFFF0u, 0x10) == h + 0x20);      /* the node's counter wrapped in between */
    CHECK(cam_to_host_us(h, 0x10, 0xFFFFFFF0u) == h - 0x20);
}

int main(void)
{
    RUN(crc_check_value);
    RUN(golden_down_both_ways);
    RUN(golden_up_both_ways);
    RUN(full_frame);
    RUN(every_damaged_byte_is_found);
    RUN(shifted_and_cut_frames);
    RUN(refused_frames_say_why);
    RUN(values_out_of_range);
    RUN(sequence_rule);
    RUN(node_time_to_host_time);
    return TT_DONE();
}
