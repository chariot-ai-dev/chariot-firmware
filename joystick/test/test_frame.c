#include "tiny_test.h"
#include "../logic/joy_frame.h"
#include <string.h>

static void crc_check_value(void)
{
    CHECK(joy_crc16((const uint8_t *)"123456789", 9) == 0x29B1);
}

static joy_state_t sample_state(void)
{
    joy_state_t s = { .seq = 200, .flags = JOY_F_BUTTON | JOY_F_ARMED | JOY_F_CALIBRATED,
                      .fault = 0, .fx_cN = -1234, .fy_cN = 567, .ahead = -300, .right = 999, .age_ms = 7 };
    return s;
}

static void state_roundtrip(void)
{
    uint8_t buf[JOY_STATE_FRAME_BYTES];
    joy_state_t s = sample_state(), d;
    CHECK(joy_encode_state(&s, buf) == 20);
    CHECK(buf[0] == 0xA5 && buf[1] == 0x5A && buf[2] == 0x02 && buf[3] == 14);
    joy_parser_t p; joy_parser_init(&p);
    int type = 0;
    for (size_t i = 0; i < sizeof buf; i++) type = joy_parser_push(&p, buf[i]);
    CHECK(type == JOY_TYPE_STATE);
    CHECK(joy_decode_state(joy_parser_payload(&p), joy_parser_len(&p), &d) == 0);
    /* field by field: joy_state_t ends in a padding byte that no assignment has to set, so memcmp of
       the structs compares stack garbage */
    CHECK(d.seq == s.seq && d.flags == s.flags && d.fault == s.fault);
    CHECK(d.fx_cN == s.fx_cN && d.fy_cN == s.fy_cN);
    CHECK(d.ahead == s.ahead && d.right == s.right);
    CHECK(d.age_ms == s.age_ms);
}

static void status_roundtrip(void)
{
    uint8_t buf[JOY_STATUS_FRAME_BYTES];
    joy_status_t s = { .last_seq = 42, .state = JOY_S_ACTIVE | JOY_S_OVERVOLT | JOY_S_REMOTE_STOP }, d;
    CHECK(joy_encode_status(&s, buf) == 10);
    joy_parser_t p; joy_parser_init(&p);
    int type = 0;
    for (size_t i = 0; i < sizeof buf; i++) type = joy_parser_push(&p, buf[i]);
    CHECK(type == JOY_TYPE_STATUS);
    CHECK(joy_decode_status(joy_parser_payload(&p), joy_parser_len(&p), &d) == 0);
    CHECK(d.last_seq == 42 && d.state == (JOY_S_ACTIVE | JOY_S_OVERVOLT | JOY_S_REMOTE_STOP));
}

static int feed(joy_parser_t *p, const uint8_t *b, size_t n, int *frames)
{
    int last = 0;
    for (size_t i = 0; i < n; i++) { int t = joy_parser_push(p, b[i]); if (t) { (*frames)++; last = t; } }
    return last;
}

static void parser_garbage_and_resync(void)
{
    uint8_t buf[JOY_STATE_FRAME_BYTES];
    joy_state_t s = sample_state();
    joy_encode_state(&s, buf);
    /* plain garbage and an impossible LEN: the next frame is found at once */
    const uint8_t junk1[] = { 0x00, 0xA5, 0x00, 0xA5, 0xA5, 0x5A, 0x01, 0xFF /* LEN 255 */ };
    joy_parser_t p; joy_parser_init(&p);
    int frames = 0;
    feed(&p, junk1, sizeof junk1, &frames);
    CHECK(feed(&p, buf, sizeof buf, &frames) == JOY_TYPE_STATE);
    CHECK(frames == 1);
    /* a false start with a plausible LEN swallows the next frame: it is recovered from the
       buffer as soon as the false candidate fails its CRC, and the frame after it is not lost */
    const uint8_t junk2[] = { 0xA5, 0x5A, 0x7E, 0x13 /* unknown type, LEN 19 */ };
    joy_parser_init(&p); frames = 0;
    feed(&p, junk2, sizeof junk2, &frames);
    feed(&p, buf, sizeof buf, &frames);
    feed(&p, buf, sizeof buf, &frames);
    CHECK(frames == 2);
}

static void parser_rejects_bad_crc(void)
{
    uint8_t buf[JOY_STATE_FRAME_BYTES];
    joy_state_t s = sample_state();
    joy_encode_state(&s, buf);
    joy_parser_t p; joy_parser_init(&p);
    int frames = 0;
    for (size_t bit = 0; bit < 8 * (sizeof buf - 2); bit++) {   /* every single-bit error after the sync */
        uint8_t bad[sizeof buf];
        memcpy(bad, buf, sizeof buf);
        bad[2 + bit / 8] ^= (uint8_t)(1u << (bit % 8));
        joy_parser_init(&p);
        feed(&p, bad, sizeof bad, &frames);
    }
    CHECK(frames == 0);
    /* a good frame right after a bad one is still received */
    uint8_t two[2 * sizeof buf];
    memcpy(two, buf, sizeof buf); memcpy(two + sizeof buf, buf, sizeof buf);
    two[10] ^= 0x40;
    joy_parser_init(&p); frames = 0;
    feed(&p, two, sizeof two, &frames);
    CHECK(frames == 1);
    CHECK(p.crc_errors >= 1);
}

static void parser_back_to_back_and_split(void)
{
    uint8_t buf[JOY_STATE_FRAME_BYTES * 3];
    for (int k = 0; k < 3; k++) { joy_state_t s = sample_state(); s.seq = (uint8_t)k; joy_encode_state(&s, buf + k * 20); }
    joy_parser_t p; joy_parser_init(&p);
    int frames = 0; uint8_t seqs[3]; int n = 0;
    for (size_t i = 0; i < sizeof buf; i++) {
        if (joy_parser_push(&p, buf[i]) == JOY_TYPE_STATE) {
            joy_state_t d; CHECK(joy_decode_state(joy_parser_payload(&p), joy_parser_len(&p), &d) == 0);
            seqs[n++] = d.seq; frames++;
        }
    }
    CHECK(frames == 3);
    CHECK(seqs[0] == 0 && seqs[1] == 1 && seqs[2] == 2);
}

static void decode_rejects_out_of_range(void)
{
    uint8_t buf[JOY_STATE_FRAME_BYTES];
    joy_state_t s = sample_state(), d;
    s.ahead = 1001;
    joy_encode_state(&s, buf);
    CHECK(joy_decode_state(&buf[4], 14, &d) != 0);
    s = sample_state(); joy_encode_state(&s, buf); buf[6] = 1;      /* the byte that must be 0: a mode of v1 */
    CHECK(joy_decode_state(&buf[4], 14, &d) != 0);
    CHECK(joy_decode_state(&buf[4], 13, &d) != 0);
}

/* its bit 0 was a grip that a hand closes by holding on: taken for the button it would drive */
static void a_stick_of_v1_is_not_understood(void)
{
    uint8_t buf[JOY_STATE_FRAME_BYTES];
    joy_state_t s = sample_state(); joy_encode_state(&s, buf);
    buf[2] = 0x01;
    uint16_t crc = joy_crc16(&buf[2], 2 + JOY_STATE_LEN); buf[18] = (uint8_t)crc; buf[19] = (uint8_t)(crc >> 8);
    joy_parser_t p; joy_parser_init(&p); int frames = 0;
    CHECK(feed(&p, buf, sizeof buf, &frames) != JOY_TYPE_STATE);
}

int main(void)
{
    RUN(crc_check_value);
    RUN(state_roundtrip);
    RUN(status_roundtrip);
    RUN(parser_garbage_and_resync);
    RUN(parser_rejects_bad_crc);
    RUN(parser_back_to_back_and_split);
    RUN(decode_rejects_out_of_range);
    RUN(a_stick_of_v1_is_not_understood);
    return TT_DONE();
}
