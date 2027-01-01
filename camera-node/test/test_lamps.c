#include "tiny_test.h"
#include "cam_lamps.h"
#include <string.h>

static cam_down_t want(uint8_t node, uint8_t seq, uint8_t lamps)
{
    return (cam_down_t){ .node = node, .seq = seq, .lamps = lamps, .period_ms = 667, .on_ms = 333, .phase_ms = 0,
                         .brightness = 200 };
}

/* two frames 10 ms apart: the first sets the count, the second is taken at `us` */
static void link_up(cam_lamps_t *s, cam_down_t d, uint32_t us)
{
    d.seq--; CHECK(!cam_lamps_rx(s, &d, us - 10000u));
    d.seq++; CHECK(cam_lamps_rx(s, &d, us));
}

static int dark(const cam_out_t *o) { return !o->blink && !o->red && !o->back && !o->lamps; }

static void off_until_the_first_fresh_frame(void)
{
    cam_lamps_t s; cam_out_t o;
    cam_lamps_init(&s, CAM_NODE_RL);
    int lit = 0;
    for (uint32_t t = 0; t < 10000000u; t += 5000u) {
        cam_lamps_tick(&s, t, &o);
        lit += !dark(&o);
    }
    CHECK(lit == 0);
    cam_down_t d = want(CAM_NODE_RL, 10, CAM_L_TAIL);
    CHECK(!cam_lamps_rx(&s, &d, 10000000u));
    cam_lamps_tick(&s, 10000000u, &o); CHECK(dark(&o));
    d.seq = 11; CHECK(cam_lamps_rx(&s, &d, 10010000u));
    cam_lamps_tick(&s, 10010000u, &o); CHECK(o.lamps == CAM_L_TAIL && o.red == 40);
}

static void each_node_has_its_lamps(void)
{
    const uint8_t all = CAM_L_LEFT | CAM_L_RIGHT | CAM_L_STOP | CAM_L_TAIL | CAM_L_BACK;
    const uint8_t has[CAM_NODES] = { 0x01, 0x02, 0x35, 0x36 };
    for (uint8_t n = 0; n < CAM_NODES; n++) {
        cam_lamps_t s; cam_out_t o;
        cam_lamps_init(&s, n); link_up(&s, want(n, 1, all), 50000u);
        cam_lamps_tick(&s, 50000u, &o);
        CHECK(o.lamps == has[n] && o.blink == 200);
        CHECK(o.back == (n < 2 ? 0 : 200));
        CHECK(o.red == (n < 2 ? 0 : 255));          /* stop wins over tail, and is not dimmed */
    }
    cam_lamps_t s; cam_out_t o;
    cam_lamps_init(&s, CAM_NODE_NONE);              /* no id stored: dark, and never linked */
    cam_down_t d = want(CAM_NODE_NONE, 1, all);
    for (int i = 0; i < 5; i++, d.seq++) CHECK(!cam_lamps_rx(&s, &d, 1000u * (uint32_t)i));
    cam_lamps_tick(&s, 5000u, &o); CHECK(dark(&o));
    cam_lamps_init(&s, CAM_NODE_FL);                /* somebody else's frames */
    d = want(CAM_NODE_FR, 1, all);
    for (int i = 0; i < 5; i++, d.seq++) CHECK(!cam_lamps_rx(&s, &d, 1000u * (uint32_t)i));
}

static void never_dark_by_brightness(void)
{
    cam_lamps_t s; cam_out_t o;
    cam_lamps_init(&s, CAM_NODE_RR);
    cam_down_t d = want(CAM_NODE_RR, 1, CAM_L_RIGHT | CAM_L_TAIL); d.brightness = 0;
    link_up(&s, d, 50000u);
    cam_lamps_tick(&s, 50000u, &o); CHECK(o.blink == CAM_BRIGHTNESS_MIN && o.red == CAM_BRIGHTNESS_MIN);
}

static void lost_link(void)
{
    cam_lamps_t s; cam_out_t o;
    cam_lamps_init(&s, CAM_NODE_RL);
    cam_down_t d = want(CAM_NODE_RL, 1, CAM_L_STOP | CAM_L_BACK);
    link_up(&s, d, 1000000u);
    cam_lamps_tick(&s, 1299999u, &o); CHECK(s.link == CAM_LINK_OK && o.red == 255);
    cam_lamps_tick(&s, 1300000u, &o);
    CHECK(s.link == CAM_LINK_LOST);
    CHECK(o.lamps == (CAM_L_LEFT | CAM_L_TAIL) && o.blink == 255 && o.red == 51 && o.back == 0);
    /* a stuck sender does not hold the link */
    for (uint32_t t = 1310000u; t < 2000000u; t += 10000u) CHECK(!cam_lamps_rx(&s, &d, t));
    cam_lamps_tick(&s, 2000000u, &o); CHECK(s.link == CAM_LINK_LOST);
    /* and back: two frames */
    d.seq = 100; link_up(&s, d, 2100000u);
    cam_lamps_tick(&s, 2100000u, &o); CHECK(s.link == CAM_LINK_OK && o.red == 255 && o.back == 200);
}

static void stuck_sender_from_a_live_link(void)
{
    cam_lamps_t s; cam_out_t o;
    cam_lamps_init(&s, CAM_NODE_FL);
    cam_down_t d = want(CAM_NODE_FL, 1, 0);
    link_up(&s, d, 1000000u);
    for (uint32_t t = 1010000u; t <= 1300000u; t += 10000u) { CHECK(!cam_lamps_rx(&s, &d, t)); cam_lamps_tick(&s, t, &o); }
    CHECK(s.link == CAM_LINK_LOST && o.blink == 255);
}

static void some_frames_lost_keeps_the_link(void)
{
    cam_lamps_t s; cam_out_t o;
    cam_lamps_init(&s, CAM_NODE_RL);
    cam_down_t d = want(CAM_NODE_RL, 1, CAM_L_BACK);
    link_up(&s, d, 1000000u);
    int bad = 0;
    for (uint32_t i = 1; i < 1000; i++) {           /* four of five lost */
        d.seq++;
        if (i % 5 == 0) bad += !cam_lamps_rx(&s, &d, 1000000u + 10000u * i);
        cam_lamps_tick(&s, 1000000u + 10000u * i, &o);
        bad += s.link != CAM_LINK_OK || o.back != 200;
    }
    CHECK(bad == 0);
}

static void tick_that_raced_the_frame(void)
{
    cam_lamps_t s; cam_out_t o;
    cam_lamps_init(&s, CAM_NODE_FL);
    link_up(&s, want(CAM_NODE_FL, 1, CAM_L_LEFT), 1000000u);
    cam_lamps_tick(&s, 999990u, &o); CHECK(s.link == CAM_LINK_OK && o.blink == 200);
    CHECK(s.on_start_us == 1000000u);               /* and the blink schedule has not moved */
}

/* Four nodes with their own clock (offset, rate), served one after the other; the largest time between two nodes' edges
   and the number of edges. From lose_s on no frame arrives. Time is true microseconds. */
static void run_four(uint64_t start_us, double lose_s, double end_s, double *worst_us, int *edges, int *odd)
{
    const uint32_t offset[CAM_NODES] = { 0u, 0xFFFFFFFFu - 2000000u, 0x7FFFFFFFu, 123456789u };   /* node 1 wraps after 2 s */
    const double rate[CAM_NODES] = { 1.0, 1.00004, 0.99996, 1.00001 };
    cam_lamps_t s[CAM_NODES]; cam_out_t o;
    uint64_t turned[CAM_NODES] = { 0 }; int was[CAM_NODES] = { 0 }, count[CAM_NODES] = { 0 };
    *worst_us = 0; *odd = 0;
    for (uint8_t n = 0; n < CAM_NODES; n++) cam_lamps_init(&s[n], n);
    const uint64_t end = (uint64_t)(end_s * 1e6), lose = (uint64_t)(lose_s * 1e6);
    for (uint64_t t = 0; t < end; t += 500) {
        for (uint8_t n = 0; n < CAM_NODES; n++) {
            uint32_t local = offset[n] + (uint32_t)(uint64_t)((double)t * rate[n]);
            if (t < lose && t % 10000 == 2500u * n) {
                uint64_t host = start_us + t;
                cam_down_t d = want(n, (uint8_t)(t / 10000), CAM_L_LEFT | CAM_L_RIGHT);
                d.phase_ms = (uint16_t)(host / 1000 % 667);
                cam_lamps_rx(&s[n], &d, local);
            }
            cam_lamps_tick(&s[n], local, &o);
            int on = o.blink != 0;
            if (on != was[n] && t > 50000) { turned[n] = t; count[n]++; }
            was[n] = on;
        }
        int same = was[0] == was[1] && was[1] == was[2] && was[2] == was[3];
        if (same && t > 50000) {
            uint64_t lo = turned[0], hi = turned[0];
            for (int n = 1; n < CAM_NODES; n++) { if (turned[n] < lo) lo = turned[n]; if (turned[n] > hi) hi = turned[n]; }
            if (lo && hi - lo < 300000u && (double)(hi - lo) > *worst_us) *worst_us = (double)(hi - lo);
            if (count[0] != count[1] || count[1] != count[2] || count[2] != count[3]) *odd = 1;
        }
    }
    *edges = count[0];
}

static void blink_in_step(void)
{
    double worst; int edges, odd;
    run_four(77000123u, 1e9, 20, &worst, &edges, &odd);
    printf("  linked: %d edges, at most %.1f ms apart\n", edges, worst / 1000);
    CHECK(worst <= 2000 && !odd && edges >= 58 && edges <= 61);
}

static void blink_in_step_without_link(void)
{
    double worst; int edges, odd;
    run_four(77000123u, 3, 63, &worst, &edges, &odd);
    printf("  60 s without link: %d edges, at most %.1f ms apart\n", edges, worst / 1000);
    CHECK(worst <= 8000 && !odd && edges >= 186 && edges <= 190);             /* 2 x 40 ppm for 60 s = 4.8 ms */
}

static void lost_for_three_clock_wraps(void)
{
    cam_lamps_t s; cam_out_t o;
    cam_lamps_init(&s, CAM_NODE_RL);
    const uint32_t t0 = 0xFFF00000u;
    link_up(&s, want(CAM_NODE_RL, 1, 0), t0);
    int bad = 0;
    for (uint64_t t = 300000; t < 3ull << 32; t += 5000) {
        cam_lamps_tick(&s, t0 + (uint32_t)t, &o);
        bad += s.link != CAM_LINK_LOST || !o.red || (o.blink != 0) != (t % 667000 < 333000);
    }
    CHECK(bad == 0);
}

int main(void)
{
    RUN(off_until_the_first_fresh_frame);
    RUN(each_node_has_its_lamps);
    RUN(never_dark_by_brightness);
    RUN(lost_link);
    RUN(stuck_sender_from_a_live_link);
    RUN(some_frames_lost_keeps_the_link);
    RUN(tick_that_raced_the_frame);
    RUN(blink_in_step);
    RUN(blink_in_step_without_link);
    RUN(lost_for_three_clock_wraps);
    return TT_DONE();
}
