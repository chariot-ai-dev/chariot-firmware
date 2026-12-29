/* Both ends of the link together: the real stick logic and codec, the bytes on the wire, and the real codec and
 * arbitration of the receiver (JOY_RECEIVER, see the Makefile). A safety rule can hold on each side alone and still
 * fail between them, as withholding GRIP did.
 *
 * MODEL: the hand and the cells (60 deg, noise, 4 conversions to settle), the vehicle's main loop (20 ms: modes, the
 * confirmation of HOLD), self-driving as a constant forward command. Not here: the motor layer, its brakes and ramps. */
#include "joy_core.h"
#include "joy_frame.h"
#include "pair_rx.h"
#include "tiny_test.h"
#include <stdlib.h>
#include <string.h>

#define RAD (3.14159265358979323846 / 180)
#define COUNTS_PER_N 1e5
enum { MANUAL, HOLD, GUIDED };

static struct {
    uint32_t ms, rng;
    double fx, fy, tx, ty, rate, slow[2], acc[2], conv[2][4];
    bool grip, line_broken, contact_broken, stick_dead, armed, remote_hold;
    int lost;                               /* bit 0 cell A, bit 1 cell B: reads raw 0 */
    joy_core_t core; joy_out_t o;
    uint8_t seq, wire[64]; size_t n;
    rx_out_t rx; uint32_t hold_ack, seen_seq;
    uint32_t calm, calm_ms;                 /* ms the real force has been neutral under the closed grip; the last ms with 250 or more of them */
    int mode, left, right;                  /* what the motors are told, 0.1 % */
} s;

static const double ZERO[2] = { 12000, -8000 };

static double rnd(void)
{
    double sum = -6;
    for (int i = 0; i < 12; i++) { s.rng = s.rng * 1664525u + 1013904223u; sum += s.rng / 4294967296.0; }
    return sum;
}

static void one_ms(void)
{
    s.ms++;
    double dx = s.tx - s.fx, dy = s.ty - s.fy, d = hypot(dx, dy), k1 = d > s.rate ? s.rate / d : 1;
    s.fx += dx * k1; s.fy += dy * k1;
    for (int i = 0; i < 2; i++) s.slow[i] += -s.slow[i] / 150 + rnd() * sqrt(2.0 / 150);
    double hand = s.grip ? 0.05 : 0, x = s.fx + hand * s.slow[0], y = s.fy + hand * s.slow[1];
    s.calm = s.grip && hypot(x, y) < JOY_DEADBAND_N ? s.calm + 1 : 0;
    if (s.calm >= 250) s.calm_ms = s.ms;
    double f[2] = { x, x * cos(60 * RAD) + y * sin(60 * RAD) };
    for (int ch = 0; ch < 2; ch++) s.acc[ch] += s.lost >> ch & 1 ? 0 : ZERO[ch] + COUNTS_PER_N * f[ch];
    if (s.ms % 25 == 12 || s.ms % 25 == 0)
        for (int ch = 0; ch < 2; ch++) {
            memmove(&s.conv[ch][1], &s.conv[ch][0], 3 * sizeof(double));
            s.conv[ch][0] = s.acc[ch] / (s.ms % 25 ? 12 : 13); s.acc[ch] = 0;
            double mean = (s.conv[ch][0] + s.conv[ch][1] + s.conv[ch][2] + s.conv[ch][3]) / 4;
            joy_core_sample(&s.core, ch, (int32_t)lround(mean + 100 * rnd()), s.ms);
        }
    if (s.ms % 10 == 0 && !s.stick_dead) {
        joy_core_step(&s.core, s.ms, s.grip && !s.contact_broken, false, &s.o);
        joy_state_t st = { .seq = s.seq++, .flags = s.o.flags, .mode = s.o.mode, .fault = s.o.fault,
                           .fx_cN = (int16_t)lround(s.o.fx * 100), .fy_cN = (int16_t)lround(s.o.fy * 100),
                           .throttle = (int16_t)lround(s.o.throttle * 1000),
                           .steering = (int16_t)lround(s.o.steering * 1000), .age_ms = s.o.age_ms };
        s.n += joy_encode_state(&st, s.wire + s.n);
    }
    size_t k = s.n < 11 ? s.n : 11;                           /* 115200 baud */
    rx_in_t in = { .now_ms = s.ms, .hold_ack = s.hold_ack, .line = s.grip && !s.line_broken,
                   .vehicle_armed = s.armed, .remote_hold = s.remote_hold };
    s.remote_hold = false;
    rx_step(&in, s.wire, k, &s.rx);
    memmove(s.wire, s.wire + k, s.n -= k);
    if (s.ms % 20 == 0) {
        if (s.rx.want_hold && s.mode == HOLD) { if (s.seen_seq == s.rx.hold_seq) s.hold_ack = s.rx.hold_seq; s.seen_seq = s.rx.hold_seq; }
        else s.seen_seq = 0;
        if (s.rx.want_hold) s.mode = HOLD;
        if (s.rx.want_manual) s.mode = MANUAL;
    }
    int t = 0, st = 0;
    if (s.rx.driving) { t = s.rx.throttle; st = s.rx.steering; }
    else if (!s.rx.owns && s.mode == GUIDED) t = 400;
    s.left = s.armed ? t + st : 0; s.right = s.armed ? t - st : 0;
}

static bool moving(void) { return s.left || s.right; }

/* runs, and returns for how many of the ms the motors were told to move */
static int run(int ms) { int n = 0; while (ms-- > 0) { one_ms(); n += moving(); } return n; }

static void push_in(double f, double deg, int rise)
{
    s.tx = f * cos(deg * RAD); s.ty = f * sin(deg * RAD);
    s.rate = hypot(s.tx - s.fx, s.ty - s.fy) / rise;
}
static void push(double f, double deg) { push_in(f, deg, 150); }

static bool guided(void)          /* Linux asks for GUIDED: refused while the joystick owns the chair */
{
    if (s.rx.owns) return false;
    s.mode = GUIDED;
    return true;
}

static void start(uint32_t seed)
{
    memset(&s, 0, sizeof s);
    s.ms = 1000; s.rng = seed * 7919 + 1; s.armed = true; s.mode = HOLD;
    joy_cal_t cal = { .valid = true, .zero0 = { (float)ZERO[0], (float)ZERO[1] } };
    cal.m[0][0] = (float)(1 / COUNTS_PER_N);
    cal.m[1][0] = (float)(-1 / tan(60 * RAD) / COUNTS_PER_N); cal.m[1][1] = (float)(1 / sin(60 * RAD) / COUNTS_PER_N);
    joy_core_init(&s.core); joy_core_set_cal(&s.core, &cal);
    rx_init();
    run(2000);
    CHECK(s.o.flags & JOY_F_ARMED);
}

static void drive(void)           /* the right way: grip, wait, push */
{
    s.grip = true; CHECK(run(1000) == 0);
    push(8, 0); run(500);
    CHECK(s.rx.driving && s.left > 100 && s.right > 100);
}

static void let_go(void) { push(0, 0); s.grip = false; run(30); CHECK(run(1000) == 0); }

static void startled_grab_stops_self_driving(void)
{
    static const int lead[] = { -200, -100, -20, 0, 20, 100, 300, 1000 };   /* ms from the push to the grip */
    for (int deg = 0; deg < 360; deg += 20)
        for (int l = 0; l < 8; l++)
            for (int f = 2; f <= 12; f += 5) {
                start((uint32_t)(deg * 100 + l * 10 + f)); CHECK(guided()); CHECK(run(500) == 500);
                if (lead[l] > 0) { push_in(f, deg, 20); run(lead[l]); }
                s.grip = true;
                if (lead[l] <= 0) { run(-lead[l]); push_in(f, deg, 20); }
                run(lead[l] < -40 ? 0 : 40);
                for (int t = 0; t < 3000; t++) {
                    run(1); CHECK(!moving());
                    CHECK(!s.rx.driving);                     /* active would release the parking brake: NOT_NEUTRAL is heeded */
                }
                CHECK(s.rx.owns); CHECK(!guided());
            }
}

static void a_grip_seen_by_one_side_alone_stops(void)
{
    for (int k = 0; k < 3; k++) {
        start((uint32_t)k + 1); CHECK(guided()); run(500);
        if (k == 0) s.line_broken = true;                     /* only the stick sees the grip */
        if (k == 1) s.contact_broken = true;                  /* only the line */
        if (k == 2) { s.stick_dead = true; run(500); }
        push(5, 0); s.grip = true; run(60);
        CHECK(run(2000) == 0); CHECK(s.rx.owns);
        push(0, 0); run(1000); push(8, 0);
        CHECK(run(1000) == 0);                                /* and does not drive */
    }
}

static void regrip_while_pushing_keeps_the_chair(void)
{
    for (int deg = 0; deg < 360; deg += 20) {
        start((uint32_t)deg + 1); drive(); let_go();
        CHECK(!s.rx.owns);
        push(6, deg); run(100); s.grip = true;
        CHECK(run(4000) == 0);
        CHECK(s.rx.owns); CHECK(!s.rx.driving);
        s.armed = false; run(300); s.armed = true; run(300);  /* a caregiver disarms and arms */
        CHECK(s.rx.owns); CHECK(!guided());                   /* the rider still holds on */
        CHECK(run(2000) == 0);
        let_go(); CHECK(!s.rx.owns); drive();                 /* released: everything works again */
    }
}

static void normal_ride_and_release(void)
{
    for (int k = 1; k <= 10; k++) {
        start((uint32_t)k); drive();
        push(8, 50); run(300); CHECK(s.left > s.right + 100);
        push(8, -50); run(300); CHECK(s.right > s.left + 100);
        push(8, 0); CHECK(run(10000) == 10000);
        push(8, 180); run(250 + k);                           /* pulled back: stands, but for the trembling of the hand */
        for (int t = 0; t < 1000; t++) { run(1); CHECK(abs(s.left) <= 20 && abs(s.right) <= 20); }
        push(8, 0); run(200); CHECK(moving() && s.rx.driving);  /* and goes on, no new grip */
        push(0, 0); run(200); push(8, 20); run(200); CHECK(moving());
        s.grip = false; run(2); CHECK(run(3000) == 0);        /* the line stops, whatever the force does */
        CHECK(!s.rx.owns); push(0, 0); run(1500); drive();
        s.remote_hold = true; run(20); CHECK(run(3000) == 0); /* a caregiver's HOLD while the rider pushes */
        CHECK(s.rx.owns); let_go(); drive();
    }
}

static void fault_while_driving_needs_a_new_grip(void)
{
    for (int lost = 1; lost <= 3; lost++)
        for (int deg = -20; deg <= 40; deg += 20) {   /* at -40 cell B alone shows less than the deadband: no fault */
            start((uint32_t)(100 * lost + deg + 50)); drive();
            push(8, deg); run(800);
            s.lost = lost; run(320); CHECK(run(1500) == 0);
            CHECK(s.o.flags & JOY_F_FAULT);
            s.lost = 0; CHECK(run(2000) == 0);                /* contact back, still pushing */
            push(0, 0); run(1500); push(8, deg); CHECK(run(1000) == 0);   /* neutral, but never let go */
            CHECK(s.rx.owns); CHECK(!guided());
            let_go(); run(1500); drive();
        }
}

/* the receiver may count its neutral time later than the stick: here the vehicle is armed later. Only the force in the
 * frame tells then that the stick is pulled back */
static void late_neutral_window(void)
{
    for (int deg = 150; deg <= 210; deg += 10) {
        start((uint32_t)deg); s.armed = false;
        s.grip = true; run(1000);
        push(8, deg); run(500); s.armed = true; run(1000);
        CHECK(!s.rx.driving);
        push(0, 0); run(1000); CHECK(s.rx.driving);           /* let go: now it is neutral */
    }
}

/* ---- the end of NOT_NEUTRAL against the force that is really there ---- */
static void restart_stick(int gap)
{
    joy_cal_t cal = s.core.cal;
    s.stick_dead = true; run(gap); s.stick_dead = false;
    joy_core_init(&s.core); joy_core_set_cal(&s.core, &cal); s.seq = 0;
}

/* runs; at the end of NOT_NEUTRAL: had the hand really left the stick alone? 80 ms: converter, median, frame */
enum { STILL_SET, TRUE_END, FALSE_END };
static int watch(int ms)
{
    int end = STILL_SET;
    while (ms-- > 0) {
        bool set = s.o.flags & JOY_F_NOT_NEUTRAL;
        one_ms();
        if (set && (s.o.flags & JOY_F_GRIP) && !(s.o.flags & JOY_F_NOT_NEUTRAL))
            end = s.ms - s.calm_ms <= 80 ? TRUE_END : FALSE_END;
    }
    return end;
}

static void not_neutral_ends_after_real_neutral(void)
{
    for (int deg = 0; deg < 360; deg += 30) {
        for (int t = 0; t < 700; t += 20) {                   /* pushed t ms after the grip */
            start((uint32_t)(deg + t * 7)); s.grip = true;
            int e = watch(t); push_in(8, deg, 20); int e2 = watch(1500);
            CHECK(e != FALSE_END && e2 != FALSE_END);
            if (t < 260) CHECK(e2 == STILL_SET);
            if (t > 400) CHECK(e == TRUE_END);
        }
        for (int k = 0; k < 3; k++) {                         /* the ESP32 restarts with the grip closed */
            start((uint32_t)(deg + k));
            s.grip = true; run(k == 0 ? 1000 : 100);
            if (k < 2) push_in(8, deg, 20);
            run(100); restart_stick(k == 2 ? 50 : 400);
            if (k == 2) push_in(8, deg, 20);
            CHECK(watch(200) == STILL_SET);
            for (int t = 0; t < 1500; t++) { run(1); CHECK(!s.rx.driving); CHECK(s.o.flags & JOY_F_NOT_NEUTRAL); }
            push(0, 0); CHECK(watch(3000) == STILL_SET); CHECK(!s.rx.driving);   /* nor by leaving it alone: only a release */
        }
        start((uint32_t)deg); push(0.5, deg); run(300); restart_stick(300); run(3000);   /* zero taken under 0.5 N */
        s.grip = true; CHECK(watch(1500) == TRUE_END);
    }
}

/* What the stick cannot know: a dead cell or a wrong zero shows a neutral force that is not there, for as long as it
 * lasts, so no longer neutral time helps either. The receiver goes active, with output 0 while the push stays. */
static void not_neutral_ends_wrongly(void)
{
    static const char *const name[] = { "cell A dead, 8 N", "cell B dead, 8 N", "both dead for 1 s, 8 N",
                                        "zero taken under 2 N", "zero tracked under a load, 2 N" };
    for (int k = 0; k < 5; k++) {
        int wrong = 0, active = 0;
        for (int deg = 0; deg < 360; deg += 10) {
            start((uint32_t)(deg + k * 1000));
            if (k < 3) { s.lost = k + 1; run(1000); push(8, deg); run(300); }
            if (k == 3) { push(2, deg); run(300); restart_stick(300); run(3000); }
            if (k == 4) { for (int f = 2; f <= 20; f++) { push(0.06 * f, deg); run(6000); } push(2, deg); run(300); }
            s.grip = true;
            int e = watch(1500);
            wrong += e == FALSE_END; active += s.rx.driving;
            CHECK(!moving());
        }
        printf("  LIMIT: %-30s NOT_NEUTRAL ends without a neutral force in %2d of 36 directions, active in %2d\n", name[k], wrong, active);
    }
}

int main(void)
{
    RUN(startled_grab_stops_self_driving);
    RUN(a_grip_seen_by_one_side_alone_stops);
    RUN(regrip_while_pushing_keeps_the_chair);
    RUN(normal_ride_and_release);
    RUN(fault_while_driving_needs_a_new_grip);
    RUN(late_neutral_window);
    RUN(not_neutral_ends_after_real_neutral);
    RUN(not_neutral_ends_wrongly);
    return TT_DONE();
}
