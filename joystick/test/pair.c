/* Both ends of the link together: the real stick logic and codec, the bytes on the wire, and the real codec and
 * arbitration of the receiver (JOY_RECEIVER, see the Makefile). A safety rule can hold on each side alone and still
 * fail between them.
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
#define SELF 400        /* what self-driving tells the motors, 0.1 % */

static struct {
    uint32_t ms, rng;
    double fx, fy, tx, ty, rate, slow[2], acc[2], conv[2][4];
    bool button, line_broken, contact_broken, stick_dead, armed, remote_hold, parked, owned, self_wanted;
    int lost;                               /* bit 0 cell A, bit 1 cell B: reads raw 0 */
    joy_core_t core; joy_out_t o;
    uint8_t seq, wire[64]; size_t n;
    rx_out_t rx; uint32_t hold_ack, seen_seq;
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
    double hand = s.button ? 0.05 : 0, x = s.fx + hand * s.slow[0], y = s.fy + hand * s.slow[1];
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
        joy_core_step(&s.core, s.ms, s.button && !s.contact_broken, &s.o);
        joy_state_t st = { .seq = s.seq++, .flags = s.o.flags, .fault = s.o.fault,
                           .fx_cN = (int16_t)lround(s.o.fx * 100), .fy_cN = (int16_t)lround(s.o.fy * 100),
                           .ahead = (int16_t)lround(s.o.ahead * 1000),
                           .right = (int16_t)lround(s.o.right * 1000), .age_ms = s.o.age_ms };
        s.n += joy_encode_state(&st, s.wire + s.n);
    }
    size_t k = s.n < 11 ? s.n : 11;                           /* 115200 baud */
    rx_in_t in = { .now_ms = s.ms, .hold_ack = s.hold_ack, .line = s.button && !s.line_broken, .parked = s.parked,
                   .vehicle_armed = s.armed, .remote_hold = s.remote_hold };
    s.remote_hold = false;
    rx_step(&in, s.wire, k, &s.rx);
    memmove(s.wire, s.wire + k, s.n -= k);
    if (s.rx.start_self) s.self_wanted = true;                /* the glue: no brake, and GUIDED is asked for */
    else if (s.owned && !s.rx.owns) s.parked = true;
    if (s.rx.driving) s.parked = false;
    s.owned = s.rx.owns;
    if (s.ms % 20 == 0) {
        if (s.rx.want_hold && s.mode == HOLD) { if (s.seen_seq == s.rx.hold_seq) s.hold_ack = s.rx.hold_seq; s.seen_seq = s.rx.hold_seq; }
        else s.seen_seq = 0;
        if (s.rx.want_hold) s.mode = HOLD;
        if (s.rx.want_manual) s.mode = MANUAL;
        if (s.self_wanted && !s.rx.owns) s.mode = GUIDED;
        s.self_wanted = false;
        if (s.parked && !s.rx.owns) s.mode = HOLD;
    }
    int t = 0, st = 0;
    if (s.rx.driving) { t = s.rx.throttle; st = s.rx.steering; }
    else if (!s.rx.owns && s.mode == GUIDED) t = SELF;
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

static bool self(void) { return s.mode == GUIDED && !s.rx.owns; }

static bool guided(void)          /* Linux asks for GUIDED: refused while the joystick owns the chair */
{
    if (s.rx.owns) return false;
    s.mode = GUIDED; s.parked = false;
    return true;
}

static void start(uint32_t seed)
{
    memset(&s, 0, sizeof s);
    s.ms = 1000; s.rng = seed * 7919 + 1; s.armed = true; s.mode = HOLD; s.parked = true;
    joy_cal_t cal = { .valid = true, .zero0 = { (float)ZERO[0], (float)ZERO[1] } };
    cal.m[0][0] = (float)(1 / COUNTS_PER_N);
    cal.m[1][0] = (float)(-1 / tan(60 * RAD) / COUNTS_PER_N); cal.m[1][1] = (float)(1 / sin(60 * RAD) / COUNTS_PER_N);
    joy_core_init(&s.core); joy_core_set_cal(&s.core, &cal);
    rx_init();
    run(2000);
    CHECK(s.o.flags & JOY_F_ARMED);
}

static void drive(void)           /* button and push, and nothing to wait for */
{
    s.button = true; push(8, 0); run(400);
    CHECK(s.rx.driving && s.left > 100 && s.right > 100);
}

static void let_go(void) { push(0, 0); s.button = false; run(30); CHECK(run(1000) == 0); }

/* ---- the list of cases that the cockpit runs, too ---- */
static double force_for(double part)          /* N for a part of a full push */
{
    double lo = JOY_DEADBAND_N, hi = JOY_FULL_N;
    for (int i = 0; i < 40; i++) {
        float a, r, mid = (float)((lo + hi) / 2);
        joy_shape(mid, 0, &a, &r);
        if (a < part) lo = mid; else hi = mid;
    }
    return hi;
}

static const char *list_file;
static void the_list_of_cases(void)
{
    FILE *f = fopen(list_file, "r");
    char line[300], name[300] = "", want[2][16];
    int n = 0, cases = 0;
    CHECK(f != NULL);
    while (f && fgets(line, sizeof line, f)) {
        n++;
        line[strcspn(line, "#\n")] = 0;
        if (!strncmp(line, "case ", 5)) { strcpy(name, line + 5); start((uint32_t)n); cases++; continue; }
        double sec, a, r, wa = 0, wr = 0; char hand[8];
        char *colon = strchr(line, ':'), *bang = strchr(line, '!');
        if (!colon) continue;
        if (sscanf(line, "%lf %7s %lf %lf", &sec, hand, &a, &r) != 4) { CHECK(!"a line that cannot be read"); continue; }
        int k = sscanf(colon + 1, "%15s %lf %lf", want[0], &wa, &wr);
        CHECK(k >= 1);
        if (bang) CHECK(sscanf(bang + 1, "%15s", want[1]) == 1);
        s.button = strchr(hand, 'b'); s.stick_dead = strchr(hand, 'x');
        if (strchr(hand, 'h')) { s.remote_hold = true; if (!s.rx.owns) { s.mode = HOLD; s.parked = true; } }
        double mag = hypot(a, r), F = mag > 0 ? force_for(mag > 1 ? 1 : mag) + (mag >= 1) : 0;
        push_in(F, mag > 0 ? atan2(r, a) / RAD : 0, 100);
        bool stick_moves = false;
        for (int t = 0; t < (int)(sec * 1000); t++) {
            run(1);
            stick_moves |= !self() && moving() && !s.button && t > 500;
        }
        const char *is = self() ? "self" : moving() ? "hand" : "stands", *w = want[bang ? 1 : 0];
        double t = (s.left + s.right) / 2e3, st = (s.left - s.right) / 2e3;
        bool good = !strcmp(is, w) && !stick_moves;
        if (good && !strcmp(w, "hand"))       /* 0.06: the trembling hand; back is capped at 30 % */
            good = (!s.button || mag == 0) && wa > 0          /* a sloppy release: a stick springs back in steps, and the
                                                                 last of them that was a push ahead is held */
                       ? t >= 0.25 && t < wa + 0.06 && fabs(st - wr) < 0.06
                       : fabs(t - (wa < 0 ? 0.3 * wa : wa)) < 0.06 && fabs(st - wr) < 0.06;
        if (good && !strcmp(w, "self")) good = s.left == SELF && s.right == SELF;
        if (!good) printf("  %s:%d, %s: want %s, is %s, ahead %.2f right %.2f\n", list_file, n, name, w, is, t, st);
        CHECK(good);
    }
    CHECK(cases >= 20);
    printf("  %d cases\n", cases);
    if (f) fclose(f);
}

/* a hand that does anything: what moves the chair is always the button with a push, or two seconds ahead before it */
static void any_hand(void)
{
    int selfs = 0, rides = 0;
    for (uint32_t seed = 1; seed <= 300; seed++) {
        start(seed);
        uint32_t r = seed * 2654435761u, both_since = 0, both_last = 0, button_last = 0;
        bool was_self = false;
        for (int k = 0; k < 40; k++) {
            r = r * 1664525u + 1013904223u;
            s.button = r >> 31;
            bool pushed = r >> 30 & 1;
            push_in(pushed ? 3 + (r >> 8 & 7) : 0, (r >> 12 & 3) ? 0 : (double)(r >> 14 & 511), 5 + (r >> 23 & 63));
            static const int len[4] = { 60, 250, 700, 2600 };
            for (int t = len[r >> 4 & 3]; t > 0; t--) {
                run(1);
                bool both = s.button && s.fx > 2;
                if (!both) { if (!both_last || s.ms - both_last > 400) both_since = 0; } else if (!both_since) both_since = s.ms;
                if (both && s.ms - both_since >= 1900) both_last = s.ms;
                if (s.button) button_last = s.ms;
                if (self() && !was_self) { selfs++; CHECK(both_last && s.ms - both_last <= 500); }
                was_self = self();
                if (!self() && moving()) { rides++; CHECK(s.ms - button_last <= (both_last && s.ms - both_last <= 500 ? 500 : 2)); }
                if (self() && s.button) CHECK(s.ms - button_last <= 20 && run(25) >= 0 && !self());
            }
        }
    }
    CHECK(selfs > 50 && rides > 10000);
    printf("  went on by itself %d times, %d ms by hand\n", selfs, rides);
}

static void a_button_seen_by_one_side_alone_stops(void)
{
    for (int k = 0; k < 3; k++) {
        start((uint32_t)k + 1); CHECK(guided()); run(500);
        if (k == 0) s.line_broken = true;                     /* only the stick sees the button */
        if (k == 1) s.contact_broken = true;                  /* only the line */
        if (k == 2) { s.stick_dead = true; run(500); }
        push(5, 0); s.button = true; run(60);
        CHECK(run(2000) == 0); CHECK(s.rx.owns);
        push(0, 0); run(1000); push(8, 0);
        CHECK(run(1000) == 0);                                /* and does not drive */
    }
}

/* what a startled hand does to self-driving: the button alone stops it. With a push it takes over, which is the rule,
 * and then the chair does what the hand says and nothing else */
static void startled_grab(void)
{
    for (int deg = 0; deg < 360; deg += 20)
        for (int f = 0; f <= 12; f += 4) {
            start((uint32_t)(deg * 100 + f)); CHECK(guided()); CHECK(run(500) == 500);
            if (f) push_in(f, deg, 20);
            s.button = true; run(60);
            CHECK(!self());
            if (!f) CHECK(run(3000) == 0);
            else for (int t = 0; t < 1500; t++) { run(1); CHECK(t < 100 || (s.left + s.right) * cos(deg * RAD) >= -60); }
            CHECK(s.rx.owns); CHECK(!guided());
            if (deg > 90 && deg < 270) let_go();
        }
}

static void normal_ride(void)
{
    for (int k = 1; k <= 10; k++) {
        start((uint32_t)k); drive();
        push(8, 50); run(300); CHECK(s.left > s.right + 100);
        push(8, -50); run(300); CHECK(s.right > s.left + 100);
        push(8, 0); CHECK(run(10000) == 10000);
        push(8, 180); run(400); CHECK(s.left < -50 && s.right < -50);
        push(8, 0); run(400); CHECK(s.left > 100);             /* no new press for a change of direction */
        push(0, 0); run(200); push(8, 20); run(200); CHECK(moving());
        s.button = false; run(2); CHECK(run(3000) == 0);      /* the line stops, whatever the force does */
        CHECK(!s.rx.owns); push(0, 0); run(300); drive();
        s.remote_hold = true; run(20); CHECK(run(3000) == 0); /* a caregiver's HOLD while the rider pushes */
        CHECK(s.rx.owns); let_go(); drive();
    }
}

static void fault_while_driving_needs_a_new_press(void)
{
    for (int lost = 1; lost <= 3; lost++)
        for (int deg = -20; deg <= 40; deg += 20) {   /* at -40 cell B alone shows less than the deadband: no fault */
            start((uint32_t)(100 * lost + deg + 50)); drive();
            push(8, deg); run(800);
            s.lost = lost; run(320); CHECK(run(1500) == 0);
            CHECK(s.o.flags & JOY_F_FAULT);
            s.lost = 0; CHECK(run(2000) == 0);                /* contact back, still pushing */
            push(0, 0); run(1500); push(8, deg); CHECK(run(1000) == 0);   /* let go of the stick, but never of the button */
            CHECK(s.rx.owns); CHECK(!guided());
            let_go(); run(1500); drive();
        }
}

static void armed_under_the_hand(void)
{
    start(7); s.armed = false;
    s.button = true; push(8, 0); run(1000); s.armed = true;
    CHECK(run(3000) == 0); CHECK(s.rx.owns);                  /* whoever arms hands the chair to nobody */
    let_go(); drive();
}

int main(int argc, char **argv)
{
    list_file = argc > 1 ? argv[1] : "one_button.txt";
    RUN(the_list_of_cases);
    RUN(any_hand);
    RUN(a_button_seen_by_one_side_alone_stops);
    RUN(startled_grab);
    RUN(normal_ride);
    RUN(fault_while_driving_needs_a_new_press);
    RUN(armed_under_the_hand);
    return TT_DONE();
}
