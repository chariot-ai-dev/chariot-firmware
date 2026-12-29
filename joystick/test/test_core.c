#include "tiny_test.h"
#include "../logic/joy_core.h"
#include "../logic/joy_frame.h"
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <string.h>

/* simulated stick: cell A senses along 0 deg (forward), cell B along 60 deg (the layout as told by the owner);
 * some tests repeat at 30 and 90 deg with set_angle(). 100000 counts/N */
#define K_COUNTS_PER_N 100000.0
static int s_dither[2];  /* 1 count of noise per cell, like a real HX711 */
static double ANG[2] = { 0.0, 60.0 };
static const double Z0[2] = { 12000.0, -8000.0 };

static int32_t cell_raw(int ch, double fx, double fy, double zero_shift)
{
    double th = ANG[ch] * M_PI / 180.0;
    return (int32_t)lround(Z0[ch] + zero_shift + K_COUNTS_PER_N * (fx * cos(th) + fy * sin(th))) + (s_dither[ch]++ & 1);
}

static joy_cal_t true_cal(void)
{
    /* invert [cos A, sin A; cos B, sin B] / K */
    double a = cos(ANG[0] * M_PI / 180), b = sin(ANG[0] * M_PI / 180), c = cos(ANG[1] * M_PI / 180), d = sin(ANG[1] * M_PI / 180);
    double det = a * d - b * c;
    joy_cal_t cal = { .valid = true };
    cal.m[0][0] = (float)(d / det / K_COUNTS_PER_N);  cal.m[0][1] = (float)(-b / det / K_COUNTS_PER_N);
    cal.m[1][0] = (float)(-c / det / K_COUNTS_PER_N); cal.m[1][1] = (float)(a / det / K_COUNTS_PER_N);
    cal.zero0[0] = (float)Z0[0]; cal.zero0[1] = (float)Z0[1];
    return cal;
}

typedef struct { joy_core_t c; uint32_t t; double next_sample; double fx, fy, shift; bool grip, btn;
                 bool stop_a; int32_t force_raw_a; bool use_force_raw_a; bool noise_a; int flip;
                 uint32_t t0; /* added to every time the core sees */ } sim_t;

static void sim_init(sim_t *s, bool with_cal)
{
    memset(s, 0, sizeof *s);
    joy_core_init(&s->c);
    if (with_cal) { joy_cal_t cal = true_cal(); joy_core_set_cal(&s->c, &cal); }
}

/* advance in 10 ms steps, HX711 samples every 12.5 ms */
static joy_out_t sim_run(sim_t *s, uint32_t ms)
{
    joy_out_t o = { 0 };
    for (uint32_t k = 0; k < ms / 10; k++) {
        s->t += 10;
        while (s->next_sample <= s->t) {
            uint32_t ts = (uint32_t)s->next_sample;
            int32_t ra = s->use_force_raw_a ? s->force_raw_a : cell_raw(0, s->fx, s->fy, s->shift);
            if (s->noise_a) ra = (int32_t)(Z0[0] + ((s->flip++ & 1) ? 1500000 : -1500000)); /* open input */
            if (!s->stop_a) joy_core_sample(&s->c, 0, ra, s->t0 + ts);
            joy_core_sample(&s->c, 1, cell_raw(1, s->fx, s->fy, s->shift), s->t0 + ts);
            s->next_sample += 12.5;
        }
        joy_core_step(&s->c, s->t0 + s->t, s->grip, s->btn, &o);
    }
    return o;
}

static void arm(sim_t *s)
{
    s->grip = false; s->fx = s->fy = 0;
    sim_run(s, 1500);
}

/* close the grip and leave the stick alone until it counts as neutral */
static void take(sim_t *s)
{
    double x = s->fx, y = s->fy;
    s->grip = true; s->fx = s->fy = 0;
    sim_run(s, 350);
    s->fx = x; s->fy = y;
}

static void no_calibration_never_drives(void)
{
    sim_t s; sim_init(&s, false);
    joy_out_t o = sim_run(&s, 2000);
    CHECK(o.fault == JOY_FAULT_NO_CAL);
    CHECK(!(o.flags & JOY_F_ARMED));
    take(&s); s.fx = 10;
    o = sim_run(&s, 200);
    CHECK(o.throttle == 0 && o.steering == 0);
}

static void boot_arms_after_stable_zero(void)
{
    sim_t s; sim_init(&s, true);
    joy_out_t o = sim_run(&s, 500);
    CHECK(!(o.flags & JOY_F_ARMED));            /* window not full yet */
    CHECK(o.fault == JOY_FAULT_BOOT);
    o = sim_run(&s, 1000);
    CHECK(o.flags & JOY_F_ARMED);
    CHECK(o.fault == JOY_FAULT_NONE);
    CHECK_NEAR(o.fx, 0, 0.01); CHECK_NEAR(o.fy, 0, 0.01);
}

static void force_through_the_matrix_at_any_angle(void)
{
    for (int a = 30; a <= 90; a += 30) {
        ANG[1] = a;
        sim_t s; sim_init(&s, true); s.c.cal.valid = true; arm(&s);   /* 30 deg is refused as a stored layout */
        take(&s); s.fx = 4.0; s.fy = 3.0;
        joy_out_t o = sim_run(&s, 100);
        CHECK_NEAR(o.fx, 4.0, 0.01);
        CHECK_NEAR(o.fy, 3.0, 0.01);
        CHECK(o.throttle > 0);
        CHECK(o.steering > 0);
    }
    ANG[1] = 60;
}

static void grip_released_means_zero_output(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    s.grip = false; s.fx = 12;
    joy_out_t o = sim_run(&s, 200);
    CHECK(o.throttle == 0 && o.steering == 0);
    CHECK(!(o.flags & JOY_F_GRIP));
}

static void deadband_and_shaping(void)
{
    float t, st;
    joy_shape(1.0f, 0.5f, JOY_MODE_FORWARD, &t, &st);
    CHECK(t == 0 && st == 0);                             /* inside 1.5 N */
    joy_shape(100.0f, 0.0f, JOY_MODE_FORWARD, &t, &st);
    CHECK_NEAR(t, 1.0, 1e-6); CHECK_NEAR(st, 0, 1e-6);   /* clamped */
    joy_shape(0.0f, -100.0f, JOY_MODE_FORWARD, &t, &st);
    CHECK_NEAR(st, -1.0, 1e-6);
    joy_shape(-10.0f, 0.0f, JOY_MODE_FORWARD, &t, &st);
    CHECK(t == 0);                                        /* no reverse in FORWARD */
    joy_shape(-100.0f, 0.0f, JOY_MODE_BACK, &t, &st);
    CHECK_NEAR(t, -JOY_BACK_MAX, 1e-6);                   /* capped reverse */
    joy_shape(100.0f, 0.0f, JOY_MODE_BACK, &t, &st);
    CHECK(t == 0);
    joy_shape(10.0f, 10.0f, JOY_MODE_PIVOT, &t, &st);
    CHECK(t == 0 && st > 0);
    /* monotonic in force */
    float prev = -1;
    for (int i = 0; i <= 40; i++) { joy_shape(i * 0.5f, 0, JOY_MODE_FORWARD, &t, &st); CHECK(t >= prev); prev = t; }
}

static void saturation_faults_and_latches(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    take(&s); s.fx = 5;
    s.use_force_raw_a = true; s.force_raw_a = 8388607;      /* open wire -> rail */
    joy_out_t o = sim_run(&s, 50);
    CHECK(o.fault == JOY_FAULT_SAT_A);
    CHECK(o.flags & JOY_F_FAULT);
    CHECK(o.throttle == 0 && o.steering == 0);
    s.use_force_raw_a = false;                                /* wire back, grip still held */
    o = sim_run(&s, 2000);
    CHECK(o.fault == JOY_FAULT_SAT_A);                        /* latched: no re-arm while gripped */
    CHECK(o.throttle == 0);
    s.grip = false; s.fx = 0;
    o = sim_run(&s, 1500);
    CHECK(o.flags & JOY_F_ARMED);                             /* released + stable -> re-armed */
    CHECK(o.fault == JOY_FAULT_NONE);
}

static void stale_channel_faults(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    take(&s); s.fx = 6;
    s.stop_a = true;                                          /* HX711 A stops converting */
    joy_out_t o = sim_run(&s, 30);
    o = sim_run(&s, 20);
    CHECK(o.fault == JOY_FAULT_STALE_A);
    CHECK(o.throttle == 0);
}

static void noise_jumps_fault(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    take(&s);
    s.noise_a = true;                                         /* signal wire open, not saturated */
    joy_out_t o = sim_run(&s, 60);
    CHECK(o.fault == JOY_FAULT_NOISE_A);
    CHECK(o.throttle == 0);
}

static void frozen_value_faults(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    take(&s); s.fx = 5; sim_run(&s, 300);
    s.use_force_raw_a = true; s.force_raw_a = 0;              /* DOUT stuck low: reads 0 forever */
    joy_out_t o = sim_run(&s, 700);
    CHECK(o.fault == JOY_FAULT_NOISE_A);
    CHECK(o.throttle == 0);
}

static void zero_out_of_range_refuses_to_arm(void)
{
    sim_t s; sim_init(&s, true);
    s.shift = 0.2 * JOY_CELL_FS_N * K_COUNTS_PER_N;           /* someone leans on it at power-up */
    joy_out_t o = sim_run(&s, 3000);
    CHECK(!(o.flags & JOY_F_ARMED));
    CHECK(o.fault == JOY_FAULT_ZERO_RANGE);
}

static void slow_drift_is_tracked_while_released(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    s.shift = 0.3 * K_COUNTS_PER_N;                           /* 0.3 N of creep */
    sim_run(&s, 60000);
    take(&s);
    joy_out_t o = sim_run(&s, 50);
    CHECK_NEAR(o.mag, 0, 0.05);
}

static void press(sim_t *s, joy_out_t *o)
{
    s->btn = true; *o = sim_run(s, 60); s->btn = false; *o = sim_run(s, 60);
}

static void mode_needs_neutral(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    joy_out_t o;
    take(&s); s.fx = 8;
    press(&s, &o);
    CHECK(o.mode == JOY_MODE_FORWARD);                        /* refused under force */
    CHECK(o.flags & JOY_F_MODE_REJECTED);
    s.fx = 0; sim_run(&s, 400);
    press(&s, &o);
    CHECK(o.mode == JOY_MODE_BACK);
    s.fx = -15; o = sim_run(&s, 100);
    CHECK(o.throttle < 0 && o.throttle >= -JOY_BACK_MAX - 1e-6);
    s.fx = 0; sim_run(&s, 400);
    press(&s, &o);
    CHECK(o.mode == JOY_MODE_PIVOT);
    s.fx = 8; s.fy = 8; o = sim_run(&s, 100);
    CHECK(o.throttle == 0 && o.steering > 0);
    s.fx = 0; s.fy = 0; sim_run(&s, 400);
    press(&s, &o);
    CHECK(o.mode == JOY_MODE_FORWARD);
}

static void mode_returns_to_forward(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    joy_out_t o;
    sim_run(&s, 400);
    press(&s, &o);
    CHECK(o.mode == JOY_MODE_BACK);
    o = sim_run(&s, JOY_MODE_RETURN_MS + 200);
    CHECK(o.mode == JOY_MODE_FORWARD);
}

static void button_bounce_is_one_press(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    joy_out_t o;
    sim_run(&s, 400);
    for (int i = 0; i < 3; i++) { s.btn = !s.btn; o = sim_run(&s, 10); }  /* chatter shorter than debounce */
    s.btn = true; o = sim_run(&s, 100); s.btn = false; o = sim_run(&s, 100);
    CHECK(o.mode == JOY_MODE_BACK);
}

static void calibration_fit_recovers_matrix(void)
{
    joy_cal_t truth = true_cal();
    joy_calfit_t f; joy_calfit_init(&f);
    const float dirs[] = { 0, 90, 180, 270, 45, 135, 225, 315 };
    for (int k = 0; k < 8; k++) {
        double F = 9.81 * 1.0, th = dirs[k] * M_PI / 180.0;
        double ra = K_COUNTS_PER_N * F * cos(th - ANG[0] * M_PI / 180.0);
        double rb = K_COUNTS_PER_N * F * cos(th - ANG[1] * M_PI / 180.0);
        joy_calfit_add(&f, (float)ra, (float)rb, (float)F, dirs[k]);
    }
    float m[2][2];
    CHECK(joy_calfit_solve(&f, m) == 0);
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) CHECK_NEAR(m[i][j], truth.m[i][j], 1e-3 * fabs(truth.m[i][j]) + 1e-9);
}

static void calibration_needs_four_directions(void)
{
    joy_calfit_t f; joy_calfit_init(&f);
    float m[2][2];
    joy_calfit_add(&f, 1e5f, 8e4f, 9.81f, 0);
    joy_calfit_add(&f, 1e5f, 8e4f, 9.81f, 0);
    joy_calfit_add(&f, -1e5f, -8e4f, 9.81f, 180);
    CHECK(joy_calfit_solve(&f, m) == -1);
    joy_calfit_add(&f, 2e5f, 1.6e5f, 19.6f, 1.5f);           /* 4 "directions", all r on one line */
    joy_calfit_add(&f, -2e5f, -1.6e5f, 19.6f, 181.5f);
    CHECK(joy_calfit_solve(&f, m) == -2);
}

static const float BAD[] = { NAN, INFINITY, -INFINITY };

static void non_finite_calibration_never_arms(void)
{
    for (int field = 0; field < 7; field++)
        for (int k = 0; k < 3; k++) {
            joy_cal_t cal = true_cal();
            if (field < 4) cal.m[field / 2][field % 2] = BAD[k];
            else if (field < 6) cal.zero0[field - 4] = BAD[k];
            else cal.m[0][0] = 1e30f;                         /* finite, but its N-per-count scale overflows */
            sim_t s; sim_init(&s, false); joy_core_set_cal(&s.c, &cal);
            joy_out_t o = sim_run(&s, 2000);
            CHECK(o.fault == JOY_FAULT_NO_CAL);
            CHECK(!(o.flags & (JOY_F_ARMED | JOY_F_CALIBRATED)));
            take(&s); s.fx = 10; s.fy = 5;
            o = sim_run(&s, 200);
            CHECK(o.fault == JOY_FAULT_NO_CAL);
            CHECK(!(o.flags & JOY_F_ARMED));
            CHECK(o.throttle == 0 && o.steering == 0);
        }
}

static void non_finite_calibration_disarms_and_a_good_one_recovers(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    take(&s); s.fx = 5;
    joy_cal_t bad = true_cal(), good = bad;
    bad.m[1][0] = NAN;
    joy_core_set_cal(&s.c, &bad);
    joy_out_t o = sim_run(&s, 10);
    CHECK(o.fault == JOY_FAULT_NO_CAL);
    CHECK(o.throttle == 0 && o.steering == 0);
    joy_core_set_cal(&s.c, &good);
    arm(&s);
    take(&s); s.fx = 5;
    o = sim_run(&s, 100);
    CHECK(o.fault == JOY_FAULT_NONE);
    CHECK(o.throttle > 0);
}

static void non_finite_force_faults(void)
{
    for (int k = 0; k < 4; k++) {
        sim_t s; sim_init(&s, true); arm(&s);
        take(&s); s.fx = 5; s.fy = 5;
        joy_out_t o = sim_run(&s, 100);
        CHECK(o.throttle > 0 && o.steering > 0);
        float good = s.c.zero[0];
        if (k < 3) s.c.zero[0] = BAD[k];
        else s.c.cal.m[0][0] = 1e20f;                         /* finite force, |F| overflows */
        joy_core_step(&s.c, s.t, true, false, &o);
        CHECK(o.fault == JOY_FAULT_NO_CAL);
        CHECK((o.flags & JOY_F_FAULT) && !(o.flags & JOY_F_ARMED));
        CHECK(o.throttle == 0 && o.steering == 0);
        CHECK(o.fx == 0 && o.fy == 0 && o.mag == 0);
        s.c.zero[0] = good; s.c.cal = true_cal();             /* latched: no re-arm while gripped */
        o = sim_run(&s, 2000);
        CHECK(o.fault == JOY_FAULT_NO_CAL);
        CHECK(o.throttle == 0 && o.steering == 0);
    }
}

static void calibration_refuses_non_finite_points(void)
{
    for (int arg = 0; arg < 4; arg++)
        for (int k = 0; k < 3; k++) {
            joy_calfit_t f; joy_calfit_init(&f);
            for (int i = 0; i < 4; i++) {
                float v[4] = { 1e5f, 8e4f, 9.81f, 90.0f * i };
                v[arg] = BAD[k];
                CHECK(joy_calfit_add(&f, v[0], v[1], v[2], v[3]) < 0);
            }
            CHECK(f.n == 0 && f.ndirs == 0);
            float m[2][2];
            CHECK(joy_calfit_solve(&f, m) == -1);
        }
}

static void calibration_fit_refuses_a_non_finite_matrix(void)
{
    for (int k = 0; k < 4; k++) {
        joy_calfit_t f; joy_calfit_init(&f);
        for (int i = 0; i < 4; i++) {
            double th = i * M_PI / 2;
            CHECK(joy_calfit_add(&f, (float)cos(th), (float)cos(th - ANG[1] * M_PI / 180), 9.81f, 90.0f * i) == 0);
        }
        f.F[0][0] = k < 3 ? BAD[k] : 1e300;                 /* k = 3: finite sums, the matrix overflows */
        float m[2][2] = { { 1, 2 }, { 3, 4 } };
        CHECK(joy_calfit_solve(&f, m) == -3);
        CHECK(m[0][0] == 1 && m[0][1] == 2 && m[1][0] == 3 && m[1][1] == 4);  /* an earlier fit is not damaged */
    }
}

/* armed and driving; the newest sample of both cells is stamped `lead` ms after s.t */
static joy_out_t step_with_lead(uint32_t t0, uint32_t lead)
{
    sim_t s; sim_init(&s, true); s.t0 = t0; arm(&s);
    take(&s); s.fx = 6;
    joy_out_t o = sim_run(&s, 100);
    CHECK(o.throttle > 0);
    for (int ch = 0; ch < 2; ch++) joy_core_sample(&s.c, ch, cell_raw(ch, 6, 0, 0), t0 + s.t + lead);
    joy_core_step(&s.c, t0 + s.t, true, false, &o);
    return o;
}

/* sim times: arm() ends at 1500 with a sample at 1500, step_with_lead() steps at 1600 */
static void sample_just_ahead_of_the_step_is_fresh(void)
{
    const uint32_t leads[] = { 0, 1, JOY_AHEAD_MS }, t0s[] = { 0, 0u - 1600u, 0u - 1601u, 0u - 1605u };
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 4; j++) {
            joy_out_t o = step_with_lead(t0s[j], leads[i]);
            CHECK(o.fault == JOY_FAULT_NONE);
            CHECK(o.flags & JOY_F_ARMED);
            CHECK(o.throttle > 0);
            CHECK(o.age_ms == 0);
        }
}

static void sample_far_ahead_of_the_step_faults(void)
{
    const uint32_t leads[] = { JOY_AHEAD_MS + 1, 1000, 0x7FFFFFFFu, 0x80000000u, 0u - JOY_STALE_MS - 1u };
    for (int i = 0; i < 5; i++) {
        joy_out_t o = step_with_lead(0, leads[i]);
        CHECK(o.fault == JOY_FAULT_STALE_A);
        CHECK(!(o.flags & JOY_F_ARMED));
        CHECK(o.throttle == 0 && o.steering == 0);
    }
}

static void old_sample_faults_after_30_ms_across_the_wrap(void)
{
    for (uint32_t k = 0; k <= 40; k++) {                      /* the clock wraps k ms after the last sample */
        sim_t s; sim_init(&s, true); s.t0 = 0u - 1500u - k; arm(&s);
        take(&s);
        joy_out_t o;
        for (uint32_t age = 1; age <= JOY_STALE_MS; age++) {
            joy_core_step(&s.c, s.t0 + s.t + age, true, false, &o);
            CHECK(o.fault == JOY_FAULT_NONE);
            CHECK(o.age_ms == age);
        }
        joy_core_step(&s.c, s.t0 + s.t + JOY_STALE_MS + 1, true, false, &o);
        CHECK(o.fault == JOY_FAULT_STALE_A);
        CHECK(!(o.flags & JOY_F_ARMED));
        CHECK(o.throttle == 0 && o.steering == 0);
        CHECK(o.age_ms == JOY_STALE_MS + 1);
    }
}

static void mode_rejected_ends_after_a_second_at_any_uptime(void)
{
    const uint32_t t0s[] = { 0, 0x7FFFF000u, 0x80000000u, 0xC0000000u, 0u - 3000u };
    for (int i = 0; i < 5; i++) {
        sim_t s; sim_init(&s, true); s.t0 = t0s[i]; arm(&s);
        joy_out_t o = sim_run(&s, 100);
        CHECK(!(o.flags & JOY_F_MODE_REJECTED));              /* nothing was refused yet */
        take(&s); s.fx = 8;
        press(&s, &o);
        CHECK(o.flags & JOY_F_MODE_REJECTED);
        o = sim_run(&s, JOY_MODE_REJECT_MS);
        CHECK(!(o.flags & JOY_F_MODE_REJECTED));
        s.t0 += 0x80000000u;                                  /* 24.8 days later */
        for (int ch = 0; ch < 2; ch++) joy_core_sample(&s.c, ch, cell_raw(ch, 8, 0, 0), s.t0 + s.t);
        joy_core_step(&s.c, s.t0 + s.t, true, false, &o);
        CHECK(!(o.flags & JOY_F_MODE_REJECTED));
    }
}

static void frozen_cell_does_not_arm_while_released(void)
{
    for (int k = 0; k < 2; k++) {                             /* frozen from power-up, or after arming */
        sim_t s; sim_init(&s, true);
        if (k) arm(&s);
        s.use_force_raw_a = true; s.force_raw_a = (int32_t)Z0[0];  /* exactly at its zero */
        sim_run(&s, 1000);
        int armed = 0; joy_out_t o = { 0 };
        for (int i = 0; i < 300; i++) { o = sim_run(&s, 10); armed += (o.flags & JOY_F_ARMED) != 0; }
        CHECK(armed == 0);
        CHECK(o.fault == (k ? JOY_FAULT_NOISE_A : JOY_FAULT_BOOT));
        s.use_force_raw_a = false;                                /* the cell comes back */
        o = sim_run(&s, 900);
        CHECK(!(o.flags & JOY_F_ARMED));
        o = sim_run(&s, 200);
        CHECK(o.flags & JOY_F_ARMED);
    }
}

static void rearming_after_a_fault_needs_a_new_second_of_data(void)
{
    for (int k = 0; k < 2; k++) {
        sim_t s; sim_init(&s, true); arm(&s);
        joy_out_t o;
        if (k == 0) {                                         /* 200 ms without samples */
            s.t += 200; joy_core_step(&s.c, s.t, false, false, &o);
            CHECK(o.fault == JOY_FAULT_STALE_A);
            s.next_sample = s.t + 2.5;
        } else {                                              /* one saturated sample */
            joy_core_sample(&s.c, 0, 8388607, s.t); joy_core_step(&s.c, s.t, false, false, &o);
            CHECK(o.fault == JOY_FAULT_SAT_A);
        }
        o = sim_run(&s, 950);
        CHECK(!(o.flags & JOY_F_ARMED));
        o = sim_run(&s, 100);
        CHECK(o.flags & JOY_F_ARMED);
    }
}

static void zero_tracking_has_a_total_bound(void)
{
    for (int dir = 0; dir < 360; dir += 45) {
        sim_t s; sim_init(&s, true); arm(&s);
        double ux = cos(dir * M_PI / 180), uy = sin(dir * M_PI / 180);
        for (int i = 0; i < 200; i++) { s.fx = 0.04 * i * ux; s.fy = 0.04 * i * uy; sim_run(&s, 1000); }  /* to 8 N */
        take(&s); sim_run(&s, 100);
        s.fx = s.fy = 0;                                      /* the load goes, no hand force */
        joy_out_t o = sim_run(&s, 200);
        CHECK(o.mag <= JOY_TRACK_TOTAL_N + 0.05);
        CHECK(o.throttle == 0 && o.steering == 0);
        s.grip = false; sim_run(&s, 100);
        s.fx = -0.4 * ux; s.fy = -0.4 * uy;                   /* near the bound it can still track back */
        o = sim_run(&s, 60000);
        CHECK(o.fault == JOY_FAULT_NONE);
    }
}

/* true reading (counts) of the simulated cells for a force F towards deg */
static void cal_reading(double F, double deg, float r[2])
{
    for (int ch = 0; ch < 2; ch++) r[ch] = (float)(K_COUNTS_PER_N * F * cos((deg - ANG[ch]) * M_PI / 180.0));
}

/* fit of n points: the force really pulls towards real[i], the operator typed typed[i] and typed_n[i] */
static int fit_points(int n, const float *real, const float *typed, const float *typed_n, float m[2][2])
{
    joy_calfit_t f; joy_calfit_init(&f);
    for (int i = 0; i < n; i++) {
        float r[2]; cal_reading(9.81, real[i], r);
        CHECK(joy_calfit_add(&f, r[0], r[1], typed_n ? typed_n[i] : 9.81f, typed[i]) == 0);
    }
    return joy_calfit_solve(&f, m);
}

static void calibration_refuses_useless_weights(void)
{
    joy_calfit_t f; joy_calfit_init(&f);
    const float bad[] = { 0, -9.81f, 0.0098f, JOY_DEADBAND_N * 0.99f, 98.1f };  /* 0 g, 1 kg typed as 1, 10 kg */
    for (int i = 0; i < 5; i++) CHECK(joy_calfit_add(&f, 1e6f, 8e5f, bad[i], 0) < 0);
    CHECK(f.n == 0 && f.ndirs == 0);
    CHECK(joy_calfit_add(&f, 1e6f, 8e5f, 2.0f * 9.80665f, 0) == 0);   /* a 2 kg weight is fine */
}

static void calibration_directions_must_surround_the_stick(void)
{
    float m[2][2];
    const float same[] = { 0, 360, 90, 180 }, neg[] = { -90, 270, 0, 180 }, wrap[] = { 359.5f, 0, 120, 240 }, near[] = { 0, 2, 4, 6 },
                half[] = { 0, 60, 120, 180 }, quarters[] = { 0, 90, 180, 270 }, rough[] = { 5, 85, 184, 266 };
    CHECK(fit_points(4, same, same, NULL, m) == -1);          /* 0 and 360 are one direction */
    CHECK(fit_points(4, wrap, wrap, NULL, m) == -1);
    CHECK(fit_points(4, neg, neg, NULL, m) == -1);
    CHECK(fit_points(4, near, near, NULL, m) == -2);
    CHECK(fit_points(4, half, half, NULL, m) == -2);
    CHECK(fit_points(4, quarters, quarters, NULL, m) == 0);
    CHECK(fit_points(4, rough, rough, NULL, m) == 0);
}

static void calibration_points_must_agree(void)
{
    float m[2][2];
    const float d4[] = { 0, 90, 180, 270 };
    const float d8[] = { 0, 45, 90, 135, 180, 225, 270, 315 };
    for (int a = 0; a < 8; a++)                               /* any two of the eight directions swapped */
        for (int b = a + 1; b < 8; b++) {
            float t[8]; memcpy(t, d8, sizeof t);
            t[a] = d8[b]; t[b] = d8[a];
            CHECK(fit_points(8, d8, t, NULL, m) == -4);
        }
    for (int a = 0; a < 4; a++) {                             /* one weight wrong by a factor of 2 or 5 */
        float w[4] = { 9.81f, 9.81f, 9.81f, 9.81f };
        w[a] = 9.81f / 5; CHECK(fit_points(4, d4, d4, w, m) == -4);
        w[a] = 9.81f / 2; CHECK(fit_points(4, d4, d4, w, m) == -4);
    }
    for (int k = 0; k < 256; k++) {                           /* strings off by +-5 deg are accepted */
        float t[8];
        for (int i = 0; i < 8; i++) t[i] = d8[i] + ((k >> i) & 1 ? 5.0f : -5.0f);
        CHECK(fit_points(8, d8, t, NULL, m) == 0);
        if (k < 16) CHECK(fit_points(4, d4, (float[]){ d4[0] + ((k & 1) ? 5 : -5), d4[1] + ((k & 2) ? 5 : -5),
                                     d4[2] + ((k & 4) ? 5 : -5), d4[3] + ((k & 8) ? 5 : -5) }, NULL, m) == 0);
    }
}

static void useless_stored_calibration_never_arms(void)
{
    for (int k = 0; k < 6; k++) {
        joy_cal_t cal = true_cal();
        if (k == 0) memset(cal.m, 0, sizeof cal.m);                                    /* fitted from 0 g */
        if (k == 1) { cal.m[0][1] = -cal.m[0][0]; cal.m[1][1] = -cal.m[1][0]; }        /* cells parallel */
        if (k == 2) cal.m[0][1] = cal.m[1][1] = 0;                                     /* cell B ignored */
        if (k == 3) for (int i = 0; i < 4; i++) cal.m[i / 2][i % 2] *= 0.01f;          /* never leaves the deadband */
        if (k == 4) for (int i = 0; i < 4; i++) cal.m[i / 2][i % 2] *= 2;              /* 1000 g typed as 2000 */
        if (k == 5) for (int i = 0; i < 4; i++) cal.m[i / 2][i % 2] *= 0.5f;
        sim_t s; sim_init(&s, false); joy_core_set_cal(&s.c, &cal);
        joy_out_t o = sim_run(&s, 2000);
        CHECK(o.fault == JOY_FAULT_NO_CAL);
        CHECK(!(o.flags & JOY_F_ARMED));
    }
}

static void failed_fit_leaves_nothing_to_save(void)
{
    joy_calfit_t f; joy_calfit_init(&f);
    const float zero0[2] = { 12000, -8000 };
    joy_cal_t cal = { 0 };
    for (int i = 0; i < 4; i++) {
        float r[2]; cal_reading(9.81, 90.0 * i, r);
        joy_calfit_add(&f, r[0], r[1], 9.81f, 90.0f * i);
    }
    CHECK(joy_calfit_finish(&f, zero0, &cal) == 0);
    CHECK(cal.valid && cal.zero0[0] == 12000 && cal.zero0[1] == -8000);
    joy_calfit_init(&f);
    CHECK(joy_calfit_finish(&f, zero0, &cal) == -1);
    CHECK(!cal.valid);
}

static void calibration_window_must_be_full_and_steady(void)
{
    sim_t s; sim_init(&s, false);
    float zero[2], r[2], pp0, pp;
    sim_run(&s, 500);
    CHECK(!joy_core_window(&s.c, zero, &pp0));                /* half a second only */
    sim_run(&s, 1000);
    CHECK(joy_core_window(&s.c, zero, &pp0));
    CHECK_NEAR(zero[0], Z0[0], 1); CHECK_NEAR(zero[1], Z0[1], 1);
    s.fx = 9.81;
    for (int i = 0; i < 12; i++) {                            /* the weight arrived i * 0.1 s ago */
        sim_run(&s, 100);
        CHECK(joy_core_window(&s.c, r, &pp));
        CHECK(joy_calfit_steady(r[0] - zero[0], r[1] - zero[1], pp) == (i >= 9));
    }
    CHECK(!joy_calfit_steady(1e5f, 8e4f, NAN));
    CHECK(!joy_calfit_steady(0, 0, 2));
}

static void numbers_are_parsed_strictly(void)
{
    const char *bad[] = { "", "abc", "10x", "1000g", "1,5", "nan", "inf", "-inf", "1e999", "--5" };
    float v = 7;
    for (int i = 0; i < 10; i++) CHECK(!joy_parse_num(bad[i], &v));
    CHECK(v == 7);
    CHECK(joy_parse_num("-90", &v) && v == -90);
    CHECK(joy_parse_num("1000.5", &v) && v == 1000.5f);
}

/* ---- realistic input: conversions every 12.5 ms that settle over 4 samples, noise at the limit of the
 * build guide (sd 100 counts), and a hand: slow force changes along and across the push, and tremor ---- */
typedef struct {
    sim_t s;
    uint32_t rng, seed;
    double fx, fy, tx, ty, rate;      /* hand force now, its target, N/ms */
    double slow[2], ph;               /* relative slow changes (sd 1), tremor phase */
    double hand;                      /* 1 = the usual unsteadiness (2 % along, 1 % across, 0.3 % tremor), 0 = none */
    double acc[2], conv[2][4];
    double base;                      /* unsteadiness that does not depend on the force, N */
    int ms, settle, lost, lost_at;    /* lost: bit 0 cell A, bit 1 cell B */
    double lost_raw, lost_noise, fade; /* what a lost cell reads, its noise (sd, counts), ms to get there */
    double zs[2];                     /* zero shift of each cell, counts */
    int corrupt_every; int32_t corrupt; long n;
    joy_out_t o;
    int faults, max_out;              /* over the last real_run() */
} real_t;

static double rnd(real_t *r)  /* normal, sd 1 */
{
    double x = -6;
    for (int i = 0; i < 12; i++) {
        r->rng ^= r->rng << 13; r->rng ^= r->rng >> 17; r->rng ^= r->rng << 5;
        x += r->rng / 4294967296.0;
    }
    return x;
}

static double uni(real_t *r) { rnd(r); return r->rng / 4294967296.0; }

static void real_init(real_t *r, uint32_t seed)
{
    memset(r, 0, sizeof *r);
    sim_init(&r->s, true);
    r->s.c.cal.valid = true;          /* also at 30 deg, which is refused as the old layout */
    r->rng = seed * 2654435761u + 1u; r->hand = 1; r->settle = 4; r->rate = 1;
}

static void real_zero_shift(real_t *r, double a, double b)   /* N of each cell */
{
    r->zs[0] = a * K_COUNTS_PER_N; r->zs[1] = b * K_COUNTS_PER_N;
    for (int ch = 0; ch < 2; ch++) r->s.c.cal.zero0[ch] += (float)r->zs[ch];
}

static void real_run(real_t *r, int ms)
{
    r->faults = 0; r->max_out = 0;
    for (int k = 0; k < ms; k++) {
        r->ms++;
        double dx = r->tx - r->fx, dy = r->ty - r->fy, d = hypot(dx, dy);
        if (d > r->rate) { dx *= r->rate / d; dy *= r->rate / d; }
        r->fx += dx; r->fy += dy;
        for (int i = 0; i < 2; i++) r->slow[i] += -r->slow[i] / 150 + rnd(r) * sqrt(2.0 / 150);
        r->ph += 2 * M_PI * 9 / 1000;
        double al = r->hand * 0.02 * r->slow[0], ac = r->hand * (0.01 * r->slow[1] + 0.003 * sin(r->ph));
        double fx = r->fx * (1 + al) - r->fy * ac, fy = r->fy * (1 + al) + r->fx * ac;
        fx += r->base * r->slow[0]; fy += r->base * r->slow[1];
        for (int ch = 0; ch < 2; ch++) {
            double v = Z0[ch] + r->zs[ch] + K_COUNTS_PER_N * (fx * cos(ANG[ch] * M_PI / 180) + fy * sin(ANG[ch] * M_PI / 180));
            double w = !(r->lost >> ch & 1) ? 0 : r->fade > 0 ? fmin(1, (r->ms - r->lost_at) / r->fade) : 1;
            r->acc[ch] += v * (1 - w) + r->lost_raw * w;
        }
        if (r->ms % 25 == 12 || r->ms % 25 == 0) {
            int n = r->ms % 25 ? 12 : 13;
            for (int ch = 0; ch < 2; ch++) {
                double sum = 0;
                memmove(&r->conv[ch][1], &r->conv[ch][0], 3 * sizeof(double));
                r->conv[ch][0] = r->acc[ch] / n; r->acc[ch] = 0;
                for (int i = 0; i < r->settle; i++) sum += r->conv[ch][i];
                int32_t raw = (int32_t)lround(sum / r->settle + (r->lost >> ch & 1 && r->lost_noise > 0 ? r->lost_noise : 100) * rnd(r));
                if (ch == 0 && r->corrupt_every && r->n % r->corrupt_every == 0) raw = r->corrupt;
                joy_core_sample(&r->s.c, ch, raw, (uint32_t)r->ms);
            }
            r->n++;
        }
        if (r->ms % 10 == 0) {
            joy_core_step(&r->s.c, (uint32_t)r->ms, r->s.grip, false, &r->o);
            if (r->o.fault != JOY_FAULT_NONE) r->faults++;
            int m = (int)lround(1000 * fmax(fabs(r->o.throttle), fabs(r->o.steering)));
            if (m > r->max_out) r->max_out = m;
        }
    }
}

/* the hand goes to a force of f towards deg, in rise ms */
static void real_push(real_t *r, double f, double deg, double rise)
{
    r->tx = f * cos(deg * M_PI / 180); r->ty = f * sin(deg * M_PI / 180);
    r->rate = hypot(r->tx - r->fx, r->ty - r->fy) / rise;
}

static void real_arm(real_t *r)
{
    real_run(r, 1500);
    CHECK(r->o.flags & JOY_F_ARMED);
    r->s.grip = true;
    real_run(r, 350);                 /* neutral with the grip closed */
}

/* fast pushes, quick releases and full-force jabs to the end stops, in every direction */
static void normal_use_does_not_fault(void)
{
    static const struct { double f, rise, hold, fall; } use[] = {
        { 4, 300, 600, 300 }, { 15, 50, 500, 50 }, { 15, 20, 300, 5 }, { 23, 10, 30, 10 }, { 23, 10, 10, 10 }, { 8, 1, 1000, 1 },
        { 20, 300, 400, 400 },                                /* let go slowly: across one cell only the other moves */
    };
    int bad = 0;
    for (int settle = 1; settle <= 4; settle += 3)
        for (int u = 0; u < 7; u++)
            for (int deg = 0; deg < 360; deg += 5) {
                real_t r; real_init(&r, (uint32_t)(deg * 10 + u + 1)); r.settle = settle;
                real_arm(&r); r.base = 0.08;
                for (int k = 0; k < 2; k++) {
                    real_push(&r, use[u].f, deg, use[u].rise); real_run(&r, (int)(use[u].rise + use[u].hold));
                    bad += r.faults > 0;
                    if (use[u].hold >= 300) CHECK(r.o.mag > 0.8 * use[u].f);
                    real_push(&r, 0, 0, use[u].fall); real_run(&r, (int)use[u].fall + 300);
                    bad += r.faults > 0;
                    CHECK(r.o.throttle == 0 && r.o.steering == 0);
                }
            }
    CHECK(bad == 0);
}

static void isolated_corrupt_samples_never_drive(void)
{
    static const int32_t val[] = { 6000000, -6000000, 1000000, -1000000, 0x155555 };
    for (int v = 0; v < 5; v++)
        for (int every = 2; every <= 100; every += every < 12 ? 1 : 11) {
            real_t r; real_init(&r, 5); real_arm(&r);
            r.corrupt_every = every; r.corrupt = val[v];
            if (every == 2) {                                 /* not isolated: a fault within 100 ms */
                real_run(&r, 100); CHECK(r.o.fault == JOY_FAULT_NOISE_A); continue;
            }
            real_run(&r, 10000);
            CHECK(r.max_out == 0);
            if (every <= 23) CHECK(r.o.fault == JOY_FAULT_NOISE_A);   /* frequent ones are a fault */
            if (every >= 34) CHECK(r.faults == 0);
        }
}

/* more than the hand really asks for, or the other way; less is only a short weakness while a step is judged */
static double output_error(const real_t *r)
{
    float t, st;
    joy_shape((float)r->fx, (float)r->fy, r->o.mode, &t, &st);
    double a = r->o.throttle * t < 0 ? fabs(r->o.throttle) : fabs(r->o.throttle) - fabs(t);
    double b = r->o.steering * st < 0 ? fabs(r->o.steering) : fabs(r->o.steering) - fabs(st);
    return fmax(0, fmax(a, b));
}

typedef struct { int wrong_ms, zero_after_ms; uint8_t fault; } loss_t;

/* The cells in `lost` (bits) go to `raw` while the rider pushes. wrong_ms: output not zero and off by > 100 of 1000. */
static loss_t lose_cell(real_t *r, int lost, double raw, double fade_ms, double noise, double f, double deg)
{
    loss_t l = { 0, 0, 0 };
    real_arm(r);
    real_push(r, f, deg, 200); real_run(r, 1000);
    CHECK(r->o.fault == JOY_FAULT_NONE);
    r->lost = lost; r->lost_raw = raw; r->fade = fade_ms; r->lost_noise = noise; r->lost_at = r->ms;
    for (int t = 10; t <= fade_ms + 1500; t += 10) {
        real_run(r, 10);
        if (r->max_out) l.zero_after_ms = t;
        if (r->max_out && output_error(r) > 0.1) l.wrong_ms += 10;
        if (!l.fault) l.fault = r->o.fault;
    }
    return l;
}

static void lost_cell_never_steers(void)
{
    static const double zs[][2] = { { 0, 0 }, { 0.5, -0.5 }, { -1, -1 }, { 0.7, 0.2 } };
    static const struct { double raw, noise; } dead[] = { { 0, 100 }, { 0, 1500 }, { -3e5, 100 }, { 12e5, 100 } };
    int cases = 0, late = 0;
    for (int ang = 30; ang <= 90; ang += 30)
        for (int settle = 1; settle <= 4; settle += 3)
            for (int cell = 0; cell < 2; cell++)
                for (int d = 0; d < 4; d++)
                    for (int z = 0; z < 4; z++)
                        for (int deg = z * 5; deg < 360; deg += ang == 60 ? 20 : 60) {
                            ANG[1] = ang;
                            real_t r; real_init(&r, (uint32_t)(deg + 1000 * z)); r.settle = settle;
                            real_zero_shift(&r, zs[z][0], zs[z][1]);
                            double before = Z0[cell] + r.zs[cell] + K_COUNTS_PER_N * 8 * cos((deg - ANG[cell]) * M_PI / 180);
                            double step = fabs(before - dead[d].raw) * r.s.c.cal.m[1][1];   /* N of force */
                            loss_t l = lose_cell(&r, 1 << cell, dead[d].raw, 0, dead[d].noise, 8, deg);
                            if (step < 2) {                   /* too small to see as a step: only the level 0 is found */
                                if (dead[d].raw == 0) CHECK(l.wrong_ms <= 300);
                                continue;
                            }
                            if (ang == 30 && dead[d].noise > 100) continue;   /* the noise counts 2.3 x there: not covered */
                            cases++;
                            CHECK(l.wrong_ms <= 20);
                            late += l.zero_after_ms > 160;
                        }
    ANG[1] = 60;
    CHECK(cases > 1000);
    CHECK(late * 100 <= cases);                               /* the hand's own movement can hide a step */
}

static void lost_cell_while_idle_never_drives(void)
{
    for (int cell = 0; cell < 2; cell++)
        for (int deg = 0; deg < 360; deg += 15) {
            real_t r; real_init(&r, (uint32_t)(deg + 1)); r.lost = 1 << cell;  /* dead since before the zero */
            real_arm(&r);
            int worst = 0;
            real_push(&r, 10, deg, 200);
            for (int t = 0; t < 1500; t += 10) { real_run(&r, 10); if (r.max_out > worst) worst = r.max_out; }
            CHECK(worst == 0);
            if (fabs(cos((deg - ANG[!cell]) * M_PI / 180)) < 0.2) continue;    /* the live cell hardly sees it */
            CHECK(r.o.fault == JOY_FAULT_NOISE_A + cell);
        }
}

static void fading_cell_is_stopped_when_it_reaches_zero(void)
{
    for (int cell = 0; cell < 2; cell++)
        for (int fade = 50; fade <= 3200; fade *= 2) {
            real_t r; real_init(&r, (uint32_t)fade);
            loss_t l = lose_cell(&r, 1 << cell, 0, fade, 100, 8, 20);
            CHECK(l.zero_after_ms <= fade + 225);             /* wrong until then: a known limit, see the README */
            CHECK(l.fault == JOY_FAULT_NOISE_A + cell);
        }
}

static void stuck_low_under_load_stops(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    take(&s); s.fx = 8; joy_out_t o = sim_run(&s, 500);
    float before = o.throttle;
    s.use_force_raw_a = true; s.force_raw_a = 0;              /* DOUT stuck low */
    for (int i = 0; i < 100; i++) {
        o = sim_run(&s, 10);
        if (o.throttle != 0 || o.steering != 0) {             /* held for a moment, then zero */
            CHECK(i < 16);
            CHECK_NEAR(o.throttle, before, 0.05); CHECK_NEAR(o.steering, 0, 0.1);
        }
    }
    CHECK(o.fault == JOY_FAULT_NOISE_A);
}

/* ---- ordinary rides: a new push every 0.6 to 2 s, reached smoothly; counts output cuts and faults ---- */
typedef struct { double cuts, faults, lag; } ride_t;   /* per minute; share of frames off by > 100 of 1000 */

static ride_t ride(int minutes, double fmin, double fmax, double dir, double spread, double tmin, double tmax,
                   double hand, double shake, double shake_hz, int settle)
{
    ride_t n = { 0, 0, 0 };
    for (int m = 0; m < minutes; m++) {
        real_t r; real_init(&r, (uint32_t)(m + 1)); r.settle = settle;
        real_arm(&r);
        r.hand = 0; r.base = hand; r.rate = 1e9;
        double x0 = 0, y0 = 0, x1 = 0, y1 = 0, T = 1, hold = 0, t = 1e9, ph = 0;
        bool cut = false, off = false;
        for (int k = 0; k < 6000 && r.o.fault == JOY_FAULT_NONE; k++) {
            for (int i = 0; i < 10; i++) {
                if (t > T + hold) {
                    double f = fmin + uni(&r) * (fmax - fmin), a = (dir + (2 * uni(&r) - 1) * spread) * M_PI / 180;
                    x0 = x1; y0 = y1; x1 = f * cos(a); y1 = f * sin(a);
                    T = tmin + uni(&r) * (tmax - tmin); hold = 600 + uni(&r) * 1400; t = 0;
                }
                double q = ++t < T ? t / T : 1; q = q * q * q * (10 - 15 * q + 6 * q * q);   /* minimum jerk */
                ph += 2 * M_PI * shake_hz / 1000;
                r.tx = x0 + (x1 - x0) * q + shake * sin(ph) * cos(m); r.ty = y0 + (y1 - y0) * q + shake * sin(ph) * sin(m);
                real_run(&r, 1);
            }
            float st, sr;
            joy_shape(r.o.fx, r.o.fy, r.o.mode, &st, &sr);
            bool zero = r.o.throttle == 0 && r.o.steering == 0;
            off = zero && fabsf(st) + fabsf(sr) > 0.08f;
            n.cuts += off && !cut; cut = off;
            n.lag += !zero && hypot(st - r.o.throttle, sr - r.o.steering) > 0.1;
        }
        n.faults += r.o.fault != JOY_FAULT_NONE;
    }
    n.cuts /= minutes; n.faults /= minutes; n.lag /= minutes * 6000.0;
    return n;
}

static void ordinary_rides_are_not_cut(void)
{
    static const struct { const char *name; double fmin, fmax, dir, spread, tmin, tmax, hand, shake, hz, cuts; } R[] = {
        { "calm",                4, 10,  0, 45, 400, 800, 0.08, 0,   0, 0.8 },
        { "normal",              4, 12,  0, 60, 150, 400, 0.08, 0,   0, 0.6 },
        { "brisk",               4, 15,  0, 70,  80, 200, 0.08, 0,   0, 2.5 },
        { "pivoting right",      3, 10, 90, 10, 150, 400, 0.08, 0,   0, 2.5 },
        { "tremor 5 Hz 1.5 N",   4, 10,  0, 45, 200, 500, 0.08, 1.5, 5, 1.5 },
        { "rough 8 Hz 2 N",      4, 10,  0, 45, 200, 500, 0.08, 2,   8, 1.5 },
    };
    for (int ang = 30; ang <= 90; ang += 30)
        for (int i = 0; i < 6; i++)
            for (int settle = 1; settle <= 4; settle += 3) {
                if (ang != 60 && (i != 1 || settle != 4)) continue;
                ANG[1] = ang;
                ride_t n = ride(ang == 60 ? 5 : 3, R[i].fmin, R[i].fmax, R[i].dir, R[i].spread, R[i].tmin, R[i].tmax, R[i].hand, R[i].shake, R[i].hz, settle);
                printf("  %d deg, settle %d, %-18s %5.1f cuts/min, %.1f faults/min, held %.1f %%\n", ang, settle, R[i].name, n.cuts, n.faults, 100 * n.lag);
                CHECK(n.cuts <= (ang == 30 ? 2 : 1) * R[i].cuts);
                CHECK(n.faults == 0);
            }
    ANG[1] = 60;
}

static void isolated_corrupt_samples_do_not_disturb_a_push(void)
{
    for (int v = 0; v < 2; v++) {
        real_t r; real_init(&r, 6); real_arm(&r);
        real_push(&r, 8, 0, 200); real_run(&r, 1000);         /* 8 N forward: throttle 371 */
        r.corrupt_every = 40; r.corrupt = v ? 1000000 : -1000000;
        for (int i = 0; i < 1000; i++) {
            real_run(&r, 10);
            CHECK(r.o.fault == JOY_FAULT_NONE);
            CHECK_NEAR(r.o.throttle, 0.371, 0.1); CHECK_NEAR(r.o.steering, 0, 0.1);
        }
    }
}

static void easing_off_quickly_does_not_fault(void)
{
    for (int deg = 0; deg < 360; deg += 5) {                  /* 15 to 5 N in 20 ms */
        real_t r; real_init(&r, (uint32_t)(deg + 1)); r.hand = 0; real_arm(&r); r.base = 0.08;
        real_push(&r, 15, deg, 200); real_run(&r, 700);
        real_push(&r, 5, deg, 20); real_run(&r, 1000);
        CHECK(r.o.fault == JOY_FAULT_NONE);
        CHECK_NEAR(r.o.mag, 5, 0.5);
    }
}

static void calibration_of_the_old_layout_is_refused(void)
{
    const double ang[] = { 30, 40, -30, 150, 50, 60, 70, 90, 120 };
    for (int i = 0; i < 9; i++) {
        ANG[1] = ang[i];
        joy_cal_t cal = true_cal();
        joy_calfit_t f; joy_calfit_init(&f);
        for (int k = 0; k < 8; k++) { float r[2]; cal_reading(9.81, 45 * k, r); joy_calfit_add(&f, r[0], r[1], 9.81f, 45.0f * k); }
        float m[2][2];
        CHECK_NEAR(joy_cal_angle(&cal), fabs(sin(ang[i] * M_PI / 180)) == 1 ? 90 : asin(fabs(sin(ang[i] * M_PI / 180))) * 180 / M_PI, 0.1);
        CHECK(joy_cal_usable(&cal) == (i >= 4));              /* 45 deg and more apart */
        CHECK((joy_calfit_solve(&f, m) == 0) == (i >= 4));
        sim_t s; sim_init(&s, true); joy_out_t o = sim_run(&s, 2000);
        CHECK(o.fault == (i >= 4 ? JOY_FAULT_NONE : JOY_FAULT_NO_CAL));
    }
    ANG[1] = 60;
}

static void noise_does_not_revive_a_dead_cell(void)
{
    for (int cell = 0; cell < 2; cell++)
        for (int len = 1; len <= 3; len++)                    /* samples in the burst */
            for (int at = 120; at <= 400; at += 20)
                for (int lvl = 0; lvl < 2; lvl++) {           /* dead at 0 or stuck elsewhere */
                    real_t r; real_init(&r, (uint32_t)(at + len)); real_arm(&r);
                    real_push(&r, 8, 20, 200); real_run(&r, 1000);
                    double raw = lvl ? -3e5 : 0;
                    r.lost = 1 << cell; r.lost_raw = raw;
                    int wrong = 0;                            /* frames, 10 ms each */
                    for (int t = 0; t < 1500; t++) {
                        r.lost_raw = raw + (t >= at && t < at + len * 12.5 ? 2e5 : 0);
                        real_run(&r, 1);
                        wrong += t > 30 && r.max_out && output_error(&r) > 0.1;
                    }
                    CHECK(wrong <= 15);                       /* the burst itself, then zero again */
                    CHECK(r.o.fault == JOY_FAULT_NOISE_A + cell);
                }
}

static void both_cells_lost_faults(void)
{
    static const double zs[][2] = { { 2, -2 }, { -2, 2 }, { 1, -1 }, { 1.5, 1.5 }, { -0.8, 0 } };
    for (int z = 0; z < 5; z++)
        for (int idle = 0; idle < 3; idle++) {                /* pushing, gripped at rest, not gripped */
            real_t r; real_init(&r, (uint32_t)(z + 1)); real_zero_shift(&r, zs[z][0] , zs[z][1]);
            for (int ch = 0; ch < 2; ch++) { r.zs[ch] -= Z0[ch]; r.s.c.cal.zero0[ch] -= (float)Z0[ch]; }
            real_arm(&r);
            if (idle < 2) real_push(&r, idle ? 0 : 8, 30, 200);
            if (idle == 2) r.s.grip = false;
            real_run(&r, 1000);
            CHECK(r.o.flags & JOY_F_ARMED);
            r.lost = 3; r.lost_raw = 0; r.tx = r.ty = 0; r.rate = 1e9;   /* and the hand lets go */
            real_run(&r, 300);
            CHECK(r.o.fault == JOY_FAULT_NOISE_A);
            real_run(&r, 500); CHECK(r.max_out == 0);
            r.lost = 0; r.tx = 8; real_run(&r, 1500);         /* contact is back, still gripped */
            CHECK(r.max_out == 0 || idle == 2);
            if (idle == 2) continue;
            r.tx = 0; real_run(&r, 1500); CHECK(!(r.o.flags & JOY_F_ARMED));
            r.s.grip = false; real_run(&r, 1500); CHECK(r.o.flags & JOY_F_ARMED);
        }
}

static void supply_dropout_needs_a_new_grip(void)            /* zeros close to raw 0, as calibrated: 0.12 and -0.08 N */
{
    for (int gap = 300; gap <= 1500; gap += 100) {
        real_t r; real_init(&r, (uint32_t)gap); real_arm(&r);
        real_push(&r, 8, 0, 200); real_run(&r, 1000); CHECK(r.max_out > 0);
        r.lost = 3; r.lost_raw = 0; real_run(&r, gap); r.lost = 0;
        real_run(&r, 1500); CHECK(r.max_out == 0);
        CHECK(r.o.fault == JOY_FAULT_NOISE_A);
    }
    for (int k = 0; k < 20; k++) {                            /* but resting on the grip is no dropout */
        real_t r; real_init(&r, (uint32_t)k + 1);
        if (k >= 10) real_zero_shift(&r, -Z0[0] / K_COUNTS_PER_N, -Z0[1] / K_COUNTS_PER_N);   /* zeros at raw 0 */
        real_arm(&r); r.base = k >= 15 ? 0 : 0.03;
        real_run(&r, 20000); CHECK(r.o.fault == JOY_FAULT_NONE);
    }
}

static void dead_inputs_do_not_arm(void)
{
    for (int lost = 1; lost <= 3; lost++) {
        real_t r; real_init(&r, 1); real_zero_shift(&r, 0.9, -0.9);
        r.lost = lost; r.s.grip = false; real_run(&r, 3000);
        CHECK(!(r.o.flags & JOY_F_ARMED));
        CHECK(r.o.fault == JOY_FAULT_ZERO_RANGE);
        r.lost = 0; real_run(&r, 1500);
        CHECK(r.o.fault == JOY_FAULT_NONE);
    }
}

static void returning_contact_does_not_hold_the_dead_level(void)
{
    for (int cell = 0; cell < 2; cell++)
        for (int gap = 150; gap <= 900; gap += 50)
            for (int lvl = 0; lvl < 2; lvl++) {
                real_t r; real_init(&r, (uint32_t)gap); real_arm(&r);
                real_push(&r, 8, 20, 200); real_run(&r, 1000);
                r.lost = 1 << cell; r.lost_raw = lvl ? -3e5 : 0; real_run(&r, gap);
                r.lost = 0;
                int wrong = 0;
                for (int t = 0; t < 500; t += 10) { real_run(&r, 10); wrong += r.max_out && output_error(&r) > 0.1; }
                CHECK(wrong <= 5);                            /* the settling of the converter */
            }
}

static void calibration_scale_must_fit_the_cells(void)
{
    const float d8[] = { 0, 45, 90, 135, 180, 225, 270, 315 };
    for (int ang = 60; ang <= 120; ang += 30)
        for (int i = 0; i < 7; i++) {                         /* every weight wrong by the same factor */
            const float k[] = { 0.2f, 0.5f, 0.8f, 1, 1.2f, 2, 2.2f };
            ANG[1] = ang;
            float w[8], m[2][2]; for (int j = 0; j < 8; j++) w[j] = 9.81f * k[i];
            CHECK(fit_points(8, d8, d8, w, m) == (i >= 2 && i <= 4 ? 0 : -5));
        }
    ANG[1] = 60;
    joy_cal_t cal = true_cal();
    for (int ch = 0; ch < 2; ch++) CHECK_NEAR(joy_cal_mvv(&cal, ch), 1e5 * JOY_CELL_FS_N / 2147484, 0.001);
}

/* the index of the only suspect, -1 none, -2 several; *has: is `bad` one of them */
static int suspects(int n, const float *real, const float *typed, const float *w, int bad, bool *has)
{
    joy_calfit_t f; joy_calfit_init(&f);
    for (int i = 0; i < n; i++) { float r[2]; cal_reading(9.81, real[i], r); joy_calfit_add(&f, r[0], r[1], w[i], typed[i]); }
    int res = -1; *has = false;
    for (int i = 0; i < n; i++)
        if (joy_calfit_agrees_without(&f, i)) { res = res == -1 ? i : -2; *has |= i == bad; }
    return res;
}

static void bad_calibration_point_is_named(void)
{
    const float d8[] = { 0, 45, 90, 135, 180, 225, 270, 315 };
    float m[2][2]; bool has;
    for (int k = 0; k < 8; k++) {
        float w[8], t[8]; for (int i = 0; i < 8; i++) { w[i] = 9.81f; t[i] = d8[i] + (i % 3 - 1) * 2.0f; }
        CHECK(suspects(8, d8, t, w, k, &has) == -2);          /* nothing wrong: every point can go */
        w[k] = 9.81f * 2; CHECK(fit_points(8, d8, t, w, m) == -4); CHECK(suspects(8, d8, t, w, k, &has) == k);
        w[k] = 9.81f / 2; CHECK(fit_points(8, d8, t, w, m) == -4); CHECK(suspects(8, d8, t, w, k, &has) == k);
        w[k] = 9.81f; t[k] += 180; CHECK(fit_points(8, d8, t, w, m) == -4); CHECK(suspects(8, d8, t, w, k, &has) == k);
        t[k] += 180 + 45.0f; CHECK(suspects(8, d8, t, w, k, &has) == k);
    }
    for (int k = 0; k < 4; k++) {                             /* 4 points: the bad one is among those named */
        const float d4[] = { 0, 90, 180, 270 }; float w[4] = { 9.81f, 9.81f, 9.81f, 9.81f };
        w[k] *= 2; suspects(4, d4, d4, w, k, &has); CHECK(has);
    }
}

/* GRIP is the contact and nothing else; NOT_NEUTRAL stays set until the force itself was neutral for a while */
static void gripping_while_pushing_is_not_neutral(void)
{
    for (int mode = 0; mode < 3; mode++)
        for (int deg = 0; deg < 360; deg += 20)
            for (int late = 0; late <= 250; late += 125) {    /* the push comes this long after the grip, 0 = before it */
                real_t r; real_init(&r, (uint32_t)(deg + late + 1)); r.s.grip = false;
                real_run(&r, 1500); r.s.c.mode = (uint8_t)mode;
                CHECK((r.o.flags & (JOY_F_ARMED | JOY_F_NOT_NEUTRAL)) == JOY_F_ARMED);
                if (!late) { real_push(&r, 5, deg, 100); real_run(&r, 200); CHECK(!(r.o.flags & JOY_F_GRIP)); }
                r.s.grip = true; real_run(&r, 10);            /* seen in the very next frame, whatever the force */
                CHECK(r.o.flags & JOY_F_GRIP); CHECK(r.o.flags & JOY_F_NOT_NEUTRAL);
                real_run(&r, late); real_push(&r, 5, deg, 10);
                for (int t = 0; t < 3000; t += 10) {
                    real_run(&r, 10);
                    CHECK(r.o.flags & JOY_F_GRIP); CHECK(r.o.flags & JOY_F_NOT_NEUTRAL);
                    CHECK(r.max_out == 0 && r.o.fx == 0 && r.o.fy == 0);
                }
                real_push(&r, 0, 0, 50); real_run(&r, 450);   /* really neutral: now it drives */
                CHECK(!(r.o.flags & JOY_F_NOT_NEUTRAL));
                r.s.c.mode = 0; real_push(&r, 8, 45, 100); real_run(&r, 300);
                CHECK(r.max_out > 0); CHECK(r.o.fx > 0);
                real_push(&r, 8, 180, 100); real_run(&r, 1000);
                CHECK(!(r.o.flags & JOY_F_NOT_NEUTRAL));      /* pulling back later does not stop the chair */
                r.s.grip = false; real_run(&r, 10);
                CHECK(!(r.o.flags & (JOY_F_GRIP | JOY_F_NOT_NEUTRAL)));
            }
    sim_t s; sim_init(&s, false); s.grip = true;              /* no calibration, no zero: neutral is not known */
    joy_out_t o = sim_run(&s, 2000);
    CHECK(o.flags & JOY_F_GRIP); CHECK(o.flags & JOY_F_NOT_NEUTRAL);
}

static void letting_go_is_never_held(void)
{
    for (int settle = 1; settle <= 4; settle += 3)
        for (int deg = 0; deg < 360; deg += 5) {              /* at 90 and 150 deg the release is a step of one cell alone */
            real_t r; real_init(&r, (uint32_t)(deg + 1)); r.settle = settle; real_arm(&r);
            real_push(&r, 8, deg, 200); real_run(&r, 1000);
            real_push(&r, 0, 0, 2); real_run(&r, 80);         /* 4 samples, the median and a step */
            real_run(&r, 500); CHECK(r.max_out == 0);
        }
}

/* 80 ms after the hand changed the push the old command must not act against the new one */
static void a_pull_back_is_not_held_up(void)
{
    for (int settle = 1; settle <= 4; settle += 3)
        for (int from = -40; from <= 40; from += 20)
            for (int to = 90; to <= 270; to += 5)
                for (int rise = 10; rise <= 40; rise += 15) {
                    real_t r; real_init(&r, (uint32_t)(from + 100 + to)); r.settle = settle; real_arm(&r); r.base = 0.05;
                    real_push(&r, 8, from, 200); real_run(&r, 1000); CHECK(r.o.throttle > 0.1f);
                    real_push(&r, 8, to, rise); real_run(&r, rise + 70);
                    float t, st; joy_shape((float)r.tx, (float)r.ty, 0, &t, &st);
                    for (int k = 0; k < 20; k++) {
                        real_run(&r, 10);
                        CHECK(r.o.throttle <= t + 0.05f);
                        CHECK(r.o.steering * st >= 0 || fabsf(r.o.steering) < 0.05f || fabsf(st) < 0.1f);
                    }
                }
}

static void still_hand_or_rest_is_not_quiet(void)
{
    for (int k = 0; k < 40; k++) {
        real_t r; real_init(&r, (uint32_t)k + 1); real_arm(&r); r.base = k & 1 ? 0.02 : 0;
        r.hand = 0;                                           /* 0: a weight, both cells quiet; 1: a very steady hand */
        real_push(&r, 8, 9 * k, 300);
        int cut = 0;
        for (int t = 0; t < 10000; t += 10) { real_run(&r, 10); cut += t > 300 && r.max_out == 0 && !(k & 1 && fabs(cos(9 * k * M_PI / 180)) < 0.1); }
        float th, st; joy_shape((float)r.fx, (float)r.fy, 0, &th, &st);
        /* a weight exactly across cell A: A sees nothing at all while it comes on */
        if (fabsf(th) + fabsf(st) > 0.05f) CHECK(cut <= (k == 10 || k == 30 ? 40 : 0));
        CHECK(r.o.fault == JOY_FAULT_NONE);
    }
}

/* the dead input rests anywhere, reached slowly, or was dead before the zero */
static void quiet_cell_is_found_at_any_level(void)
{
    static const double lvl[] = { 0, 1200, 5000, 5e4, 2e5, -2e5 };
    for (int cell = 0; cell < 2; cell++)
        for (int l = 0; l < 6; l++)
            for (int deg = -30; deg <= 30; deg += 15) {
                real_t r; real_init(&r, (uint32_t)(deg + 100 + l));
                loss_t x = lose_cell(&r, 1 << cell, lvl[l], 200, 100, 8, deg);
                CHECK(x.zero_after_ms <= 1200);
                if (cell == 0 && deg == -30) continue;        /* the live cell sees nothing: output 0, but no force to fault on */
                CHECK(x.fault == JOY_FAULT_NOISE_A + cell);
                real_t q; real_init(&q, (uint32_t)(deg + 7)); q.lost = 1 << cell; q.lost_raw = lvl[l];
                if (fabs(q.s.c.cal.zero0[cell] - lvl[l]) > 1.5e5) continue;    /* ZERO_RANGE */
                real_arm(&q); q.base = 0.05;
                real_push(&q, 8, deg, 200);
                int out = 0; for (int t = 0; t < 1500; t += 10) { real_run(&q, 10); out += q.max_out > 0; }
                CHECK(out <= 3);
                CHECK(q.o.fault == JOY_FAULT_NOISE_A + cell);
            }
}

static void outputs_fit_the_frame(void)
{
    sim_t s; sim_init(&s, true); arm(&s);
    take(&s); s.fx = 30; s.fy = 0;                       /* overload */
    joy_out_t o = sim_run(&s, 100);
    CHECK(o.flags & JOY_F_OVERLOAD);
    CHECK(o.throttle <= 1.0f);
    CHECK(o.age_ms <= 13);
}

int main(void)
{
    RUN(no_calibration_never_drives);
    RUN(boot_arms_after_stable_zero);
    RUN(force_through_the_matrix_at_any_angle);
    RUN(grip_released_means_zero_output);
    RUN(deadband_and_shaping);
    RUN(saturation_faults_and_latches);
    RUN(stale_channel_faults);
    RUN(noise_jumps_fault);
    RUN(frozen_value_faults);
    RUN(zero_out_of_range_refuses_to_arm);
    RUN(slow_drift_is_tracked_while_released);
    RUN(mode_needs_neutral);
    RUN(mode_returns_to_forward);
    RUN(button_bounce_is_one_press);
    RUN(calibration_fit_recovers_matrix);
    RUN(calibration_needs_four_directions);
    RUN(non_finite_calibration_never_arms);
    RUN(non_finite_calibration_disarms_and_a_good_one_recovers);
    RUN(non_finite_force_faults);
    RUN(calibration_refuses_non_finite_points);
    RUN(calibration_fit_refuses_a_non_finite_matrix);
    RUN(sample_just_ahead_of_the_step_is_fresh);
    RUN(sample_far_ahead_of_the_step_faults);
    RUN(old_sample_faults_after_30_ms_across_the_wrap);
    RUN(mode_rejected_ends_after_a_second_at_any_uptime);
    RUN(frozen_cell_does_not_arm_while_released);
    RUN(rearming_after_a_fault_needs_a_new_second_of_data);
    RUN(zero_tracking_has_a_total_bound);
    RUN(calibration_refuses_useless_weights);
    RUN(calibration_directions_must_surround_the_stick);
    RUN(calibration_points_must_agree);
    RUN(useless_stored_calibration_never_arms);
    RUN(failed_fit_leaves_nothing_to_save);
    RUN(calibration_window_must_be_full_and_steady);
    RUN(numbers_are_parsed_strictly);
    RUN(normal_use_does_not_fault);
    RUN(isolated_corrupt_samples_never_drive);
    RUN(lost_cell_never_steers);
    RUN(lost_cell_while_idle_never_drives);
    RUN(fading_cell_is_stopped_when_it_reaches_zero);
    RUN(stuck_low_under_load_stops);
    RUN(ordinary_rides_are_not_cut);
    RUN(isolated_corrupt_samples_do_not_disturb_a_push);
    RUN(easing_off_quickly_does_not_fault);
    RUN(calibration_of_the_old_layout_is_refused);
    RUN(noise_does_not_revive_a_dead_cell);
    RUN(both_cells_lost_faults);
    RUN(supply_dropout_needs_a_new_grip);
    RUN(dead_inputs_do_not_arm);
    RUN(returning_contact_does_not_hold_the_dead_level);
    RUN(calibration_scale_must_fit_the_cells);
    RUN(bad_calibration_point_is_named);
    RUN(gripping_while_pushing_is_not_neutral);
    RUN(letting_go_is_never_held);
    RUN(a_pull_back_is_not_held_up);
    RUN(still_hand_or_rest_is_not_quiet);
    RUN(quiet_cell_is_found_at_any_level);
    RUN(outputs_fit_the_frame);
    return TT_DONE();
}
