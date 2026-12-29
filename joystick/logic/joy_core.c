#include "joy_core.h"
#include "joy_frame.h"
#include <float.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <string.h>

static float cell_scale(const joy_cal_t *cal, int ch) /* N per count of one cell */
{
    float a = cal->m[0][ch], b = cal->m[1][ch];
    return sqrtf(a * a + b * b);
}

bool joy_cal_finite(const joy_cal_t *cal)
{
    for (int ch = 0; ch < JOY_NCH; ch++)     /* a finite scale implies a finite matrix column */
        if (!isfinite(cell_scale(cal, ch)) || !isfinite(cal->zero0[ch])) return false;
    return true;
}

static void force(const joy_cal_t *cal, float d0, float d1, float *fx, float *fy)   /* counts -> N */
{
    *fx = cal->m[0][0] * d0 + cal->m[0][1] * d1;
    *fy = cal->m[1][0] * d0 + cal->m[1][1] * d1;
}

void joy_core_init(joy_core_t *c)
{
    memset(c, 0, sizeof *c);
    c->fault = JOY_FAULT_BOOT;
    c->mode = JOY_MODE_FORWARD;
}

void joy_core_set_cal(joy_core_t *c, const joy_cal_t *cal)
{
    c->cal = *cal;
    if (!joy_cal_finite(cal)) c->cal.valid = false;   /* NaN passes every plausibility check: treat as absent */
    c->armed = false;
    c->zero_valid = false;
}

static void set_fault(joy_core_t *c, uint8_t f)
{
    if (c->armed || c->fault == JOY_FAULT_NONE) c->fault = f;  /* keep the first one */
    c->armed = false;
    c->zero_valid = false;
    for (int ch = 0; ch < JOY_NCH; ch++) c->win_n[ch] = c->win_i[ch] = 0;   /* the next zero needs 1 s of new data */
}

void joy_core_sample(joy_core_t *c, int ch, int32_t raw, uint32_t t_ms)
{
    if (ch < 0 || ch >= JOY_NCH) return;
    if (raw >= JOY_SAT_LIMIT || raw <= -JOY_SAT_LIMIT) {
        if (!c->pending_fault) c->pending_fault = (uint8_t)(JOY_FAULT_SAT_A + ch);
    } else if (c->have[ch] && c->cal.valid) {
        float jump = fabsf((float)(raw - c->last_raw[ch])) * cell_scale(&c->cal, ch);
        c->jumps[ch] = jump > JOY_NOISE_JUMP_N ? c->jumps[ch] + 1 : 0;
        if (c->jumps[ch] >= JOY_NOISE_COUNT && !c->pending_fault)
            c->pending_fault = (uint8_t)(JOY_FAULT_NOISE_A + ch);
    }
    c->same[ch] = (c->have[ch] && raw == c->last_raw[ch]) ? c->same[ch] + 1 : 0;
    if (c->same[ch] >= JOY_FROZEN_COUNT && !c->pending_fault)
        c->pending_fault = (uint8_t)(JOY_FAULT_NOISE_A + ch);   /* frozen value: DOUT stuck low */
    c->last_raw[ch] = raw;
    c->last_t[ch] = t_ms;
    c->have[ch] = true;
    c->win[ch][c->win_i[ch]] = raw;
    c->win_i[ch] = (c->win_i[ch] + 1) % JOY_ZERO_WINDOW;
    if (c->win_n[ch] < JOY_ZERO_WINDOW) c->win_n[ch]++;
}

/* zero capture: both windows full, stable, within range of the factory zero */
static int try_zero(joy_core_t *c)
{
    float z[JOY_NCH];
    for (int ch = 0; ch < JOY_NCH; ch++) {
        if (c->win_n[ch] < JOY_ZERO_WINDOW) return 1;
        int32_t lo = c->win[ch][0], hi = lo; double sum = 0;
        for (int i = 0; i < JOY_ZERO_WINDOW; i++) {
            int32_t v = c->win[ch][i];
            if (v < lo) lo = v;
            if (v > hi) hi = v;
            sum += v;
        }
        if ((float)(hi - lo) * cell_scale(&c->cal, ch) > JOY_ZERO_STABLE_N) return 1;  /* not still */
        z[ch] = (float)(sum / JOY_ZERO_WINDOW);
        if (fabsf(z[ch] - c->cal.zero0[ch]) * cell_scale(&c->cal, ch) > JOY_ZERO_RANGE_FRAC * JOY_CELL_FS_N)
            return -1;
    }
    for (int ch = 0; ch < JOY_NCH; ch++) c->zero[ch] = c->zero_cap[ch] = z[ch];
    return 0;
}

void joy_shape(float fx, float fy, uint8_t mode, float *throttle, float *steering)
{
    float mag = sqrtf(fx * fx + fy * fy);
    *throttle = 0; *steering = 0;
    if (mag < JOY_DEADBAND_N) return;
    float u = (mag - JOY_DEADBAND_N) / (JOY_FULL_N - JOY_DEADBAND_N);
    if (u > 1) u = 1;
    u = (1 - JOY_EXPO) * u + JOY_EXPO * u * u * u;
    float x = fx / mag * u, y = fy / mag * u;
    switch (mode) {
    case JOY_MODE_FORWARD: *throttle = x > 0 ? x : 0; *steering = y; break;
    case JOY_MODE_BACK:    *throttle = x < 0 ? JOY_BACK_MAX * x : 0; *steering = y; break;
    default:               *throttle = 0; *steering = y; break;  /* PIVOT */
    }
}

static bool button_edge(joy_core_t *c, bool level)
{
    if (level == c->btn_stable) { c->btn_count = 0; return false; }
    if (++c->btn_count < JOY_BUTTON_DEBOUNCE) return false;
    c->btn_count = 0;
    c->btn_stable = level;
    return level;            /* press = rising edge of the debounced level */
}

/* ms since the last sample of a channel, right across the 32-bit wrap; UINT32_MAX = never. A sample
 * stamped a little after now_ms has age 0; further ahead the difference stays huge, so it is stale. */
static uint32_t sample_age(const joy_core_t *c, int ch, uint32_t now_ms)
{
    if (!c->have[ch]) return UINT32_MAX;
    if (c->last_t[ch] - now_ms <= JOY_AHEAD_MS) return 0;
    return now_ms - c->last_t[ch];
}

void joy_core_step(joy_core_t *c, uint32_t now_ms, bool grip, bool button, joy_out_t *o)
{
    memset(o, 0, sizeof *o);
    bool zeroing = false;
    /* faults found by the sampler */
    if (c->pending_fault) { set_fault(c, c->pending_fault); c->pending_fault = 0; }
    /* staleness */
    uint32_t newest_age = UINT32_MAX;
    bool stale = false;
    for (int ch = 0; ch < JOY_NCH; ch++) {
        uint32_t age = sample_age(c, ch, now_ms);
        if (age > JOY_STALE_MS) {
            stale = true;
            if (c->armed || c->fault != JOY_FAULT_BOOT || c->have[ch])
                set_fault(c, (uint8_t)(JOY_FAULT_STALE_A + ch));
        }
        if (age < newest_age) newest_age = age;
    }
    if (!c->cal.valid) { c->armed = false; c->fault = JOY_FAULT_NO_CAL; }

    /* (re-)arm: only with the grip released, data fresh, calibration present */
    if (!c->armed && !grip && !stale && c->cal.valid) {
        zeroing = true;
        int r = try_zero(c);
        if (r == 0) { c->armed = true; c->zero_valid = true; c->fault = JOY_FAULT_NONE; }
        else if (r < 0) c->fault = JOY_FAULT_ZERO_RANGE;
    }

    /* force */
    float fx = 0, fy = 0;
    if (c->zero_valid && !stale) {
        float d0 = (float)c->last_raw[0] - c->zero[0], d1 = (float)c->last_raw[1] - c->zero[1];
        force(&c->cal, d0, d1, &fx, &fy);
        /* slow re-zero while released and the residual force is small */
        if (!grip && c->armed && sqrtf(fx * fx + fy * fy) < JOY_TRACK_LIMIT_N) {
            float a = (JOY_STEP_MS / 1000.0f) / JOY_TRACK_TAU_S;
            float z0 = c->zero[0] + a * d0, z1 = c->zero[1] + a * d1, tx, ty;
            force(&c->cal, z0 - c->zero_cap[0], z1 - c->zero_cap[1], &tx, &ty);
            if (sqrtf(tx * tx + ty * ty) <= JOY_TRACK_TOTAL_N) { c->zero[0] = z0; c->zero[1] = z1; }
        }
    }
    float mag = sqrtf(fx * fx + fy * fy);
    if (!isfinite(mag)) { set_fault(c, JOY_FAULT_NO_CAL); fx = fy = mag = 0; }  /* also if fx or fy is not finite */

    /* mode state machine: needs neutral for a while; uses force even with the grip released */
    bool neutral = mag < JOY_DEADBAND_N;
    if (!c->neutral_known) { c->neutral_since = now_ms; c->neutral_known = true; }
    if (!neutral) c->neutral_since = now_ms;
    uint32_t neutral_ms = neutral ? now_ms - c->neutral_since : 0;
    if (button_edge(c, button)) {
        if (neutral && neutral_ms >= JOY_MODE_NEUTRAL_MS) {
            c->mode = (uint8_t)((c->mode + 1) % 3);
            c->neutral_since = now_ms;
        } else {
            c->rejected = true;
            c->rejected_at = now_ms;
        }
    }
    if (c->mode != JOY_MODE_FORWARD && neutral && neutral_ms >= JOY_MODE_RETURN_MS) {
        c->mode = JOY_MODE_FORWARD;
        c->neutral_since = now_ms;
    }

    if (now_ms - c->rejected_at >= JOY_MODE_REJECT_MS) c->rejected = false;

    /* outputs */
    o->fx = fx; o->fy = fy; o->mag = mag; o->mode = c->mode; o->fault = c->fault;
    o->flags = (uint8_t)((grip ? JOY_F_GRIP : 0) | (c->armed ? JOY_F_ARMED : 0) |
                         (c->fault != JOY_FAULT_NONE ? JOY_F_FAULT : 0) |
                         (c->cal.valid ? JOY_F_CALIBRATED : 0) | (zeroing ? JOY_F_ZEROING : 0) |
                         (c->rejected ? JOY_F_MODE_REJECTED : 0) |
                         (mag > JOY_OVERLOAD_N ? JOY_F_OVERLOAD : 0));
    o->age_ms = newest_age > 255 ? 255 : (uint8_t)newest_age;
    if (grip && c->armed && c->fault == JOY_FAULT_NONE && !stale)
        joy_shape(fx, fy, c->mode, &o->throttle, &o->steering);
    c->last_step = now_ms;
}

/* ---- calibration: least squares F = M r ---- */
void joy_calfit_init(joy_calfit_t *f) { memset(f, 0, sizeof *f); }

int joy_calfit_add(joy_calfit_t *f, float ra, float rb, float force_n, float dir_deg)
{
    if (!isfinite(ra) || !isfinite(rb) || !isfinite(force_n) || !isfinite(dir_deg)) return -1;
    double th = dir_deg * M_PI / 180.0;
    double F[2] = { force_n * cos(th), force_n * sin(th) }, r[2] = { ra, rb };
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) { f->srr[i][j] += r[i] * r[j]; f->sfr[i][j] += F[i] * r[j]; }
    f->n++;
    int seen = 0;
    for (int k = 0; k < f->ndirs; k++) if (fabsf(f->dirs_deg[k] - dir_deg) < 1.0f) seen = 1;
    if (!seen && f->ndirs < 16) f->dirs_deg[f->ndirs++] = dir_deg;
    return 0;
}

int joy_calfit_solve(const joy_calfit_t *f, float m[2][2])
{
    if (f->ndirs < JOY_CAL_MIN_POINTS) return -1;
    double a = f->srr[0][0], b = f->srr[0][1], c = f->srr[1][0], d = f->srr[1][1];
    double det = a * d - b * c, tr = a + d;
    if (tr <= 0 || det / (tr * tr) < 1e-4) return -2;         /* directions too similar */
    double inv[2][2] = { { d / det, -b / det }, { -c / det, a / det } };
    float r[2][2];
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) {
            double v = f->sfr[i][0] * inv[0][j] + f->sfr[i][1] * inv[1][j];
            if (!(fabs(v) <= FLT_MAX)) return -3;             /* NaN, or not a float */
            r[i][j] = (float)v;
        }
    memcpy(m, r, sizeof r);                                   /* m is written only on success */
    return 0;
}
