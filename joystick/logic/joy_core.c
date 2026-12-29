#include "joy_core.h"
#include "joy_frame.h"
#include <float.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <stdlib.h>
#include <string.h>

static float cell_scale(const joy_cal_t *cal, int ch) /* N per count of one cell */
{
    float a = cal->m[0][ch], b = cal->m[1][ch];
    return sqrtf(a * a + b * b);
}

float joy_cal_angle(const joy_cal_t *cal)
{
    float a = cell_scale(cal, 0), b = cell_scale(cal, 1);
    /* the angle between the columns is also the one between the cells */
    float s = fabsf(cal->m[0][0] / a * (cal->m[1][1] / b) - cal->m[0][1] / b * (cal->m[1][0] / a));
    return (float)(asin(fmin(s, 1)) * 180.0 / M_PI);
}

float joy_cal_mvv(const joy_cal_t *cal, int ch)
{
    /* the matrix gives N of force per count; the cell itself sees sin(angle) of that */
    float n_per_count = cell_scale(cal, ch) * sinf(joy_cal_angle(cal) * (float)(M_PI / 180.0));
    return JOY_CELL_FS_N / n_per_count / JOY_COUNTS_PER_MVV;
}

static bool mvv_ok(const joy_cal_t *cal)
{
    for (int ch = 0; ch < JOY_NCH; ch++)
        if (!(fabsf(joy_cal_mvv(cal, ch) / JOY_CELL_MVV - 1) <= JOY_CELL_MVV_TOL)) return false;
    return true;
}

bool joy_cal_usable(const joy_cal_t *cal)
{
    float a = cell_scale(cal, 0), b = cell_scale(cal, 1);     /* a finite scale implies a finite matrix column */
    if (!isfinite(a) || !isfinite(b) || !isfinite(cal->zero0[0]) || !isfinite(cal->zero0[1])) return false;
    return joy_cal_angle(cal) >= JOY_CAL_MIN_ANGLE && mvv_ok(cal);   /* NaN (a column of zeros) is not >= */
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
    if (!joy_cal_usable(cal)) c->cal.valid = false;   /* NaN passes every plausibility check, 0 never drives */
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

static int32_t median3(int32_t a, int32_t b, int32_t c)
{
    int32_t lo = a < b ? a : b, hi = a < b ? b : a;
    return c < lo ? lo : c > hi ? hi : c;
}

/* mean (counts) and range (N) of n values of a channel, from the i-th newest on */
static float hist_mean(const joy_core_t *c, int ch, int i, int n, float *range)
{
    int32_t lo = c->hist[i][ch], hi = lo;
    float sum = 0;
    for (int k = i; k < i + n; k++) {
        int32_t v = c->hist[k][ch]; sum += (float)v;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    if (range) *range = (float)(hi - lo) * cell_scale(&c->cal, ch);
    return sum / (float)n;
}

/* one cell alone went from level `from` to `to` (counts, both cells) */
static bool alone(const joy_core_t *c, int ch, const float from[JOY_NCH], const float to[JOY_NCH], float *step)
{
    *step = fabsf(to[ch] - from[ch]) * cell_scale(&c->cal, ch);
    return *step >= JOY_LOSS_STEP_N &&
           fabsf(to[1 - ch] - from[1 - ch]) * cell_scale(&c->cal, 1 - ch) < JOY_LOSS_OTHER * *step;
}

/* range (N) of one cell over the current and the previous block of samples */
static float recent_range(const joy_core_t *c, int ch)
{
    int32_t lo = c->lo[0][ch] < c->lo[1][ch] ? c->lo[0][ch] : c->lo[1][ch];
    int32_t hi = c->hi[0][ch] > c->hi[1][ch] ? c->hi[0][ch] : c->hi[1][ch];
    return (float)(hi - lo) * cell_scale(&c->cal, ch);
}

static bool quiet(const joy_core_t *c, int ch)
{
    return recent_range(c, ch) <= JOY_QUIET_N && recent_range(c, 1 - ch) >= JOY_QUIET_OTHER_N;
}

static void track_range(joy_core_t *c)
{
    bool next = c->blk_n >= JOY_QUIET_BLOCK;
    for (int ch = 0; ch < JOY_NCH; ch++) {
        int32_t v = c->val[ch];
        if (next) { c->lo[1][ch] = c->lo[0][ch]; c->hi[1][ch] = c->hi[0][ch]; }
        if (next || v < c->lo[0][ch]) c->lo[0][ch] = v;
        if (next || v > c->hi[0][ch]) c->hi[0][ch] = v;
    }
    c->blk_n = next ? 1 : c->blk_n + 1;
}

/* after every pair of samples */
static void track_cells(joy_core_t *c)
{
    track_range(c);
    memmove(c->hist[1], c->hist[0], sizeof c->hist[0] * (JOY_HIST - 1));
    for (int ch = 0; ch < JOY_NCH; ch++) c->hist[0][ch] = c->val[ch];
    if (c->hold) c->hold--;
    if (c->hist_n < JOY_HIST && ++c->hist_n < JOY_HIST) return;
    const int S = JOY_LOSS_SPAN, Q = JOY_LOSS_QUIET;
    float now[JOY_NCH], old[JOY_NCH], after[JOY_NCH], before[JOY_NCH], step, r0, r1;
    for (int ch = 0; ch < JOY_NCH; ch++) {
        now[ch] = (float)c->hist[0][ch]; old[ch] = (float)c->hist[S][ch];
        after[ch] = hist_mean(c, ch, 0, Q, NULL); before[ch] = hist_mean(c, ch, Q + S, Q, NULL);
    }
    for (int ch = 0; ch < JOY_NCH; ch++) {
        bool dead = fabsf(hist_mean(c, ch, 0, JOY_DEAD_MEAN, NULL)) <= JOY_DEAD_COUNTS;
        c->dead_run[ch] = dead ? c->dead_run[ch] + 1 : 0;
        bool away = fabsf(hist_mean(c, ch, 0, 4, NULL) - c->stop_level[ch]) * cell_scale(&c->cal, ch) > JOY_STILL_N;
        c->away_run[ch] = away ? c->away_run[ch] + 1 : 0;
        if (c->away_run[ch] >= JOY_ALIVE_RUN) c->stopped[ch] = false;
        hist_mean(c, ch, S, Q, &r0);
        bool stepping = alone(c, ch, old, now, &step) && r0 < JOY_LOSS_BEFORE * step;
        if (stepping && !c->stepping[ch] && !c->hold && !c->stopped[ch] && !dead) {
            c->hold = JOY_LOSS_HOLD;
            memcpy(c->held, c->hist[S], sizeof c->held);
        }
        c->stepping[ch] = stepping;
        hist_mean(c, ch, Q + S, Q, &r0); hist_mean(c, ch, 0, Q, &r1);
        if (alone(c, ch, before, after, &step) && r0 < JOY_LOSS_BEFORE * step && r1 <= JOY_STILL_N && !c->stopped[ch]) {
            c->stopped[ch] = true;
            c->stop_level[ch] = after[ch];
            c->away_run[ch] = 0;
        }
    }
}

/* both inputs dead, and not simply a stick at rest with its zeros near raw 0 */
static bool both_dead(const joy_core_t *c)
{
    float fx, fy;
    if (!c->zero_valid || c->dead_run[0] < JOY_DEAD_RUN || c->dead_run[1] < JOY_DEAD_RUN) return false;
    force(&c->cal, -c->zero[0], -c->zero[1], &fx, &fy);
    return sqrtf(fx * fx + fy * fy) >= JOY_DEAD_FORCE_N;
}

/* does the force rest on a cell that looks dead? latches the fault when it has looked so for JOY_LOSS_MS */
static bool lost_cell(joy_core_t *c, uint32_t now_ms)
{
    bool any = false;
    for (int ch = 0; ch < JOY_NCH; ch++) {
        bool dead = c->dead_run[ch] >= JOY_DEAD_RUN || quiet(c, ch);
        if (!c->stopped[ch] && !dead) { c->suspect[ch] = false; continue; }
        if (!c->suspect[ch]) { c->suspect[ch] = true; c->suspect_since[ch] = now_ms; }
        if (!dead && c->away_run[ch]) continue;               /* moves: usable, but still watched */
        any = true;
        if (now_ms - c->suspect_since[ch] < JOY_LOSS_MS) continue;
        set_fault(c, (uint8_t)(JOY_FAULT_NOISE_A + ch));
    }
    return any;
}

void joy_core_sample(joy_core_t *c, int ch, int32_t raw, uint32_t t_ms)
{
    if (ch < 0 || ch >= JOY_NCH) return;
    if (raw >= JOY_SAT_LIMIT || raw <= -JOY_SAT_LIMIT) {
        if (!c->pending_fault) c->pending_fault = (uint8_t)(JOY_FAULT_SAT_A + ch);
    } else if (c->have[ch] && c->cal.valid) {
        float jump = (float)(raw - c->last_raw[ch]) * cell_scale(&c->cal, ch);
        int dir = jump > JOY_NOISE_JUMP_N ? 1 : jump < -JOY_NOISE_JUMP_N ? -1 : 0;
        c->jump_age[ch]++;
        if (c->spikes[ch]) c->spikes[ch]--;
        if (dir) {
            if (dir == -c->jump_dir[ch] && c->jump_age[ch] <= 2) c->spikes[ch] += JOY_NOISE_SPIKE;
            c->jump_dir[ch] = dir; c->jump_age[ch] = 0;
        }
        if (c->spikes[ch] >= JOY_NOISE_LIMIT && !c->pending_fault)
            c->pending_fault = (uint8_t)(JOY_FAULT_NOISE_A + ch);
    }
    c->same[ch] = (c->have[ch] && raw == c->last_raw[ch]) ? c->same[ch] + 1 : 0;
    if (c->same[ch] >= JOY_FROZEN_COUNT && !c->pending_fault)
        c->pending_fault = (uint8_t)(JOY_FAULT_NOISE_A + ch);   /* frozen value: DOUT stuck low */
    c->val[ch] = c->win_n[ch] >= 2 ? median3(raw, c->last_raw[ch], c->prev_raw[ch]) : raw;
    c->prev_raw[ch] = c->last_raw[ch];
    c->last_raw[ch] = raw;
    c->last_t[ch] = t_ms;
    c->have[ch] = true;
    if (ch == JOY_NCH - 1) track_cells(c);
    c->win[ch][c->win_i[ch]] = raw;
    c->win_i[ch] = (c->win_i[ch] + 1) % JOY_ZERO_WINDOW;
    if (c->win_n[ch] < JOY_ZERO_WINDOW) c->win_n[ch]++;
}

bool joy_core_window(const joy_core_t *c, float mean[JOY_NCH], float *pp)
{
    bool full = true;
    *pp = 0;
    for (int ch = 0; ch < JOY_NCH; ch++) {
        double s = 0; int32_t lo = c->win[ch][0], hi = lo;
        int n = c->win_n[ch];
        for (int i = 0; i < n; i++) {
            int32_t v = c->win[ch][i]; s += v;
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
        mean[ch] = n ? (float)(s / n) : 0;
        if (n && (float)(hi - lo) > *pp) *pp = (float)(hi - lo);
        if (n < JOY_ZERO_WINDOW) full = false;
    }
    return full;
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
        /* raw 0, but the calibrated zero is elsewhere: a dead input, not a stick at rest */
        if (fabsf(z[ch]) <= JOY_DEAD_COUNTS && fabsf(c->cal.zero0[ch]) * cell_scale(&c->cal, ch) >= JOY_DEAD_ZERO_N)
            return -1;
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

/* the smaller of two commands, 0 if they point opposite ways */
static float lesser(float a, float b)
{
    if (a * b <= 0) return 0;
    return fabsf(a) < fabsf(b) ? a : b;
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
    if (both_dead(c)) set_fault(c, JOY_FAULT_NOISE_A);        /* also at rest: contact that comes back needs a new grip */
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
        float d0 = (float)c->val[0] - c->zero[0], d1 = (float)c->val[1] - c->zero[1];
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

    bool lost = false;
    if (grip && c->armed && mag >= JOY_DEADBAND_N) lost = lost_cell(c, now_ms);
    else for (int ch = 0; ch < JOY_NCH; ch++) c->suspect[ch] = false;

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

    /* Zero output is no proof of a neutral stick (pulling back in FORWARD), so the stick says itself when the
     * force has been neutral after the grip closed. GRIP is the contact alone: it must stop self-driving at once. */
    if (!grip || !c->armed) c->hand = JOY_OPEN;
    else if (c->hand == JOY_OPEN && neutral) { c->hand = JOY_SETTLING; c->hand_since = now_ms; }
    else if (c->hand == JOY_SETTLING && !neutral) c->hand = JOY_OPEN;
    else if (c->hand == JOY_SETTLING && now_ms - c->hand_since >= JOY_GRIP_NEUTRAL_MS) c->hand = JOY_READY;
    bool not_neutral = grip && c->hand != JOY_READY;

    /* outputs */
    if (!not_neutral) { o->fx = fx; o->fy = fy; }
    o->mag = mag; o->mode = c->mode; o->fault = c->fault;
    o->flags = (uint8_t)((grip ? JOY_F_GRIP : 0) | (not_neutral ? JOY_F_NOT_NEUTRAL : 0) | (c->armed ? JOY_F_ARMED : 0) |
                         (c->fault != JOY_FAULT_NONE ? JOY_F_FAULT : 0) |
                         (c->cal.valid ? JOY_F_CALIBRATED : 0) | (zeroing ? JOY_F_ZEROING : 0) |
                         (c->rejected ? JOY_F_MODE_REJECTED : 0) |
                         (mag > JOY_OVERLOAD_N ? JOY_F_OVERLOAD : 0));
    o->age_ms = newest_age > 255 ? 255 : (uint8_t)newest_age;
    if (c->hand == JOY_READY && c->fault == JOY_FAULT_NONE && !stale && (!lost || c->hold)) {
        joy_shape(fx, fy, c->mode, &o->throttle, &o->steering);
        if (c->hold) {                                        /* is the new force real? less of both, so stopping never waits */
            float ox, oy, t, s;
            force(&c->cal, (float)c->held[0] - c->zero[0], (float)c->held[1] - c->zero[1], &ox, &oy);
            joy_shape(ox, oy, c->mode, &t, &s);
            o->throttle = lesser(o->throttle, t);
            o->steering = lesser(o->steering, s);
        }
    }
    c->last_step = now_ms;
}

/* ---- calibration: least squares F = M r ---- */
void joy_calfit_init(joy_calfit_t *f) { memset(f, 0, sizeof *f); }

int joy_calfit_add(joy_calfit_t *f, float ra, float rb, float force_n, float dir_deg)
{
    if (!isfinite(ra) || !isfinite(rb) || !isfinite(force_n) || !isfinite(dir_deg)) return -1;
    if (force_n < JOY_CAL_MIN_N || force_n > JOY_CAL_MAX_N) return -2;
    if (f->n >= JOY_CAL_MAX_POINTS) return -3;
    dir_deg = fmodf(dir_deg, 360.0f);
    if (dir_deg < 0) dir_deg += 360.0f;
    double th = dir_deg * M_PI / 180.0;
    double F[2] = { force_n * cos(th), force_n * sin(th) }, r[2] = { ra, rb };
    memcpy(f->r[f->n], r, sizeof r);
    memcpy(f->F[f->n], F, sizeof F);
    f->n++;
    int seen = 0;
    for (int k = 0; k < f->ndirs; k++) {
        float d = fabsf(f->dirs_deg[k] - dir_deg);
        if (d < 1.0f || d > 359.0f) seen = 1;
    }
    if (!seen) f->dirs_deg[f->ndirs++] = dir_deg;
    return 0;
}

static bool dirs_surround(const joy_calfit_t *f)   /* no gap between neighbours above JOY_CAL_MAX_GAP_DEG */
{
    for (int i = 0; i < f->ndirs; i++) {
        float gap = 360.0f;
        for (int k = 0; k < f->ndirs; k++) {
            float d = f->dirs_deg[k] - f->dirs_deg[i];
            if (d < 0) d += 360.0f;
            if (k != i && d < gap) gap = d;
        }
        if (gap > JOY_CAL_MAX_GAP_DEG) return false;
    }
    return true;
}

/* fit through all points except `skip` (-1 = through all). False: no plane through them */
static bool fit(const joy_calfit_t *f, int skip, float m[2][2])
{
    double srr[2][2] = { 0 }, sfr[2][2] = { 0 };
    for (int k = 0; k < f->n; k++)
        for (int i = 0; i < 2 && k != skip; i++)
            for (int j = 0; j < 2; j++) {
                srr[i][j] += f->r[k][i] * f->r[k][j];
                sfr[i][j] += f->F[k][i] * f->r[k][j];
            }
    double a = srr[0][0], b = srr[0][1], c = srr[1][0], d = srr[1][1];
    double det = a * d - b * c, tr = a + d;
    if (tr <= 0 || det / (tr * tr) < 1e-4) return false;      /* directions too similar */
    double inv[2][2] = { { d / det, -b / det }, { -c / det, a / det } };
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) {
            double v = sfr[i][0] * inv[0][j] + sfr[i][1] * inv[1][j];
            m[i][j] = fabs(v) <= FLT_MAX ? (float)v : NAN;    /* NaN, or not a float */
        }
    return true;
}

static double miss(const joy_calfit_t *f, int k, float m[2][2])
{
    const double *r = f->r[k], *F = f->F[k];
    return hypot(m[0][0] * r[0] + m[0][1] * r[1] - F[0], m[1][0] * r[0] + m[1][1] * r[1] - F[1]);
}

static bool points_agree(const joy_calfit_t *f, int skip, float m[2][2])
{
    double worst = 0, largest = 0;
    for (int k = 0; k < f->n; k++) {
        if (k == skip) continue;
        double e = miss(f, k, m);
        if (!isfinite(e)) return false;
        worst = fmax(worst, e);
        largest = fmax(largest, hypot(f->F[k][0], f->F[k][1]));
    }
    return worst <= JOY_CAL_RESIDUAL * largest;
}

float joy_calfit_miss(const joy_calfit_t *f, int i)
{
    float m[2][2];
    return i >= 0 && i < f->n && fit(f, -1, m) ? (float)miss(f, i, m) : NAN;
}

bool joy_calfit_agrees_without(const joy_calfit_t *f, int i)
{
    float m[2][2];
    return fit(f, i, m) && points_agree(f, i, m);
}

int joy_calfit_solve(const joy_calfit_t *f, float m[2][2])
{
    joy_cal_t cal = { .valid = true };
    if (f->ndirs < JOY_CAL_MIN_POINTS) return -1;
    if (!dirs_surround(f) || !fit(f, -1, cal.m)) return -2;
    for (int i = 0; i < 4; i++) if (!isfinite(cal.m[i / 2][i % 2])) return -3;
    if (!points_agree(f, -1, cal.m)) return -4;
    if (!joy_cal_usable(&cal)) return joy_cal_angle(&cal) >= JOY_CAL_MIN_ANGLE && !mvv_ok(&cal) ? -5 : -3;
    memcpy(m, cal.m, sizeof cal.m);                           /* m is written only on success */
    return 0;
}

int joy_calfit_finish(const joy_calfit_t *f, const float zero0[2], joy_cal_t *cal)
{
    cal->valid = false;                      /* a failed fit must not leave an older one to be saved */
    int r = joy_calfit_solve(f, cal->m);
    if (r) return r;
    cal->zero0[0] = zero0[0]; cal->zero0[1] = zero0[1];
    cal->valid = true;
    return 0;
}

bool joy_calfit_steady(float ra, float rb, float pp)
{
    return pp < JOY_CAL_STEADY_FRAC * sqrtf(ra * ra + rb * rb);
}

bool joy_parse_num(const char *s, float *v)
{
    char *end;
    float x = strtof(s, &end);
    if (end == s || *end || !isfinite(x)) return false;
    *v = x;
    return true;
}
