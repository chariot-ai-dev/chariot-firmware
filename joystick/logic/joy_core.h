/* Joystick core logic: zero capture, plausibility, calibration matrix, shaping, mode state
 * machine. Pure C (float), no platform code; the ESP32 app and the host tests drive it.
 *
 * Use: joy_core_init(); joy_core_set_cal() with stored calibration; then
 *   joy_core_sample(ch, raw, t_ms)   for every HX711 conversion (any thread, under a lock)
 *   joy_core_step(now_ms, grip, button, &out) every 10 ms -> fill a JOY_STATE frame from out.
 *     Read now_ms under the same lock: a time from before it can be older than the newest sample.
 */
#ifndef JOY_CORE_H
#define JOY_CORE_H
#include <stdbool.h>
#include <stdint.h>
#include "joy_config.h"

/* Bit 7 of the frame's flags: the grip is closed, but the force has not been neutral for JOY_GRIP_NEUTRAL_MS since.
 * All four force fields are 0 while it is set. Additive in frame v1; not in joy_frame.h, which receivers copy verbatim. */
#define JOY_F_NOT_NEUTRAL (1u << 7)

typedef struct {
    float m[2][2];          /* force (N) = m * (raw - zero), rows fx, fy; columns cell A, B */
    float zero0[JOY_NCH];   /* factory zero (counts) recorded at calibration */
    bool valid;
} joy_cal_t;
float joy_cal_angle(const joy_cal_t *cal);  /* deg between the cells according to the matrix, 0..90 (120 reads as 60) */
float joy_cal_mvv(const joy_cal_t *cal, int ch);  /* output of the cell at its full scale, mV/V, according to the matrix */
bool joy_cal_usable(const joy_cal_t *cal);  /* finite, cells far enough apart, each as sensitive as it is rated */

typedef struct {
    /* outputs, ready for the frame */
    uint8_t flags, mode, fault, age_ms;
    float fx, fy;           /* N */
    float throttle, steering; /* -1..1 */
    float mag;              /* |F| in N */
} joy_out_t;

typedef struct {
    joy_cal_t cal;
    /* per channel */
    int32_t last_raw[JOY_NCH], prev_raw[JOY_NCH];
    int32_t val[JOY_NCH];   /* median of the last 3 raw values: an isolated corrupt sample never gets through */
    uint32_t last_t[JOY_NCH];
    bool have[JOY_NCH];
    int32_t win[JOY_NCH][JOY_ZERO_WINDOW];
    int win_n[JOY_NCH], win_i[JOY_NCH];
    float zero[JOY_NCH], zero_cap[JOY_NCH];   /* tracked, and as captured */
    int jump_dir[JOY_NCH], jump_age[JOY_NCH];   /* last jump: sign, samples ago */
    int spikes[JOY_NCH];    /* leaky count */
    int same[JOY_NCH];
    /* loss of a cell */
    int32_t hist[JOY_HIST][JOY_NCH]; int hist_n;              /* val, newest first */
    int dead_run[JOY_NCH];                                    /* samples at the level of a dead input */
    bool stepping[JOY_NCH];                                   /* an abrupt step of this cell alone may be under way */
    bool stopped[JOY_NCH]; float stop_level[JOY_NCH];         /* it was one: watch the level it ended at */
    int away_run[JOY_NCH];                                    /* samples in a row away from that level; 0 = at it */
    int32_t lo[2][JOY_NCH], hi[2][JOY_NCH]; int blk_n;        /* range of val: this block of samples, the one before */
    int hold; int32_t held[JOY_NCH];                          /* samples left; the values from before the step */
    bool suspect[JOY_NCH]; uint32_t suspect_since[JOY_NCH];   /* step(): the force rests on a cell that looks dead */
    uint8_t pending_fault;  /* set by sample(), consumed by step() */
    /* state */
    bool armed, zero_valid;
    uint8_t fault;          /* latched first fault since the last re-arm */
    uint8_t mode;
    enum { JOY_OPEN, JOY_SETTLING, JOY_READY } hand;          /* grip open or force not neutral; neutral, not long enough; may drive */
    uint32_t neutral_since, hand_since, rejected_at, last_step;
    bool neutral_known, rejected;
    int btn_count; bool btn_stable, btn_prev;
} joy_core_t;

void joy_core_init(joy_core_t *c);
void joy_core_set_cal(joy_core_t *c, const joy_cal_t *cal);   /* an unusable cal counts as none: NO_CAL */
void joy_core_sample(joy_core_t *c, int ch, int32_t raw, uint32_t t_ms);
/* mean and largest peak-to-peak (counts) of the last JOY_ZERO_WINDOW samples; false = not that many yet */
bool joy_core_window(const joy_core_t *c, float mean[JOY_NCH], float *pp);
void joy_core_step(joy_core_t *c, uint32_t now_ms, bool grip, bool button_pressed, joy_out_t *out);

/* shaping + mode mapping (exposed for tests): force vector -> throttle/steering */
void joy_shape(float fx, float fy, uint8_t mode, float *throttle, float *steering);

/* calibration fit: n samples of (raw - zero) per cell and the known force vector (N) */
typedef struct {
    int n;
    float dirs_deg[JOY_CAL_MAX_POINTS]; int ndirs;  /* 0..360 */
    double r[JOY_CAL_MAX_POINTS][2], F[JOY_CAL_MAX_POINTS][2];  /* the points: counts, N */
} joy_calfit_t;
void joy_calfit_init(joy_calfit_t *f);
int  joy_calfit_add(joy_calfit_t *f, float r_a, float r_b, float force_n, float dir_deg); /* 0 ok, <0 point refused:
                          * -1 not finite, -2 force outside JOY_CAL_MIN_N..MAX_N, -3 too many points */
int  joy_calfit_solve(const joy_calfit_t *f, float m[2][2]); /* 0 ok; m is written only then
                          * -1 not enough directions, -2 too similar, -3 matrix not usable, -4 the points disagree,
                          * -5 a cell is not as sensitive as rated (JOY_CELL_MVV) */
float joy_calfit_miss(const joy_calfit_t *f, int i);  /* N between point i and the fit through all points */
bool joy_calfit_agrees_without(const joy_calfit_t *f, int i);  /* the other points agree: i is a suspect */
int  joy_calfit_finish(const joy_calfit_t *f, const float zero0[2], joy_cal_t *cal); /* solve; cal->valid only on success */
bool joy_calfit_steady(float r_a, float r_b, float pp); /* pp is small against the response r to the weight */
bool joy_parse_num(const char *s, float *v);  /* the whole string is a finite number; v is written only then */

#endif
