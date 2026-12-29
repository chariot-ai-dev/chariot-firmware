/* USB text console: status, streaming, raw counts, calibration (least squares, NVS). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "freertos/task.h"

static joy_calfit_t s_fit;
static joy_cal_t s_pending;
static float s_zero0[2], s_zero_pp;
static bool s_cal_open;

static bool window_mean(float m[2], float *pp_counts)
{
    xSemaphoreTake(g_lock, portMAX_DELAY);
    bool full = joy_core_window(&g_core, m, pp_counts);
    xSemaphoreGive(g_lock);
    return full;
}

static const char *fit_error(int r)
{
    switch (r) {
    case -1: return "need >= 4 directions";
    case -2: return "directions too similar: they must surround the stick";
    case -3: return "result not usable";
    case -4: return "the points disagree: wrong direction, sign or weight";
    default: return "the cells are not as sensitive as rated";
    }
}

static void print_mvv(const joy_cal_t *c)
{
    printf("cells: A %.2f, B %.2f mV/V at %.1f N (rated %.2f, accepted +-%.0f %%), %.0f deg apart (built with %.0f)\n",
           joy_cal_mvv(c, 0), joy_cal_mvv(c, 1), JOY_CELL_FS_N, JOY_CELL_MVV, JOY_CELL_MVV_TOL * 100,
           joy_cal_angle(c), JOY_CELL_ANGLE_DEG);
}

/* which point is bad? */
static void explain_fit(int r)
{
    if (r == -5)
        printf("either every weight was typed wrong by the same factor, or JOY_CELL_MVV is not the value on the label\n");
    if (r != -4) return;
    int n = 0;
    for (int i = 0; i < s_fit.n; i++) {
        bool bad = joy_calfit_agrees_without(&s_fit, i);
        n += bad;
        printf("  point %d: dir %.0f deg, %.0f g, misses the fit by %.2f N%s\n", i + 1,
               atan2(s_fit.F[i][1], s_fit.F[i][0]) * 57.29578, hypot(s_fit.F[i][0], s_fit.F[i][1]) / 9.80665 * 1000,
               joy_calfit_miss(&s_fit, i), bad ? "  <- without it the others agree" : "");
    }
    printf(n == 1 ? "the marked point is wrong: cal begin, and take care with that one\n"
           : n ? "one of the marked points is wrong; more directions would tell which\n"
               : "more than one point is wrong (two exchanged?)\n");
}

static void refused_note(void)
{
    if (g_core.cal.valid || !g_cal_refused) return;
    printf("the stored calibration was refused, calibrate again. It says:\n");
    print_mvv(&g_core.cal);
}

static void help(void)
{
    printf("commands:\n"
           "  status                  frame fields, faults, R5F status\n"
           "  stream on [div] | off   print every div-th frame (default 10 = 10 Hz)\n"
           "  log on | off            every raw sample: R,ms,A,B,grip,fault,throttle,steering,lines dropped\n"
           "  raw                     mean raw counts of the last second (both cells)\n"
           "  cal begin               stick UNLOADED and grip released: record the zero\n"
           "  cal add <deg> <grams>   hang <grams> pulling towards <deg> (0 = forward, 90 = right)\n"
           "  cal fit                 least-squares 2x2 matrix (needs >= 4 directions)\n"
           "  cal save | show | clear store in NVS / print / erase\n");
}

static void cmd(char *line)
{
    char *argv[6]; int argc = 0;
    for (char *t = strtok(line, " \t\r\n"); t && argc < 6; t = strtok(NULL, " \t\r\n")) argv[argc++] = t;
    if (!argc) return;
    if (!strcmp(argv[0], "help")) { help(); return; }
    if (!strcmp(argv[0], "status")) {
        joy_state_t s = g_last;
        printf("seq=%u flags=0x%02x mode=%u fault=%u fx=%.2fN fy=%.2fN thr=%d str=%d age=%ums cal=%s\n",
               s.seq, s.flags, s.mode, s.fault, s.fx_cN / 100.0, s.fy_cN / 100.0, s.throttle, s.steering,
               s.age_ms, g_core.cal.valid ? "yes" : "NO");
        if (s.flags & JOY_F_NOT_NEUTRAL) printf("gripped, but not neutral yet: the force reads 0 until the stick was left alone for %u ms\n", JOY_GRIP_NEUTRAL_MS);
        refused_note();
        uint32_t age = r5f_age_ms();
        if (age != UINT32_MAX) printf("r5f: last_seq=%u state=0x%02x (%lu ms ago)\n", g_r5f.last_seq, g_r5f.state, (unsigned long)age);
        else printf("r5f: no status received\n");
        return;
    }
    if (!strcmp(argv[0], "stream")) {
        if (argc > 1 && !strcmp(argv[1], "on")) { g_stream_div = argc > 2 ? atoi(argv[2]) : 10; g_stream = true; }
        else g_stream = false;
        return;
    }
    if (!strcmp(argv[0], "log")) {
        g_log = argc > 1 && !strcmp(argv[1], "on");
        if (g_log) printf("R,ms,A,B,grip,fault,throttle,steering,dropped\n");
        return;
    }
    if (!strcmp(argv[0], "raw")) {
        float m[2], pp; window_mean(m, &pp);
        printf("raw A=%.0f B=%.0f (peak-peak %.0f counts)\n", m[0], m[1], pp);
        return;
    }
    if (!strcmp(argv[0], "cal") && argc > 1) {
        if (!strcmp(argv[1], "begin")) {
            s_cal_open = s_pending.valid = false;
            if (!window_mean(s_zero0, &s_zero_pp)) { printf("less than 1 s of data, try again\n"); return; }
            joy_calfit_init(&s_fit); s_cal_open = true;
            printf("zero recorded A=%.0f B=%.0f (peak-peak %.0f counts)\n", s_zero0[0], s_zero0[1], s_zero_pp);
        } else if (!strcmp(argv[1], "add") && argc == 4 && s_cal_open) {
            float m[2], pp, deg, grams;
            if (!joy_parse_num(argv[2], &deg) || !joy_parse_num(argv[3], &grams)) {
                printf("point refused (not a number)\n"); return;
            }
            if (!window_mean(m, &pp)) { printf("less than 1 s of data, try again\n"); return; }
            if (!joy_calfit_steady(m[0] - s_zero0[0], m[1] - s_zero0[1], pp > s_zero_pp ? pp : s_zero_pp)) {
                printf("point refused (not steady, or no weight: wait 1 s after hanging it, or repeat cal begin)\n"); return;
            }
            float f = grams / 1000.0f * 9.80665f;
            int r = joy_calfit_add(&s_fit, m[0] - s_zero0[0], m[1] - s_zero0[1], f, deg);
            if (r) {
                printf("point refused (%s)\n", r == -2 ? "weight out of range, it is in grams" :
                                               r == -3 ? "too many points" : "not a finite number"); return;
            }
            printf("point %d: dir %.0f deg, %.2f N, dA=%.0f dB=%.0f, %d directions\n", s_fit.n, deg, f,
                   m[0] - s_zero0[0], m[1] - s_zero0[1], s_fit.ndirs);
        } else if (!strcmp(argv[1], "fit") && s_cal_open) {
            int r = joy_calfit_finish(&s_fit, s_zero0, &s_pending);
            if (r) { printf("fit failed (%s)\n", fit_error(r)); explain_fit(r); return; }
            printf("M = [%.4e %.4e; %.4e %.4e] N/count\n", s_pending.m[0][0], s_pending.m[0][1],
                   s_pending.m[1][0], s_pending.m[1][1]);
            print_mvv(&s_pending);
        } else if (!strcmp(argv[1], "save") && s_pending.valid) {
            if (cal_save(&s_pending) == 0) {
                xSemaphoreTake(g_lock, portMAX_DELAY); joy_core_set_cal(&g_core, &s_pending); xSemaphoreGive(g_lock);
                printf("saved; release the grip to re-arm, then check: push forward -> fx > 0, push right -> fy > 0\n");
            } else printf("not saved (NVS write failed or calibration not usable)\n");
        } else if (!strcmp(argv[1], "show")) {
            joy_cal_t c = g_core.cal;
            printf("valid=%d M=[%.4e %.4e; %.4e %.4e] zero0=[%.0f %.0f]\n", c.valid, c.m[0][0], c.m[0][1],
                   c.m[1][0], c.m[1][1], c.zero0[0], c.zero0[1]);
            if (c.valid) print_mvv(&c);
        } else if (!strcmp(argv[1], "clear")) {
            cal_erase(); g_cal_refused = false;
            joy_cal_t none = { 0 };
            xSemaphoreTake(g_lock, portMAX_DELAY); joy_core_set_cal(&g_core, &none); xSemaphoreGive(g_lock);
            printf("calibration erased (joystick disarmed)\n");
        } else printf("usage: cal begin | add <deg> <grams> | fit | save | show | clear\n");
        return;
    }
    printf("unknown command (help)\n");
}

void console_task(void *arg)
{
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    usb_serial_jtag_driver_install(&cfg);
    usb_serial_jtag_vfs_use_driver();
    setvbuf(stdin, NULL, _IONBF, 0);
    printf("wc joystick ready (frame spec v1); type help\n");
    refused_note();
    char line[96];
    for (;;) {
        if (fgets(line, sizeof line, stdin)) cmd(line);
        else vTaskDelay(pdMS_TO_TICKS(20));
    }
}
