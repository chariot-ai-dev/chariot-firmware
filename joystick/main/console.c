/* USB text console: status, streaming, raw counts, calibration (least squares, NVS). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "freertos/task.h"

static joy_calfit_t s_fit;
static joy_cal_t s_pending;
static float s_zero0[2];
static bool s_cal_open;

static void window_mean(float m[2], float *pp_counts)
{
    xSemaphoreTake(g_lock, portMAX_DELAY);
    float pp = 0;
    for (int ch = 0; ch < 2; ch++) {
        double s = 0; int32_t lo = g_core.win[ch][0], hi = lo;
        int n = g_core.win_n[ch];
        for (int i = 0; i < n; i++) {
            int32_t v = g_core.win[ch][i]; s += v;
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
        m[ch] = n ? (float)(s / n) : 0;
        if ((float)(hi - lo) > pp) pp = (float)(hi - lo);
    }
    xSemaphoreGive(g_lock);
    if (pp_counts) *pp_counts = pp;
}

static void help(void)
{
    printf("commands:\n"
           "  status                  frame fields, faults, R5F status\n"
           "  stream on [div] | off   print every div-th frame (default 10 = 10 Hz)\n"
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
    if (!strcmp(argv[0], "raw")) {
        float m[2], pp; window_mean(m, &pp);
        printf("raw A=%.0f B=%.0f (peak-peak %.0f counts)\n", m[0], m[1], pp);
        return;
    }
    if (!strcmp(argv[0], "cal") && argc > 1) {
        if (!strcmp(argv[1], "begin")) {
            float pp; window_mean(s_zero0, &pp);
            joy_calfit_init(&s_fit); s_cal_open = true;
            printf("zero recorded A=%.0f B=%.0f (peak-peak %.0f counts)\n", s_zero0[0], s_zero0[1], pp);
        } else if (!strcmp(argv[1], "add") && argc == 4 && s_cal_open) {
            float m[2], pp; window_mean(m, &pp);
            float deg = strtof(argv[2], NULL), grams = strtof(argv[3], NULL);
            float f = grams / 1000.0f * 9.80665f;
            if (joy_calfit_add(&s_fit, m[0] - s_zero0[0], m[1] - s_zero0[1], f, deg)) {
                printf("point refused (not a finite number)\n"); return;
            }
            printf("point %d: dir %.0f deg, %.2f N, dA=%.0f dB=%.0f, %d directions\n", s_fit.n, deg, f,
                   m[0] - s_zero0[0], m[1] - s_zero0[1], s_fit.ndirs);
        } else if (!strcmp(argv[1], "fit") && s_cal_open) {
            int r = joy_calfit_solve(&s_fit, s_pending.m);
            if (r) { printf("fit failed (%s)\n", r == -1 ? "need >= 4 directions" :
                                                 r == -2 ? "directions too similar" : "result not finite"); return; }
            s_pending.zero0[0] = s_zero0[0]; s_pending.zero0[1] = s_zero0[1]; s_pending.valid = true;
            printf("M = [%.4e %.4e; %.4e %.4e] N/count\n", s_pending.m[0][0], s_pending.m[0][1],
                   s_pending.m[1][0], s_pending.m[1][1]);
        } else if (!strcmp(argv[1], "save") && s_pending.valid) {
            if (cal_save(&s_pending) == 0) {
                xSemaphoreTake(g_lock, portMAX_DELAY); joy_core_set_cal(&g_core, &s_pending); xSemaphoreGive(g_lock);
                printf("saved; release the grip to re-arm\n");
            } else printf("not saved (NVS write failed or calibration not finite)\n");
        } else if (!strcmp(argv[1], "show")) {
            joy_cal_t c = g_core.cal;
            printf("valid=%d M=[%.4e %.4e; %.4e %.4e] zero0=[%.0f %.0f]\n", c.valid, c.m[0][0], c.m[0][1],
                   c.m[1][0], c.m[1][1], c.zero0[0], c.zero0[1]);
        } else if (!strcmp(argv[1], "clear")) {
            cal_erase();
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
    char line[96];
    for (;;) {
        if (fgets(line, sizeof line, stdin)) cmd(line);
        else vTaskDelay(pdMS_TO_TICKS(20));
    }
}
