/* shared state between the tasks of the joystick firmware */
#ifndef APP_H
#define APP_H
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "joy_core.h"
#include "joy_frame.h"

extern joy_core_t g_core;            /* guarded by g_lock */
extern SemaphoreHandle_t g_lock;
extern volatile bool g_stream;       /* console: print every frame as text */
extern volatile int g_stream_div;
extern volatile bool g_log;          /* console: print every pair of raw samples */
extern bool g_cal_refused;          /* NVS holds a calibration that is not usable, e.g. of another cell layout */
extern joy_status_t g_r5f;           /* last R5F_STATUS */
extern volatile uint32_t g_r5f_ms;   /* when it arrived (0 = never) */
extern joy_state_t g_last;           /* last frame sent */

uint32_t app_ms(void);
uint32_t r5f_age_ms(void);           /* since the last R5F_STATUS, UINT32_MAX = never */
int cal_load(joy_cal_t *cal);
int cal_save(const joy_cal_t *cal);
int cal_erase(void);
void console_task(void *arg);
#endif
