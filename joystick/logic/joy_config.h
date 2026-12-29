/* Joystick firmware constants. Units: N, ms, HX711 counts. */
#ifndef JOY_CONFIG_H
#define JOY_CONFIG_H

#define JOY_NCH              2        /* load cells A, B */
#define JOY_SAMPLE_PERIOD_MS 12.5f    /* HX711 at 80 SPS */
#define JOY_STEP_MS          10.0f    /* joy_core_step() period (100 Hz frames) */
#define JOY_STALE_MS         30u      /* no sample for this long -> STALE */
#define JOY_AHEAD_MS         10u      /* a sample stamped up to one step after the step's own time is fresh; more is a clock error -> STALE */
#define JOY_SAT_LIMIT        8300000L /* |raw| >= this -> saturated (full scale 8388607) */

#define JOY_ZERO_WINDOW      80       /* samples (1 s at 80 SPS) for zero capture */
#define JOY_ZERO_STABLE_N    0.10f    /* peak-to-peak force during zero capture */
#define JOY_ZERO_RANGE_FRAC  0.10f    /* zero must lie within this fraction of FS of the factory zero */
#define JOY_TRACK_TAU_S      10.0f    /* slow re-zero time constant while released */
#define JOY_TRACK_LIMIT_N    0.50f    /* re-zero only while the offset is below this */

#define JOY_TRACK_TOTAL_N    1.00f    /* re-zero at most this far from the captured zero: deadband - JOY_TRACK_LIMIT_N, so
                                       * a load that was tracked and then goes away stays inside the deadband */

#define JOY_NOISE_JUMP_N     5.0f     /* sample-to-sample jump that is not a hand */
#define JOY_NOISE_COUNT      3        /* consecutive jumps -> NOISE fault */
#define JOY_FROZEN_COUNT     40       /* identical raw values in a row (0.5 s) -> NOISE fault: a live bridge always shows noise */

#define JOY_CELL_FS_N        19.6f    /* 2 kg cell */
#define JOY_OVERLOAD_N       23.5f    /* 1.2 x FS: OVERLOAD flag */

#define JOY_DEADBAND_N       1.5f     /* radial deadband */
#define JOY_FULL_N           15.0f    /* force for 100 % */
#define JOY_EXPO             0.30f    /* 0 = linear */
#define JOY_BACK_MAX         0.30f    /* reverse speed limit in BACK mode */

#define JOY_MODE_NEUTRAL_MS  300u     /* stick neutral this long before a mode change */
#define JOY_MODE_RETURN_MS   10000u   /* BACK / PIVOT return to FORWARD after this neutral time */
#define JOY_MODE_REJECT_MS   1000u    /* MODE_REJECTED flag hold time */
#define JOY_BUTTON_DEBOUNCE  3        /* consecutive equal 10 ms samples */

#define JOY_CAL_MIN_POINTS   4        /* calibration needs >= 4 loaded directions */

#endif
