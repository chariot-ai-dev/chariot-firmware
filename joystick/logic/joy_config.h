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

/* A jump up and back within 1 or 2 samples is a corrupt sample: the HX711 settles over 4 samples, so a
 * real force comes and goes in steps of one sign. A fast push or release is a row of jumps with one sign. */
#define JOY_NOISE_JUMP_N     5.0f     /* sample-to-sample jump that counts */
#define JOY_NOISE_SPIKE      30       /* a spike adds this, every sample takes 1 away: more than 1 in 30 is a fault */
#define JOY_NOISE_LIMIT      75       /* NOISE fault: the third spike in a row, or 3 within 15 samples */
#define JOY_FROZEN_COUNT     40       /* identical raw values in a row (0.5 s) -> NOISE fault: a live bridge always shows noise */

/* Loss of a cell. Two cells measure two forces, so a wrong one cannot be computed; only two patterns show it:
 * - an abrupt step of one cell alone, after which it does not move. A loss is over in one settling time, a
 *   correction by hand takes longer, and a hand keeps moving. The output holds the force from before the step
 *   while that is being decided, then it is zero, then a fault.
 * - a cell that stays at raw 0, where the converter reads without a cell. */
#define JOY_STILL_N          0.05f    /* does not move: 6 x the noise of the noisiest acceptable cell (sd 100 counts at
                                       * about 1.2e-5 N/count), 3 sd at 1500 counts of pickup on a dead input */
#define JOY_LOSS_STEP_N      JOY_DEADBAND_N  /* smaller steps cannot drive the chair by themselves */
#define JOY_LOSS_OTHER       0.15f    /* alone: the other cell moved less than this part of it */
#define JOY_LOSS_BEFORE      0.10f    /* abrupt: before the step the cell moved less than this part of it */
#define JOY_LOSS_SPAN        5        /* samples for a step to settle: 4 conversions, + 1 for the median */
#define JOY_LOSS_QUIET       3        /* samples looked at before and after the step */
#define JOY_LOSS_HOLD        8        /* samples: 100 ms, as long as the receiver uses a last frame (JOY_FRESH_MS) */
#define JOY_LOSS_MS          1000u    /* suspect for this long -> NOISE fault; the output is zero long before that */
#define JOY_ALIVE_RUN        12       /* samples in a row (150 ms) away from the level: it follows the hand again; noise comes back */
#define JOY_DEAD_COUNTS      1000.0f  /* mean of a dead input, from 0: 0.01 N. To be measured with the cell unplugged */
#define JOY_DEAD_MEAN        8        /* samples in that mean */
#define JOY_DEAD_RUN         6        /* samples in a row (75 ms, + 100 ms for the mean): a hand that pushes past this level does not stay */
#define JOY_DEAD_FORCE_N     0.10f    /* both inputs dead show at least this force: tells them from a stick at rest. A
                                       * captured zero is good to this (JOY_ZERO_STABLE_N). With zeros nearer to raw 0 it is not seen */
#define JOY_DEAD_ZERO_N      JOY_TRACK_LIMIT_N  /* the calibrated zero is this far from raw 0: an input at raw 0 does not arm */
/* - a cell that shows less than any hand does, while the other one moves: dead at whatever level, however it got there. */
#define JOY_QUIET_N          0.008f   /* peak-to-peak; 2 x that of the median of 3 with noise of sd 100 counts */
#define JOY_QUIET_OTHER_N    0.04f    /* the other cell moved this much: somebody has a hand on the stick */
#define JOY_QUIET_BLOCK      20       /* seen over the last 1 to 2 blocks: 0.25 to 0.5 s */
#define JOY_HIST             (2 * JOY_LOSS_QUIET + JOY_LOSS_SPAN)

#define JOY_CELL_FS_N        19.6f    /* 2 kg cell */
#define JOY_OVERLOAD_N       23.5f    /* 1.2 x FS: OVERLOAD flag */

#define JOY_DEADBAND_N       1.5f     /* radial deadband */
#define JOY_FULL_N           15.0f    /* force for 100 % */
#define JOY_EXPO             0.30f    /* 0 = linear */
#define JOY_BACK_MAX         0.30f    /* reverse speed limit in BACK mode */

#define JOY_GRIP_NEUTRAL_MS  320u     /* neutral after the grip closes: the 300 ms of the receiver and two frames */
#define JOY_MODE_NEUTRAL_MS  300u     /* stick neutral this long before a mode change */
#define JOY_MODE_RETURN_MS   10000u   /* BACK / PIVOT return to FORWARD after this neutral time */
#define JOY_MODE_REJECT_MS   1000u    /* MODE_REJECTED flag hold time */
#define JOY_BUTTON_DEBOUNCE  3        /* consecutive equal 10 ms samples */

#define JOY_CAL_MIN_POINTS   4        /* calibration needs >= 4 loaded directions */
#define JOY_CAL_MAX_POINTS   16       /* two rounds of the recommended 8 */
#define JOY_CAL_MAX_GAP_DEG  120.0f   /* largest gap between neighbouring directions: the minimum plan is every 90, + 30 */
#define JOY_CAL_MIN_N        JOY_DEADBAND_N  /* a lighter weight would not even move the chair (0 g, kg typed as g) */
#define JOY_CAL_MAX_N        JOY_OVERLOAD_N  /* beyond the end stops */
#define JOY_CAL_STEADY_FRAC  0.05f    /* peak-to-peak of the window / response to the weight: bounds the error of the mean */
#define JOY_CAL_RESIDUAL     0.15f    /* a point may miss the fit by this part of the largest force: strings off by
                                       * 5 deg cost up to 13 %, two of the 8 directions swapped at least 70 % */
#define JOY_CELL_ANGLE_DEG   60.0f    /* between the two cells, as told by the owner; not measured yet */
#define JOY_CAL_MIN_ANGLE    45.0f    /* a calibration with the cells closer is refused: halfway to the 30 deg of the old layout */
#define JOY_CELL_MVV         1.0f     /* rated output of a cell, mV/V at JOY_CELL_FS_N. From the label of the cells, read by the owner 2026-12-29 */
#define JOY_CELL_MVV_TOL     0.40f    /* accepted difference: a weight wrong by a factor of 2 is outside (0.5 and 2) */
#define JOY_COUNTS_PER_MVV   2147484.0f  /* HX711 at gain 128: 2^23 counts = 0.5 x supply / 128 */

#endif
