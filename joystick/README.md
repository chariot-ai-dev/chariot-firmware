# Force joystick firmware (ESP32-C3)

Reads the two load cells through two HX711 (80 SPS, shared SCK), turns them into a force vector
with a calibrated 2 x 2 matrix, applies zero tracking, plausibility checks, deadband / shaping
and the FORWARD / BACK / PIVOT mode button, and sends a JOY_STATE frame every 10 ms on UART1
to the AI-64's R5F ([JOYSTICK-FRAME.md](https://github.com/chariot-ai-dev/chariot-device/blob/main/joystick/JOYSTICK-FRAME.md), v1, in chariot-device). The USB port offers a text console.
Hardware: [DESIGN.md](https://github.com/chariot-ai-dev/chariot-device/blob/main/docs/DESIGN.md) section 10, wiring sheets 11a-11d and 12.

## Limits of this prototype: wheels off the ground only

**A cell that fades slowly gives wrong steering until it has gone, and some dead cells are never found.** Two cells
give two readings for two forces, so nothing is left to check them against. In simulation, with a push of 8 N
ahead, the steering is up to 40 % off:

| Dead input | Wrong output |
|---|---|
| fades to raw 0 within 50 / 200 ms | 0.1 / 0.2 s |
| fades to raw 0 within 1 / 2 s | 0.7 / 1.2 s |
| fades within 0.2 s to another level, and is quiet there | 1 s |
| dead since power-on at another level, and quiet | 0.2 s |
| **with hum of 0.1 N or more, or wandering by about 0.03 N in a second** | **seconds, or as long as the fault lasts** |
| **half dead: the wrong gain, a slow drift** | **as long as the fault lasts** |

* Run it with the **wheels off the ground**.
* **No rider with this stick** unless the chair has an independent stop that does not pass through the stick,
  and a hard cap on speed and turn rate outside it.
* All thresholds come from simulation and data sheets. None has been checked with real cells or a real hand.

## Layout

| Path | What |
|---|---|
| `logic/` | pure C, no ESP-IDF: `joy_frame.c` (frame codec + parser, CRC-16/CCITT-FALSE), `joy_core.c` (zero, plausibility, matrix, shaping, mode, calibration fit), `joy_config.h` (all thresholds) |
| `test/` | host tests of `logic/` with ASan/UBSan: `make -C test test` |
| `main/` | ESP-IDF app: HX711 reader (1 ms poll, both chips clocked together), 100 Hz frame task, R5F_STATUS receiver, USB console, WS2812 mode LED, NVS calibration |

## Build and flash

```sh
. $IDF_PATH/export.sh                     # ESP-IDF v5.4.1 (4c2820d3), target esp32c3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor     # USB of the ESP32-C3 (data-only cable is fine for flashing)
make -C test test                        # host tests, no hardware
make -C test test JOY_RECEIVER=<ardupilot> # also stick and receiver together: a checkout of the ArduPilot fork
                                         # it also compares both copies of joy_frame.{c,h}
```

## Safety behaviour (what the tests cover)

* throttle = steering = 0 unless: calibration present, zero captured, grip held, no fault, both
  HX711 fresh (sample within 30 ms). The R5F additionally checks the hard-wired grip line.
* Faults latch until the grip is released AND a new zero is captured (1 s of stable, unloaded
  readings within 10 % FS of the factory zero): saturation (open bridge / burn-out resistor),
  corrupt samples (jumps of > 5 N up and back within 2 samples, 3 in a row or more than 1 in 30), a frozen value (40 identical samples),
  a stale channel, zero out of range, no calibration. A calibration that is not usable (a
  non-finite value, a zero or near-singular matrix) counts as none, and a non-finite computed force also reports NO_CAL.
* The force comes from the median of the last 3 samples of each cell, so an isolated corrupt sample
  never reaches the output, whether or not it is frequent enough to be a fault.
* Lost cells. The matrix turns a dead cell into a sideways push. Three patterns are recognised:
  * one cell alone makes an **abrupt step** (1.5 N or more, within the settling of the converter), up or down, and
    does not move afterwards. For up to 100 ms, while that is judged, the output is the smaller of the command before
    the step and the new one, and 0 where they point opposite ways, so stopping never waits. Then it is 0, and after
    1 s it is a NOISE fault. The cell counts again once it follows the hand; a burst of noise is not enough;
  * a cell stays at **raw 0** (within 1000 counts) for about 0.2 s while the stick is pushed: output 0, then the fault.
    Both cells there is a fault at once, also at rest. That raw 0 is the level of a dead input is an
    assumption, and a doubtful one: with the 10 M burn-out resistors of the design an open signal wire saturates (a fault), but
    an open supply wire is calculated to read 0.3 to 1 N, the value of the unloaded cell. This rule does not see that;
  * a cell is **quiet** (moves less than 0.008 N in a quarter to half a second) at any level while the other one moves:
    output 0, then the fault. This relies on the noise of a dead input being below 100 counts.
* **Not detected**, besides what the limits above say: an input that takes longer than about 60 ms to settle after it was
  lost is no abrupt step and is found only by the other two patterns; a step smaller than 1.5 N; a lost cell while the
  other one shows less than the deadband (output 0, no fault, and it drives again when the contact returns); both cells
  dead when their zeros are within 0.1 N of raw 0, a dropout of both shorter than 0.2 s (the same), or both dead at
  another level: then the stick shows the offsets of the cells as a force that nobody applies, if they are large enough
  (from about 0.75 N in opposite directions).
* A **false fault** is possible with a very steady hand (0.02 N) after an abrupt push that only one cell sees, and
  with strong vibration at 25 to 30 Hz (3 to 5 N: one in 10 to 40 min of driving, at 30 Hz up to 7 a minute if the
  converter settles in one sample). Not tuned further: that needs the recordings listed below.
* **GRIP is the contact, nothing else**, in the next frame: a hand on the stick must stop self-driving, however it pushes.
  The flag NOT_NEUTRAL (bit 7) is set from then on until the force has been neutral (< 1.5 N) for 320 ms, and all forces in
  the frame are 0 while it is set. The receiver may drive only once it is clear: zero output alone is no proof, pulling
  back in FORWARD gives it too. A receiver that does not know the bit gets no force either, but it may leave HOLD and
  release its parking brake: update the receiver before the stick.
* **The end of NOT_NEUTRAL is no proof of a neutral hand** when a cell is dead or the zero is wrong. It ends under a steady push of 8 N if
  one cell is dead and the push is across the other one (2 of 36 directions), if both have been dead at raw 0 since before the grip
  (every direction: with calibrated zeros within 0.5 N of raw 0 such a stick even arms), and under 2 N if the zero was taken or
  tracked under a load. The output is 0 as long as nothing changes, but the receiver becomes active and may release the parking brake, and
  when the contact comes back the chair may drive. Waiting longer does not help. After a restart of the ESP32 with the grip closed
  the bit stays set until a release.
* A stick somebody leans on very steadily while it takes its zero (within 0.1 N for 1 s) is accepted with a wrong
  zero, up to 10 % of full scale per cell. On a shaking chair (from about 0.05 N at 10 Hz) it may not re-arm. Averaging
  instead of the peak-to-peak limit would arm there, but in simulation it also accepts a leaning hand in 73 to 100 %
  of the cases where the limit refuses it, so it is not used.
* Slow zero tracking (tau 10 s) only while the grip is released and the residual force is
  below 0.5 N, and never more than 1 N from the captured zero: a load that was tracked and then
  goes away leaves less than the deadband.
* Mode button: debounced; a press is accepted only after 300 ms with the stick neutral
  (< 1.5 N), otherwise refused (LED flashes white, MODE_REJECTED flag). BACK / PIVOT fall back
  to FORWARD after 10 s neutral. BACK limits reverse to 30 %; PIVOT forces throttle 0.
* Task watchdog (1 s, panic + reboot) on the HX711 and frame tasks; the USB text copy runs in
  its own low-priority task so a stalled USB host can never delay a frame.

## Cell layout

The two bar cells are **60 degrees** apart (as told by the owner on 2026-12-29, not yet measured; earlier
documents say 30). Each bar is one full bridge and gives one signal, so there is no redundancy inside a
bar. Compared with one cell, the force noise is 0.82 x along the bisector and 1.41 x across it, and a
push across the bisector shows with half its size in each cell. The code does not contain the angle: it
comes with the fitted matrix. A stored calibration with the cells less than 45 degrees apart, such as one
for the old layout, is refused: the LED blinks red, `status` shows fault 8 (NO_CAL) and `cal=NO`, and
the console says why. Calibrate again.

## Console (USB, 115200 or any rate)

```
help
status                   current frame fields, faults, last R5F status
log on | off             every raw sample (80 per second) as CSV
stream on [div] | off    text copy of every div-th frame
raw                      mean raw counts of the last second
cal begin                stick unloaded, grip released: record the zero
cal add <deg> <grams>    hang a weight pulling towards <deg> (0 = forward, 90 = right)
cal fit                  least-squares matrix, needs >= 4 directions around the stick (use 8: every 45 deg)
cal save | show | clear  store in NVS / print / erase (erase disarms)
```

Calibration procedure: clamp the chair or the stick, `cal begin`, then for each of 8 directions
(0, 45, ..., 315 deg) hang a known weight (e.g. 1000 g) on a string over a pulley so it pulls
the grip horizontally in that direction, wait a second until it hangs still and type
`cal add <deg> 1000`; `cal fit`, `cal save`, release the grip: the LED turns from red to the mode
colour. A point is refused if the reading is not steady or the weight is below 153 g or above
2.4 kg; the fit is refused if the directions leave a gap above 120 deg or a point misses it by more
than 15 % of the largest force; then every point is listed with its miss, and the one without which the
others agree is marked (with only 4 directions more than one can be marked).

The fit also compares each cell with its rated output, `JOY_CELL_MVV` in `joy_config.h`. It is refused
outside +-40 %, so all weights wrong by a factor of 2 are found, by less than 1.4 not. The value,
1.0 mV/V, is from the label of the cells (read by the owner, 2026-12-29); other cells need theirs. `cal show`
prints the measured mV/V and the angle between the cells: compare them with the label and the drawing.

**Then check the signs by hand**: push forward and right, and read `status`: fx > 0, then fy > 0.
The fit cannot see an error that all points share: with 4 directions, 0 and 180 swapped is a clean
mirror image; so is every direction turned by the same angle.

## What to record on the bench

The thresholds need these recordings. No tool is needed besides the console: save its output, type `log on`, do one
thing, type `log off`. A line is `R,ms,A,B,grip,fault,throttle,steering,dropped`; `dropped` must stay 0. Before
calibration the log works too.

1. **First of all, before anyone relies on the raw 0 rule:** with the burn-out resistors fitted and the stick at rest, open one supply
   wire of a cell, then the other, then both (E+, E-, both), 30 s each, for each cell. Calculated: 0.3 to 1 N, steady, instead of raw 0; then the
   rule for raw 0 does not see a lost supply wire at all, and only the abrupt step and the quiet cell are left.
2. The measured **angle** between the cells (`JOY_CELL_ANGLE_DEG`), and their full scale on the label (taken as 2 kg). The rated
   output is known: 1.0 mV/V.
3. Stick at rest, 60 s, twice an hour apart, once cold and once warm: noise, drift, offset of each cell from raw 0.
4. Each cell unplugged in turn at the amplifier (all four wires, then only E+, only E-, then one signal wire; with the burn-out resistors fitted), and both, 30 s
   each: the **level and noise of a dead input**. If it is not raw 0 +-1000, `JOY_DEAD_COUNTS` and the rule are wrong.
   Note **how long the input takes to settle** after the plug is pulled: slower than about 60 ms escapes the rule for
   steps. Repeat with the motors running (hum) and with the cable moved by hand.
5. The same while someone pushes with about 8 N: what a real loss looks like. Also a loose plug being wiggled.
6. A weight of 1 kg cut loose, 5 times: how many samples a step takes (`JOY_LOSS_SPAN`, `JOY_NOISE_JUMP_N`).
7. At least three people, 5 min each, **wheels off the ground**: calm, brisk, turning, pulling back; pushing as steadily as
   they can for 10 s in each of 8 directions; abrupt pushes and releases in each direction.
8. The same with the forearm resting on the armrest, and leaning on the stick without gripping, for 10 s.
9. The empty chair pushed by hand over a door sill, paving and gravel, with nobody touching the stick, then with a hand on it.
10. The motors running with the wheels off the ground, hand off: pickup and vibration.

From these: false faults per hour, output cuts per minute, and `JOY_ZERO_STABLE_N`, `JOY_STILL_N` and `JOY_DEAD_COUNTS`.

## LED

FORWARD green, BACK amber, PIVOT blue; dim while the hand is off the grip; red blinking =
fault or not calibrated; dim white = zeroing; white flashing = mode change refused;
magenta blinking = the chair is stopped from outside (e-stop, ELRS / GCS / Linux HOLD: release,
neutral, re-grip); mode colour blinking while gripped = the R5F waits for 300 ms of neutral.
