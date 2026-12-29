# Force joystick firmware (ESP32-C3)

Reads the two load cells through two HX711 (80 SPS, shared SCK), turns them into a force vector
with a calibrated 2 x 2 matrix, applies zero tracking, plausibility checks, deadband / shaping
and the FORWARD / BACK / PIVOT mode button, and sends a JOY_STATE frame every 10 ms on UART1
to the AI-64's R5F ([JOYSTICK-FRAME.md](https://github.com/chariot-ai-dev/chariot-device/blob/main/joystick/JOYSTICK-FRAME.md), v1, in chariot-device). The USB port offers a text console.
Hardware: [DESIGN.md](https://github.com/chariot-ai-dev/chariot-device/blob/main/docs/DESIGN.md) section 10, wiring sheets 11a-11d and 12.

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
* A cell that dies (excitation or wire lost, DOUT stuck low) reads a constant level near zero, which
  the matrix turns into a sideways push. If one cell drops alone and stays flat, or stays flat while
  the other one moves by 3 N, the output is 0 at once and after 200 ms it is a NOISE fault.
  **Not detected**: a slow drift or a wrong gain of one cell; a dead input that still picks up noise;
  a cell that carried little force when it died (up to about 25 % output error, until the push
  changes); a dead cell while nobody pushes, until the next push (up to 15 % output for a moment).
  Two cells give two readings for two forces, so nothing is left to check them against: that takes
  a third cell. A push exactly across one cell by an unnaturally steady hand can cause a false fault.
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
outside +-40 %, so all weights wrong by a factor of 2 are found, by less than 1.4 not. **The value is
assumed (1.0 mV/V for 2 kg): set it from the label of the cells before the first calibration.** `cal show`
prints the measured mV/V and the angle between the cells: compare them with the label and the drawing.

**Then check the signs by hand**: push forward and right, and read `status`: fx > 0, then fy > 0.
The fit cannot see an error that all points share: with 4 directions, 0 and 180 swapped is a clean
mirror image; so is every direction turned by the same angle.

## LED

FORWARD green, BACK amber, PIVOT blue; dim while the hand is off the grip; red blinking =
fault or not calibrated; dim white = zeroing; white flashing = mode change refused;
magenta blinking = the chair is stopped from outside (e-stop, ELRS / GCS / Linux HOLD: release,
neutral, re-grip); mode colour blinking while gripped = the R5F waits for 300 ms of neutral.
