# Migration record: chariot-firmware

## 2026-12-29: the force-joystick firmware from wc-hardware@b792402

| | |
|---|---|
| Source | `perotheia-packages/wc-hardware`, branch `main`, `b792402ebe0caa75b47206f0ddd053dffa76e38f`, path `fw/joystick/` |
| Destination | `joystick/` |
| Licence | the prototype has no licence file; the org licence is an open owner decision. No third-party source is copied in; the build links ESP-IDF, which is fetched separately |
| Secret scan | both imported commits (contents and messages): no keys, passwords, SSIDs, network addresses, home paths or private links. The messages carry `Co-Authored-By` lines. Commit author names and emails are the prototype's identities, as in the other migrated repositories |
| Split method | `git filter-repo`: `fw/joystick/` only, renamed to `joystick/`. 2 commits, merged with `--allow-unrelated-histories` (`d5a3357`). Old-to-new commit map: [`docs/migration/wc-hardware-b792402-joystick.commit-map`](docs/migration/wc-hardware-b792402-joystick.commit-map) |
| Removed / generated | nothing removed: `joystick/` at `d5a3357` is the same git tree as the source's `fw/joystick/`. Build output, `sdkconfig` and component-manager files are ignored, not tracked |
| Compatibility | see Evidence. This repository is not in the master lock yet, so nothing has been tested through it |
| Archive | wc-hardware stays read-only as the archive; nothing is deleted there |

### Changed after the import

- `joystick/README.md`: links to the frame spec and the design now point at chariot-device; the ESP-IDF path is `$IDF_PATH`.
- `joystick/test/test_frame.c`: an intermittent failure fixed (below).
- CI: `.github/workflows/check.yml` (host tests, hygiene) and `joystick-esp32c3.yml` (target build, on changes to `joystick/`).
- The firmware sources (`logic/`, `main/`) are as imported except for the fixes in items 3 to 10 below. Their comments still say `docs/JOYSTICK-FRAME.md` and
  `docs/DESIGN.md`: those files are in chariot-device (`joystick/JOYSTICK-FRAME.md`, `docs/DESIGN.md`).

### Evidence (2026-12-29)

**Nothing was run on an ESP32, on the R5F or with load cells. Nothing was flashed.** The proofs below are host tests,
a cross-compile, and reading.

- **Host tests** (`make -C joystick/test test`, gcc 11.4, ASan and UBSan): 27 frame checks and 100 core checks pass.
  They cover `logic/` only. The code in `main/` (HX711 reader, tasks, UART, NVS, console, LED, watchdog) has no test.
- **Target build**: ESP-IDF v5.4.1 (`4c2820d377d1375e787bcef612f0c32c1427d183`), esp32c3, riscv32-esp-elf-gcc 14.2.0
  (crosstool-NG esp-14.2.0_20241119), out of tree: succeeds with 0 warnings. `wc_joystick.bin` is 231,968 bytes (0x38a20;
  78 % of the 1 MiB app partition free), the bootloader 20,768 bytes; DRAM 59,746 of 321,296 bytes (18.6 %).
- **CI build command**: run in the `espressif/idf` image pinned by digest, with the sources mounted read-only:
  same compiler, same size, 0 warnings. The workflows have not run on GitHub yet.

### The intermittent host test: a test defect, not a codec defect

`state_roundtrip` compared two `joy_state_t` with `memcmp`. The struct is 14 bytes with 13 bytes of fields; byte 13 is
padding, which neither the initialiser nor the decoder has to set, so the result depended on stack contents.

- With both structs filled with known patterns, the round trip differs in byte 13 only, and only when the fills
  differ. MemorySanitizer reports an uninitialised read in that `memcmp`.
- Before the fix, 200 runs per level (gcc, ASan and UBSan) failed 200 (`-O0`), 152 (`-O1`), 153 (`-O2`), 96 (`-O3`)
  and 161 (`-Os`) times.
- The test now compares every field. No failure in 200 runs of each test program at each of these five levels, with
  gcc and clang, with and without ASan and UBSan; MemorySanitizer is clean at `-O0` and `-O2`. clang's sanitizer runs
  were made with address randomisation off: on this host clang 14's ASan otherwise crashes at random even on an empty `main`.
- Four deliberate decoder errors (a wrong offset for age, fault, sideways force and steering) each make it fail.

### Both ends of the link against the frame spec

Spec: chariot-device `joystick/JOYSTICK-FRAME.md` (v1). Receiver: the ArduPilot fork at
`10729151834d01cbd1811f60bae24b596ec47ff6`, `libraries/AP_HAL_Zephyr/` (`Joystick.cpp`, `joy_arb.c`, `joy_frame.c`).
Compared by reading; the two ends have not been connected.

- Framing, CRC, field order, sequence rule (a step of 1 to 5), the 100 ms freshness limit and the pins agree.
- The receiver's arbitration tests pass on the host under ASan and UBSan at that commit.
- The receiver has its own copy of `joy_frame.{c,h}`, identical except for one added header line in each. The two files
  are left untouched here so that the copies stay comparable. A sync check comes when the fork is pinned.

### Known at the import

A behaviour change in this firmware needs its own review. Items 1 and 2 are open; 3 to 10 are fixed.

1. **`OVERVOLT` is never sent.** `R5F_STATUS` state bit 3 is specified, but the receiver never sets it, although its
   motor layer tracks over-voltage. The status frame is informational, and the stick does not use this bit.
2. **The sample age is not used by the receiver.** It decodes `age` and ignores it (the spec's rules do not require it).
   Old samples in fresh frames are caught only by the stick's own 30 ms STALE check.
3. **Fixed in `743ac16`: the stick accepted a non-finite calibration.** `cal add 0 nan` and `cal add 0 inf` parsed, the
   fit succeeded with a NaN matrix, and the core armed with fault 0, throttle 0 and steering NaN: no plausibility
   check can trip, because every comparison with NaN is false. `cal save` and the load from NVS did not check either.
   - Now: `joy_calfit_add` refuses a non-finite point, `joy_calfit_solve` refuses a non-finite result and then leaves the
     caller's matrix untouched, and `cal_save` refuses to store one. `joy_core_set_cal` treats a calibration with a
     non-finite matrix, N-per-count scale or factory zero as absent (NO_CAL), which covers NVS. A non-finite computed
     force gives zero output and latches NO_CAL.
   - This fix checks finiteness only; item 8 adds the plausibility limits.
   - Tested on the host: NaN, +inf and -inf in each point value, matrix element and factory zero, and in the
     captured zero; overflow of the scale, the force and the fit. These tests fail on the code before the fix.
   - Untested: the console, `cal_save` and the NVS load in `main/` (compiled and read only), and anything on an ESP32.
4. **Fixed in `5d6dc09`: a sample stamped after the step's own time read as stale.** `frame_task` took `now` before the
   lock; a sample stored in between with a later millisecond wrapped the age and latched STALE. It failed safe, but
   would have stopped the chair until the grip was released.
   - Now: `frame_task` takes `now` under the lock. The core also gives a sample up to 10 ms ahead (one step,
     `JOY_AHEAD_MS`) an age of 0; one further ahead still faults as STALE.
   - Also fixed: the frame's age field read 255 around the 32-bit millisecond wrap, and the age of the last
     `R5F_STATUS` (LED, console, text stream) could wrap in the same way.
   - Tested on the host: samples 0, 1 and 10 ms ahead do not fault, 11 ms and more do; an old sample is accepted at
     30 ms and faults at 31 ms, with the clock wrapping 0 to 40 ms after it.
   - Untested: the task interleaving itself, the time under the lock in `frame_task`, and the `R5F_STATUS` age. They
     are in `main/`, compiled and read only; the race has never been seen on a chip.

Evidence for items 3 and 4 (2026-12-29): 27 frame checks and 3037 core checks pass in 100 runs at each of `-O0`,
`-O1`, `-O2`, `-O3` and `-Os` (gcc, ASan and UBSan). The target build succeeds with 0 warnings; `wc_joystick.bin` is
232,640 bytes (0x38cc0). `logic/joy_frame.{c,h}` are unchanged.

An independent review of the stick found more, all from the import; items 5 to 10 were reproduced on the host first.

5. **Fixed in `c0cc81e`: a lost cell steered the chair.** Cell A without excitation turned an 8 N forward push into
   steering 890 of 1000 with no fault. Now a cell that drops alone and stays flat, or stays flat while the other one
   moves by 3 N, gives zero output at once and a NOISE fault after 200 ms.
   - Simulated losses during a push (16,000; 3 to 20 N, any direction, dead level within 2 N of the unloaded one): when
     the reading changed by 3.5 N or more, no wrong output (over 100 of 1000) lasted longer than 300 ms. In 85 cases
     (0.5 %), all with a smaller change, it lasted longer, with an error of at most 246 of 1000.
   - False faults in 20,000 simulated pushes per row: 0 in random directions; 0.02 % aimed exactly across one cell. With
     a hand 4 times steadier than modelled: 0.1 % and 16 %. The hand model is an assumption, not a measurement.
   - **Two cells cannot show:** a slow drift or wrong gain of one cell; a dead input that still picks up noise; a cell
     that carried little force when it died; a dead cell before the next push. A third cell, not in line with the others,
     covers these. Sensing the excitation at each cell covers a lost supply wire only.
6. **Fixed in `80f1059`: isolated corrupt samples reached the output**, up to throttle 500 with no hand force. Now the
   force uses the median of 3 samples, and spikes (up and back within 2 samples) are counted. The old check for 3 jumps
   in a row also faulted on normal use: 16 % of simulated pushes in random directions. Two corrupt samples in a row still
   pass the median, for at most 25 ms.
7. **Fixed in `c57e84e`: zero tracking had no total bound.** Now 1 N from the captured zero. A steady lean while the zero is
   captured is still accepted within 10 % of full scale (1.96 N per cell), as designed.
8. **Fixed in `a3ac59d`: useless or wrong calibrations were accepted.** Limits and reasons are in `joy_config.h`. An error
   shared by all points (0 and 180 swapped with 4 directions, a rotation, a scale) cannot be seen in the fit; the README
   and the console ask for a check of the signs by hand. A calibration stored earlier that fails the new limits gives
   NO_CAL: calibrate again.
9. **Fixed in `e773a53`: a frozen cell re-armed with the grip open, and a data gap skipped the 1 s zero.** A fault now empties
   the zero window.
10. **Fixed in `c4055c8`: MODE_REJECTED appeared after 24.8 days of uptime** without a refusal.

Evidence for items 5 to 10 (2026-12-29): the new tests fail before each fix. 27 frame checks and 17,214 core checks
pass in 50 runs at each of `-O0`, `-O1`, `-O2`, `-O3` and `-Os` (gcc, ASan and UBSan). The target build succeeds with 0
warnings; `wc_joystick.bin` is 237,856 bytes.

A review of items 5 to 10, and the real layout of the cells, led to items 11 to 17.

11. **Changed: the cells are 60 degrees apart, not 30** (told by the owner, not yet measured). Only tests, simulator, comments and
    README assumed 30; the force computation uses the fitted matrix and did not change. A calibration with the cells less than
    45 degrees apart is refused, so one of the old layout gives NO_CAL, and the console says why.
12. **Fixed: item 5 cut the output during ordinary steering**, 7.5 times a minute in simulated normal driving. The rule is replaced:
    abrupt step of one cell alone, or raw 0. See the README. Simulated, before and after, 60 degrees, 40 min per row:

    | | before | after |
    |---|---|---|
    | normal driving, cuts per minute | 7.5 | 0.1 |
    | brisk driving | 10.5 | 0.2 |
    | tremor 5 Hz, 1.5 N | 18.3 | 0.6 |
    | rough ground 8 Hz, 2 N | 169 | 0.5 |
    | very steady hand (0.02 N), false faults | 14 | 0 |
    | rough ground 30 Hz, 5 N, false faults | 0 | 4 |
    | sudden loss at 8 N, longest wrong output | 0 ms | 0 ms |
    | loss over 50 / 200 ms | 0 / 0 ms | 190 / 300 ms |
    | loss over 500 / 1000 ms | 4880 / 4810 ms | 650 / 1070 ms |
    | cell stuck at +12 N | 4970 ms | 10 ms |
    | dead input with noise of 1500 counts | 4880 ms | 0 ms |
    | both cells lost, zeros +2 / -2 N | 4980 ms | 260 ms |

13. **Fixed: both cells lost** steered with no hand on the stick if the zeros were off, and the chair drove again when contact returned.
14. **Fixed: weights wrong by a common factor of 2** were accepted. The rated output (`JOY_CELL_MVV`), 1.0 mV/V, is
    from the label of the cells (read by the owner, 2026-12-29).
    A refused fit names the points that may be bad.
15. **Fixed: gripping while pulling back counted as neutral** in the receiver (110 of 3000 simulated grips, now 0). GRIP is reported only
    from real neutral on. The frame format is unchanged, but GRIP = 0 can now also mean "closed, not neutral yet".
16. **Added: `log on`** prints every raw sample; the README lists what to record.
17. Items 5 and 8 above describe the earlier rule and limits; where they differ, the README is right.

Evidence for items 11 to 17 (2026-12-29): the new tests fail before each fix. 27 frame checks and 73,977 core checks pass in 5
runs at each of `-O0`, `-O1`, `-O2`, `-O3` and `-Os` (gcc, ASan and UBSan). The target build succeeds with 0 warnings;
`wc_joystick.bin` is 250,848 bytes. `logic/joy_frame.{c,h}` are unchanged.

A second look at items 11 to 17 led to items 18 to 22. The table in item 12 is the state before them.

18. **Fixed: item 15 broke the stop of self-driving.** With GRIP withheld, a rider who already pushed when the grip closed did not
    stop the chair (162 of 432 simulated grabs), and a disarm could take it from a rider holding on. GRIP is the contact again;
    flag bit 7, NOT_NEUTRAL, says that the force was not neutral yet. It needs the matching receiver.
19. **Fixed: the old command was held against a pull-back** for up to 100 ms (877 of 18,000 abrupt changes drove against the hand,
    now 0). While a step is judged the output is the smaller of both commands.
20. **Added: a quiet cell is dead at any level.** A slow decay to a level other than raw 0 is found after 0.9 s instead of never, a cell
    dead since power-on after 0.2 s. Hum of 0.1 N and wandering inputs are still not found.
21. **Changed: raw 0 counts after 6 samples, not 12.** Wrong output after a fade over 50 / 200 ms: 120 / 220 ms instead of 190 / 300; both
    cells lost: 150 instead of 220 ms. The price, cuts per minute: pivoting 0.6 to 2.0, calm driving 0.0 to 0.2.
22. **Added: `make test JOY_RECEIVER=...`** runs the stick against the real sources of the receiver.

Evidence for items 18 to 22 (2026-12-29): the new tests fail before each fix. 27 frame checks and 218,608 core checks pass in 5
runs at each of `-O0`, `-O1`, `-O2`, `-O3` and `-Os` (gcc, ASan and UBSan). Stick and receiver together pass with the
receiver at `4d22132`, which has the matching change; with the receiver before it they fail, as they should; so does
`4d22132` since the case of a vehicle armed after the grip is required, and `0049853` passes. The
target build succeeds with 0 warnings; `wc_joystick.bin` is 251,392 bytes. After that only the name of bit 7 went into
`logic/joy_frame.h`, as in the receiver's copy; the joint test compares both copies, except for the line `COPY of ...` on top of the receiver's.

Untested: the console, log and NVS code in `main/`, and all thresholds with real cells, a real HX711 and a real hand.

### Not tested

- Anything on hardware: the HX711 timing, 100 Hz frame timing, the UART link to the R5F, the grip line, the watchdog,
  NVS, the console, the LED, and calibration with real cells.
- The stick and the receiver together, on the host or on boards.
- `main/` beyond compiling.

## 2026-12-29: the R5F firmware build and two device-tree overlays

**`build/` (R5F firmware).** From the prototype's `percept/setup/ardupilot-ai64.sh` and `zephyr-ai64.sh`, rewritten:
inputs are fetched by commit from `perotheia/ardupilot` at `1072915` and `perotheia/zephyr` at `acd7993` instead of
upstream plus patch files; the compile has no network; the variant must be named.

- Evidence: the HIL variant reproduces the prototype image `e0c86f43…` byte for byte, with the parent commit id
  `4e256ff7` embedded as in the original. Two clean builds from separate fetches agree.
- Not migrated: the container Dockerfiles, the Zephyr sample apps, the image deployment.
- Not shown: any board run of these images; equality with the prototype's BENCH image, which embeds an older commit.
- Not reproducible: the build container. It is pinned by image id and kept as an archive; its apt packages and most of
  its Python packages were never pinned.

**`board/` (overlays).** `k3-j721e-ai64-r5fss1-lockstep.dtso` and `k3-j721e-ai64-ethfw-noserdes.dtso`: unchanged copies
from the board working directory; they were in no repository. dtc 1.6.1 reproduces the prototype's `.dtbo` files. Not
migrated: the bench overlay, the keep-psc module, the remoteproc setup.
