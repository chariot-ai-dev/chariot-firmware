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
- The firmware sources (`logic/`, `main/`) are as imported. Their comments still say `docs/JOYSTICK-FRAME.md` and
  `docs/DESIGN.md`: those files are in chariot-device (`joystick/JOYSTICK-FRAME.md`, `docs/DESIGN.md`).

### Evidence (pascal, 2026-12-29)

**Nothing was run on an ESP32, on the R5F or with load cells. Nothing was flashed.** The proofs below are host tests,
a cross-compile, and reading.

- **Host tests** (`make -C joystick/test test`, gcc 11.4, ASan and UBSan): 27 frame checks and 100 core checks pass.
  They cover `logic/` only. The code in `main/` (HX711 reader, tasks, UART, NVS, console, LED, watchdog) has no test.
- **Target build**: ESP-IDF v5.4.1 (`4c2820d377d1375e787bcef612f0c32c1427d183`), esp32c3, riscv32-esp-elf-gcc 14.2.0
  (crosstool-NG esp-14.2.0_20241119), out of tree: succeeds with 0 warnings. `wc_joystick.bin` is 231,968 bytes (0x38a20;
  78 % of the 1 MiB app partition free), the bootloader 20,768 bytes; DRAM 59,746 of 321,296 bytes (18.6 %).
- **CI build command**: run on pascal in the `espressif/idf` image pinned by digest, with the sources mounted read-only:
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

### Known, not fixed here

A behaviour change in this firmware needs its own review.

1. **`OVERVOLT` is never sent.** `R5F_STATUS` state bit 3 is specified, but the receiver never sets it, although its
   motor layer tracks over-voltage. The status frame is informational, and the stick does not use this bit.
2. **The sample age is not used by the receiver.** It decodes `age` and ignores it (the spec's rules do not require it).
   Old samples in fresh frames are caught only by the stick's own 30 ms STALE check.
3. **The stick accepts a non-finite calibration.** `cal add 0 nan` and `cal add 0 inf` parse, and the fit then succeeds
   with a NaN matrix. `cal add nan <grams>` also counts as a new direction every time, which defeats the
   four-direction minimum. `cal save` and the load from NVS do not check the values either.
   - Reproduced on the host: the core arms with fault 0 and gives throttle 0 and steering NaN. The noise-jump,
     zero-stability and zero-range checks cannot trip, because every comparison with NaN is false.
   - On the ESP32: **not executed.** Reading the disassembly of this build and of the C3 ROM float routines (revisions
     0, 101 and 3), NaN passes the clamp and converts to 0 or -1 of 1000: a stick that reports ARMED and no fault but does not
     drive. This holds for this compiler and ROM only; in C the conversion is undefined.
   - Fix: reject non-finite (and implausible) force, direction and matrix values in `joy_calfit_add` and
     `joy_calfit_solve`; have `joy_core_set_cal` treat a non-finite calibration as absent (fault NO_CAL), which also covers
     NVS; send 0 with a fault if a computed force is not finite.
   - Test: NaN, +inf and -inf in each of force, direction, matrix and zero; expect the fit refused, fault NO_CAL, not
     ARMED, throttle and steering 0.
4. **A sample stamped after the step's own time reads as stale.** `frame_task` takes `now` before it takes the lock. If
   the higher-priority HX711 task stores a sample with a later millisecond in between (for example while the console holds the
   lock), `now - last_t` wraps and the core latches STALE.
   - Reproduced on the host for the core (a sample 1 ms ahead gives fault 3, not ARMED). That the tasks can interleave
     this way is read from the source; it has not been seen on a chip.
   - It fails safe, since the output is 0, but it would stop the chair until the grip is released.
   - Fix: take `now` under the lock. Test: a sample 1 ms ahead of the step must not fault.

### Not tested

- Anything on hardware: the HX711 timing, 100 Hz frame timing, the UART link to the R5F, the grip line, the watchdog,
  NVS, the console, the LED, and calibration with real cells.
- The stick and the receiver together, on the host or on boards.
- `main/` beyond compiling.
