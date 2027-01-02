# build

Builds the wheelchair's R5F firmware: ArduRover on Zephyr for the MAIN R5FSS1 core 0 of the BeagleBone AI-64.
**Nothing in here is released for real motors.** Only the `hil` images are in use, and their motors are simulated.

All inputs are pinned in [`inputs.lock`](inputs.lock), and the compile runs without a network.

## Choose a variant first

The variants differ in safety: some can move the chair. A person picks the variant, in the `--variant` argument of
`build.sh`. There is no default, and the script stops without one.

| Variant | Motors | Use |
|---|---|---|
| `hil` | The rules of the motor bridge (parking brake, stops, timeouts) on simulated motors, **no code for the pins**. Zephyr still sets up the motor pins: [below](#pins-in-the-hil-image). The chair is simulated inside the firmware, and so is the rider's stick: a test on Linux moves it over RPMsg `sim-state`, and the receiver's real code reads it | simulation on the board |
| `imu,imu-spi,joystick,cam-imu,bench` | **Drives the motors, duty capped at 25 %.** Arms on mock sensors if no real IMU answers | the bench session, under its procedure only |
| any set without `bench`, e.g. `imu,joystick` | **Drives the motors with no duty cap** | none approved |
| `base` | **Contains the motor bridge with no duty cap.** Mock sensors block arming | none approved |

`imu`, `imu-spi`, `cam-imu`, `joystick` and `bench` can be combined; `hil` and `base` stand alone. After the build
the script checks the motor bridge, the duty cap and the simulation switch in the resulting configuration against the
variant. The variant is in the file name and in `BUILD-INFO`.

Two options build the `hil` image otherwise, for looking for a fault: `--like-chair` without the marks and without the freeze and
stress tests, as every image for a chair is; `--i2099-off` without the workaround for TI's advisory i2099. That a core froze because of
i2099 is suspected, not proven.

**No real motors with a `joystick` image before the dead-man stage was measured with a halted core.** If the core stops, the PWM, enable
and brake pins keep their last state, and a released brake stays released. Only the external stage then switches the outputs off: it
waits for edges on `DRV_ARM` and gives up after about 10 ms, by design. A core has stopped in a simulation run, and the
hardware watchdog cannot replace the stage: a core that hangs on a bus access does not answer it. So first halt the core with the outputs on and no motor connected, and measure at the outputs of the stage that all
eight go off, how long it takes, and that they stay off. Write the numbers into the record of the stage; without them the motors stay
unplugged.

## What the images are not

- Not released, and not approved for a chair. Only the `hil` images are
  meant for a board so far, with simulated motors.
- `hil` says nothing about how motors, brakes or sensors behave: it runs none of them, only the rules that command them. Its simulated chair differs
  from the real one: the pinned `SIM_ChairPlant.h` has a track of 0.56 m, measured on the chair is 0.565 m, so it
  turns about 0.9 % too fast for the same wheel speeds. It also has a wheel radius of 0.1775 m instead of the nominal
  0.15875 m, which does not enter the motion. The values' source is chariot-device `geometry/chair-geometry.yaml`;
  a correction exists and is not in the pinned commit.
- Building does not install. These scripts never contact a board. Flashing or loading an image needs the owner's
  go for that action.

## Pins in the `hil` image

`hil` leaves out the code that drives the motor pins, but its devicetree still enables the motor PWM and GPIO blocks, so Zephyr's
drivers configure those pins at every start. It is **not** true that the image drives no pin.

**Proven by reading** the image `961eea85…` (its ELF, `.config` and devicetree) and the sources at the pinned commits;
nothing was measured:

| Pins | What the image does | When |
|---|---|---|
| PWM: P8_19, P8_13 (left), P9_25, P8_37 (right) | **driven low.** The driver forces both outputs of each PWM block low, then connects the pins. No channel is started afterwards | driver init, `POST_KERNEL` 50 |
| Enable P8_07, P8_08; brake P8_09, P8_10 (high = released); `DRV_ARM` P8_14 | inputs with the SoC's internal pull-down; never made outputs | driver init, `PRE_KERNEL_2` 40 |
| E-stop sense P8_12 | input, no pull | the same |
| UART TX: P8_29, P9_16 | driven, as serial ports | UART init |

- There are no GPIO hogs. Nothing outside the drivers' own init refers to these PWM or GPIO devices, and only the safe-state
  hook writes their registers directly (on a fault, a stuck main loop or shutdown): PWM low, GPIO2 pins inputs.
- ArduPilot's generic outputs and GPIO (servo outputs, relays) cannot reach the pins by parameter, `SIM_OH_MASK` included:
  they bind through devicetree aliases (`ardupilot-pwm0`, `ardupilot-gpio0`...) that this image does not have.
- So on paper the image cannot enable the motor driver or release a brake. In the chariot-device cape design the drivers
  also need a square wave on `DRV_ARM`, which this image never produces, and 10 k resistors pull these lines low.

`build.sh` checks only that the motor bridge is configured out. It does not check the rest of this section: read it
again when the devicetree, the variant or a pin of `inputs.lock` changes.

**Only a scope on the bench can show:**

- the levels from power-on until the drivers run. The image does not control the pins then: boot loader and Linux settings,
  the SoC's reset state and the pull-downs do;
- a start after another firmware, without a power cycle. The PWM and GPIO blocks are not reset with the core, so the old
  levels stay until the init steps above. If the old firmware was running the motors, that includes its PWM and enables;
- that the pin settings take effect, and stay. The firmware does not unlock the pin-setting registers itself (it relies
  on the boot loader) and does not read them back, and Linux can write them too;
- glitches while a pin is switched over, and that the pull-downs on the real wiring are fitted and strong enough.

Until that is measured, do not treat `hil` as safe to run with motor power connected.

## Steps

Needs git, docker and about 2.2 GB (1.8 GB work directory, 0.4 GB per build output), plus 0.7 GB for the container
archive and docker's own copy of the image. The first step uses the network, the second does not.

```
build/fetch.sh --image-archive ardupilot-ai64-v4.5.0.tar WORKDIR
CPUSET=0-4 build/build.sh --variant VARIANT --out OUTDIR WORKDIR
```

- `--image-archive` is needed only if the container image is not loaded yet; see [The container](#the-container).
  Otherwise use `build/fetch.sh WORKDIR`.

- `fetch.sh` clones each input by commit, then checks all of them: commit, clean tree, ArduPilot's gitlinks, the
  revisions in Zephyr's `west.yml`, the Zephyr tag and the container id. Any mismatch is an error.
  `fetch.sh --check WORKDIR` only checks; `build.sh` runs it before every build.
- `build.sh` needs an `OUTDIR` that does not exist, so every build starts clean. It leaves the ELF, `.config`,
  devicetree, `BUILD-INFO`, `SHA256SUMS`, `build.log` and the build tree there. `CPUSET` is optional.
- `compare.py REFERENCE REBUILT` compares two ELFs: whole file first, then the loaded segments. It has no built-in
  reference: you give both files ([where to get one](#checked-against-the-reference)).

Images are not committed. Refer to one by variant, commit and sha256.

## The container

`perotheia/ardupilot-ai64:v4.5.0` holds Zephyr SDK 1.0.1 (GCC 14.3.0), CMake and the Python tools. It is in no
registry, so it comes from a `docker save` archive. **The archive cannot be downloaded yet**: ask the maintainers for
`ardupilot-ai64-v4.5.0.tar`. Without it, or the image already loaded, you cannot build.

Check the archive before loading it. `sha256sum ardupilot-ai64-v4.5.0.tar` must give
`ab9e4ee3b89503321d82f646bfbcc0bc3ecb361d48af65080627094bdf84798c`. Another `docker save` of the same image may give
another hash; what counts is the image id, which `inputs.lock` pins and `fetch.sh` checks after loading.

`--image-archive` runs `docker load`. That writes to the docker store shared by everyone on the host, not to `WORKDIR`,
and it moves the tag if another image has it. To see what is there first:
`docker image inspect -f '{{.Id}}' perotheia/ardupilot-ai64:v4.5.0`.

Rebuilding the container from its Dockerfiles would not give the same image: the apt packages and most Python
packages were never pinned. If the archive is lost, so is the pinned toolchain environment.

## Zephyr: which one

The build uses `perotheia/zephyr` at the commit in `inputs.lock`, through `ZEPHYR_BASE`. ArduPilot's own
`modules/zephyr` gitlink names a different, older Zephyr without this board. ArduPilot falls back to it when
`ZEPHYR_BASE` is unset, so `fetch.sh` leaves it out and fails if it is populated, and `build.sh` fails if
`ZEPHYR_BASE` is unset or if CMake used another one. Do not run `git submodule update` in the work directory.

## Checked against the reference

The surviving reference is a HIL image, sha256 `e0c86f437381a961c54b5600d96339fa70b99301c5e3b88cc9ecaef2efe763c4`.
It was built just before its sources were committed, so it carries the id of the parent commit in its version strings.
With that id and the `inputs.lock` of that time (ArduPilot `10729151`, Zephyr `acd7993b`), this recipe reproduced it **byte for byte**:

```
build/build.sh --variant hil --embed-commit 4e256ff74bb15a2c5fc9e7b679a445f3d92c9c7b --out OUTDIR WORKDIR
```

If `sha256sum` of your ELF gives the hash above, the comparison is done and `compare.py` is not needed. The reference
file itself is not published. For `compare.py`, use an ELF built with this command as `REFERENCE`, once its hash matches.

`--embed-commit` is for this comparison only: the image then names a commit it was not built from. Without it, the
image names the pinned commit; it then differs from the reference in 20 loaded bytes, the version data.

Two clean builds from two separate fetches gave the same file, so a hash identifies a build. One build of each with the pinned
commits (ArduPilot `dc1a2d5`, Zephyr `3d1bd5e1e`) gave:

| Image | sha256 of the ELF |
|---|---|
| `--variant hil` | `e2265c195114f388af884d354acaebf6da1530361cdf1df271613a0744cbf4bc` |
| `--variant hil --like-chair` | `3d0f92c3d7f578d3bbc4c3edd05ef4c06447129dfaf238ed579d2b7b8234c4ba` |

On five cores a build took 5 to 9 minutes on an idle
host, and 16 minutes with a second build on the same cores.
