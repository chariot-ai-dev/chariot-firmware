# build

Builds the wheelchair's R5F firmware: ArduRover on Zephyr for the MAIN R5FSS1 core 0 of the BeagleBone AI-64.
All inputs are pinned in [`inputs.lock`](inputs.lock), and the compile runs without a network.

## Choose a variant first

The variants differ in safety: some can move the chair. A person picks the variant, in the `--variant` argument of
`build.sh`. There is no default, and the script stops without one.

| Variant | Motors | Use |
|---|---|---|
| `hil` | **No motor bridge.** The chair is simulated inside the firmware | simulation on the board |
| `imu,imu-spi,joystick,cam-imu,bench` | **Drives the motors, duty capped at 25 %.** Arms on mock sensors if no real IMU answers | the bench session, under its procedure only |
| any set without `bench`, e.g. `imu,joystick` | **Drives the motors with no duty cap** | none approved |
| `base` | **Contains the motor bridge with no duty cap.** Mock sensors block arming | none approved |

`imu`, `imu-spi`, `cam-imu`, `joystick` and `bench` can be combined; `hil` and `base` stand alone. After the build
the script checks the motor bridge, the duty cap and the simulation switch in the resulting configuration against the
variant. The variant is in the file name and in `BUILD-INFO`.

## What the images are not

- Not released, and not approved for a chair. Nothing built here has been run on a board. The HIL reference below has
  only an incomplete board run on record.
- `hil` says nothing about motors, brakes or sensors: it contains none of them. Its simulated chair also uses a
  wrong track width (0.56 m in `SIM_ChairPlant.h`); a fix is proposed and not in the pinned commit.
- Building does not install. These scripts never contact a board. Flashing or loading an image needs the owner's
  go for that action.

## Steps

Needs git, docker and about 5 GB. The first step uses the network, the second does not.

```
build/fetch.sh --image-archive ardupilot-ai64-v4.5.0.tar WORKDIR
CPUSET=0-4 build/build.sh --variant VARIANT --out OUTDIR WORKDIR
```

- `fetch.sh` clones each input by commit, then checks all of them: commit, clean tree, ArduPilot's gitlinks, the
  revisions in Zephyr's `west.yml`, the Zephyr tag and the container id. Any mismatch is an error.
  `fetch.sh --check WORKDIR` only checks; `build.sh` runs it before every build.
- `build.sh` needs an `OUTDIR` that does not exist, so every build starts clean. It leaves the ELF, `.config`,
  devicetree, `BUILD-INFO`, `SHA256SUMS`, `build.log` and the build tree there. `CPUSET` is optional.
- `compare.py REFERENCE REBUILT` compares two ELFs: whole file first, then the loaded segments.

Images are not committed. Refer to one by variant, commit and sha256.

## The container

`perotheia/ardupilot-ai64:v4.5.0` holds Zephyr SDK 1.0.1 (GCC 14.3.0), CMake and the Python tools. It is in no
registry, so it comes from a `docker save` archive. `inputs.lock` pins the image id. The archive used here has sha256
`ab9e4ee3b89503321d82f646bfbcc0bc3ecb361d48af65080627094bdf84798c`; another `docker save` may give another archive
hash for the same image.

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
With that id, this recipe reproduces it **byte for byte**:

```
build/build.sh --variant hil --embed-commit 4e256ff74bb15a2c5fc9e7b679a445f3d92c9c7b --out OUTDIR WORKDIR
```

`--embed-commit` is for this comparison only: the image then names a commit it was not built from. Without it, the
image names the pinned commit; it then differs from the reference in 20 loaded bytes, the version data.

Two clean builds from two separate fetches gave the same file, so a hash identifies a build. With the pinned commit's
own id, one build of each gave:

| Variant | sha256 of the ELF |
|---|---|
| `hil` | `961eea85190c6fda46ae2a8b274f334793335830f111bfd0d7864ad9bd6e27cb` |
| `imu,imu-spi,joystick,cam-imu,bench` | `f02fa97c64787491ef4d9a374fc088cf87b49cc0c4ac8e5c3a484f61a2dccab9` |

The bench image is **not** the prototype's staged BENCH image (`0031c370b7d5...`), which names an older ArduPilot
commit, `7956f14d`. The other variants were not built. On five cores a build took 5 to 9 minutes, depending on what else the
host was doing.
