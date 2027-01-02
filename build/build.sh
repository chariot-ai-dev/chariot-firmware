#!/usr/bin/env bash
# Build the R5F firmware (ArduRover on Zephyr) from the inputs fetch.sh has checked. No network, clean tree.
#   build.sh --variant VARIANT --out DIR [--embed-commit SHA] WORKDIR
#
# VARIANT decides whether the image can move the chair, so there is no default (see README.md):
#   hil        simulated chair inside the firmware. The rules of the motor bridge (brake, stops, timeouts) run on
#              simulated motors, the joystick's receiver on a simulated stick; no code for the pins. Holds the motor PWM pins low and leaves the enable, brake
#              and arm pins as inputs (README.md, "Pins in the hil image"). Stands alone.
#   base       the board's own configuration. Motor bridge in, NO duty cap; mock sensors, which block arming.
#   or a comma-separated set of: imu imu-spi cam-imu joystick bench
#              Motor bridge in. With `bench`: duty capped at 25 % and arming allowed on mock sensors.
#              Without `bench`: NO duty cap.
# DIR must not exist. It receives the firmware, its .config and devicetree, hashes and the build tree.
# --embed-commit puts another ArduPilot commit id into the version strings; only for comparing with an old image.
# CPUSET=0-4 limits the container to those cores. This script never touches a board.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
die() { echo "build: $*" >&2; exit 1; }
usage() { sed -n '2,/^set /{/^set /!p}' "$0" >&2; exit 2; }

variant='' out='' embed='' i2099off='' likechair=''
while [ $# -gt 0 ]; do
    case $1 in
    --variant) variant=${2:-}; shift 2 || usage ;;
    --out) out=${2:-}; shift 2 || usage ;;
    --embed-commit) embed=${2:-}; shift 2 || usage ;;
    --i2099-off) i2099off=1; shift ;;     # counter-test: the hil image without the workaround for advisory i2099
    --like-chair) likechair=1; shift ;;   # the hil image without marks and without the freeze and stress tests, which no chair's image has
    -*) usage ;;
    *) break ;;
    esac
done
if [ $# != 1 ] || [ -z "$out" ]; then usage; fi
[ -n "$variant" ] || { echo "build: choose a variant with --variant; there is no default" >&2; usage; }
[ ! -e "$out" ] || die "$out exists; every build starts from an empty directory"
[ -z "$embed" ] || [[ $embed =~ ^[0-9a-f]{40}$ ]] || die "--embed-commit needs a full commit id"
work=$(cd "$1" && pwd)

# The order is fixed: later overlays override earlier ones, and bench must be last.
board=/ap/libraries/AP_HAL_Zephyr/boards/beagle/beaglebone_ai64
IFS=, read -ra asked <<< "$variant"
for v in "${asked[@]}"; do
    case $v in
    hil | base) [ "$variant" = "$v" ] || die "variant $v stands alone" ;;
    imu | imu-spi | cam-imu | joystick | bench) ;;
    *) die "unknown variant '$v'" ;;
    esac
done
name='' dts='' conf=''
for v in imu imu-spi joystick cam-imu bench hil; do
    [[ ,$variant, == *",$v,"* ]] || continue
    file=variant-$v
    [ "$v" != imu ] || file='variant-imu-i2c2'
    name=${name:+$name+}$v
    dts="${dts:+$dts;}$board/$file.dtsi"
    conf="${conf:+$conf;}$board/$file.conf"
done
name=${name:-base}

[ -z "$i2099off$likechair" ] || [ "$name" = hil ] || die "--i2099-off and --like-chair are for the hil image alone"

"$here/fetch.sh" --check "$work"

image=$(awk -F'\t' '$1 == "image" { print $2 }' "$here/inputs.lock")
ap=$(awk -F'\t' '$1 == "git" && $2 == "ardupilot" { print $4 }' "$here/inputs.lock")
id=${embed:-$ap}
mkdir -p "$out"
out=$(cd "$out" && pwd)
# waf writes into its source tree, so each build gets its own copy; the checked sources stay as they are.
cp -a --reflink=auto "$work/ardupilot" "$out/src"
if [ -n "$i2099off" ]; then
    echo CONFIG_SOC_TI_K3_R5F_ERRATUM_I2099_TEST_OFF=y > "$out/src/i2099-off.conf"
    conf="$conf;/ap/i2099-off.conf"
fi
if [ -n "$likechair" ]; then
    printf 'CONFIG_AP_HAL_ZEPHYR_%s=n\n' MARKS FREEZE_TEST > "$out/src/like-chair.conf"
    conf="$conf;/ap/like-chair.conf"
fi

args=(--rm --network none --read-only --tmpfs "/tmp:exec" -u "$(id -u):$(id -g)" -w /ap
    -v "$out/src:/ap" -v "$work/ws:/ws:ro"
    -e HOME=/tmp -e XDG_CACHE_HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -e PYTHON3=/opt/west/bin/python3
    -e PATH=/opt/west/bin:/usr/local/bin:/usr/bin:/bin
    -e ZEPHYR_BASE=/ws/zephyr
    -e "ZEPHYR_MODULES=/ws/modules/hal/cmsis;/ws/modules/hal/cmsis_6;/ws/modules/hal/libmetal;/ws/modules/lib/open-amp;/ws/modules/hal/ti"
    -e "GIT_VERSION=${id:0:8}" -e "GIT_VERSION_EXTENDED=${id:0:16}" -e "GIT_VERSION_INT=$((16#${id:0:8}))")
[ -z "${CPUSET:-}" ] || args+=(--cpuset-cpus "$CPUSET")
[ -z "$conf" ] || args+=(-e "ZEPHYR_EXTRA_DTC_OVERLAY=$dts" -e "ZEPHYR_EXTRA_CONF=$conf")

# One container for both steps: waf reads the variant again at link time to embed its parameters.
# With ZEPHYR_BASE unset waf would look for ardupilot/modules/zephyr, which is the wrong Zephyr.
echo "build: variant $name, log in $out/build.log"
start=$SECONDS
# shellcheck disable=SC2016  # expanded in the container
docker run "${args[@]}" "$image" ${NICE:+nice -n "$NICE"} bash -euc '
    : "${ZEPHYR_BASE:?must name the pinned Zephyr}"
    test -f "$ZEPHYR_BASE/VERSION"
    python3 ./waf configure --board beaglebone_ai64 --no-submodule-update
    python3 ./waf rover -j "$(nproc)"' > "$out/build.log" 2>&1 ||
    { tail -n 40 "$out/build.log" >&2; die "failed"; }
took=$((SECONDS - start))
mv "$out/src/build" "$out/tree"
rm -rf "$out/src"

z=$out/tree/beaglebone_ai64/zephyr_build
grep -qx 'ZEPHYR_BASE:[A-Z]*=/ws/zephyr' "$z/CMakeCache.txt" || die "the build used another ZEPHYR_BASE"

# The image must be what its name says.
has() { grep -qx "CONFIG_AP_HAL_ZEPHYR_$1" "$z/zephyr/.config"; }
cap="no duty cap"
freeze=FREEZE-TEST-NOT-FOR-A-CHAIR            # Freeze.cpp prints it: a packet can freeze the core
grep -qx CONFIG_SOC_TI_K3_R5F_ERRATUM_I2099=y "$z/zephyr/.config" || die "variant $name without the workaround for advisory i2099"
if [ -n "$i2099off" ]; then
    grep -qx CONFIG_SOC_TI_K3_R5F_ERRATUM_I2099_TEST_OFF=y "$z/zephyr/.config" || die "the workaround is not off"
else
    ! grep -qx CONFIG_SOC_TI_K3_R5F_ERRATUM_I2099_TEST_OFF=y "$z/zephyr/.config" || die "variant $name with the workaround off"
fi
has WATCHDOG=y || die "variant $name without the watchdog of the core"
sim_stick=SIMULATED-STICK-NOT-FOR-A-CHAIR    # JoystickSimPins.h prints it: a stick that a program on Linux can move
if [ "$name" = hil ]; then
    has HIL=y || die "variant hil without the simulated chair"
    ! has MOTOR_BRIDGE=y || die "variant hil contains the motor bridge's pins"
    has SIM_MOTORS=y || die "variant hil does not test the brake and stop rules: no simulated motors"
    has SIM_STICK=y && has FORCE_JOYSTICK=y || die "variant hil without the joystick's receiver on a simulated stick"
    if [ -n "$likechair" ]; then
        ! has FREEZE_TEST=y && ! has MARKS=y && ! grep -qa "$freeze" "$z/zephyr/zephyr.elf" || die "there are marks or tests in it"
    else
        has FREEZE_TEST=y && grep -qa "$freeze" "$z/zephyr/zephyr.elf" || die "variant hil cannot prove its watchdog"
    fi
    grep -qa "$sim_stick" "$z/zephyr/zephyr.elf" || die "variant hil does not say that its stick is simulated"
    note="simulation: brake and stop rules on simulated motors, no code for the pins; motor PWM pins held low, enable/brake/arm pins are inputs"
else
    has MOTOR_BRIDGE=y || die "variant $name has no motor bridge"
    ! has HIL=y || die "variant $name contains the simulated chair"
    ! has FREEZE_TEST=y && ! grep -qa "$freeze" "$z/zephyr/zephyr.elf" || die "variant $name can be frozen by a packet"
    ! has MARKS=y || die "variant $name contains the marks of a test image"
    ! has SIM_STICK=y && ! grep -qa "$sim_stick" "$z/zephyr/zephyr.elf" || die "variant $name contains the simulated stick"
    if [[ $name == *bench ]]; then
        has MB_DUTY_CAP=2500 || die "variant $name without the 25 % duty cap"
        cap="duty capped at 25 %, arming allowed on mock sensors"
    else
        has MB_DUTY_CAP=0 || die "variant $name has an unexpected duty cap"
    fi
    note="CAN DRIVE THE MOTORS: $cap"
fi

if [ -n "$i2099off" ]; then
    name=hil-i2099off
    note="COUNTER-TEST, THE CORE MAY HANG AT ANY MOMENT: $note"
fi
[ -z "$likechair" ] || name=$name-likechair
elf=ardurover-ai64-main_r5f1_0-$name.elf
cp "$z/zephyr/zephyr.elf" "$out/$elf"
cp "$z/zephyr/.config" "$out/$name.config"
cp "$z/zephyr/zephyr.dts" "$out/$name.dts"
{
    echo "variant: $name"
    echo "effect: $note"
    echo "ardupilot: $ap"
    [ -z "$embed" ] || echo "embedded id: $embed (NOT the commit that was built)"
    echo "inputs.lock: $(sha256sum < "$here/inputs.lock" | cut -d' ' -f1)"
    echo "seconds: $took"
} > "$out/BUILD-INFO"
(cd "$out" && sha256sum "$elf" "$name.config" "$name.dts" > SHA256SUMS)
cat "$out/BUILD-INFO" "$out/SHA256SUMS"
