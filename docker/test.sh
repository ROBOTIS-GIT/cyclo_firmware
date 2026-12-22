#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Exercise the staged tree without using host build outputs, Git history or submodules.
set -euo pipefail
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
root="$tmp/clean checkout"
launcher=./docker/container.sh
# Build with disposable names even if another checkout is already in use.
unset COMPOSE_PROFILES COMPOSE_PROJECT_NAME
export DOCKER_NAME_SUFFIX="_test_${BASHPID}_$RANDOM"
project=cyclo_firmware_dev$DOCKER_NAME_SUFFIX
image=robotis/cyclo-firmware$DOCKER_NAME_SUFFIX:latest
device=robotis/cyclo-firmware-device$DOCKER_NAME_SUFFIX:latest
cleanup() {
    if [[ -x "$root/$launcher" ]]; then "$root/$launcher" stop; fi
    docker image rm "$image" "$device" >/dev/null 2>&1 || :
    rm -rf -- "$tmp"
}
trap cleanup EXIT
git checkout-index --all --prefix="$root/"
cd "$root"

expect_error() {
    local reason=$1
    shift
    if "$@" > "$tmp/error" 2>&1 || ! grep -Fq "$reason" "$tmp/error"; then
        cat "$tmp/error" >&2
        echo "Expected error containing $reason" >&2
        exit 1
    fi
    echo "Rejected as expected: $reason"
}

# Work without launcher-only variables and keep the hardware profile opt-in.
compose=(docker compose --env-file /dev/null -f docker/docker-compose.yml)
(
    unset DOCKER_NAME_SUFFIX
    test "$("${compose[@]}" config --services)" = cyclo_firmware
    test "$("${compose[@]}" config --images)" = robotis/cyclo-firmware:latest
    test "$("${compose[@]}" config --images cyclo_firmware_device)" = robotis/cyclo-firmware-device:latest
)
expect_error "DOCKER_NAME_SUFFIX" env DOCKER_NAME_SUFFIX=bad/name "$launcher" build
expect_error "DOCKER_NAME_SUFFIX" env DOCKER_NAME_SUFFIX=-device "$launcher" build

# The small, original Docker build context must still work.
docker build tools/docker
"$launcher" help
"${compose[@]}" build
"$launcher" doctor
"$launcher" build
docker image inspect "$image" >/dev/null
if docker image inspect "$device" >/dev/null 2>&1; then
    echo "Unexpected device build" >&2
    exit 1
fi
"$launcher" setup --device | tee "$tmp/setup"
if ! "$launcher" setup --device > "$tmp/repeat" 2>"$tmp/repeat.err"; then
    cat "$tmp/repeat.err" >&2
    exit 1
fi
if grep -q '^Building ' "$tmp/repeat.err"; then
    echo "Unexpected rebuild" >&2
    exit 1
fi
cmp "$tmp/setup" "$tmp/repeat"
"$launcher" doctor --device

# Detect missing inputs, stale images and a broken toolchain before a build.
mv tools/sdk/package-lock.json "$tmp/lock"
expect_error 'missing input tools/sdk/package-lock.json' "$launcher" doctor
mv "$tmp/lock" tools/sdk/package-lock.json
cp tools/sdk/src/cli.ts "$tmp/cli"
echo "// $tmp" >> tools/sdk/src/cli.ts
expect_error 'Run ./docker/container.sh setup' "$launcher" doctor
mv "$tmp/cli" tools/sdk/src/cli.ts
cp docker/packs.sha256 "$tmp/packs"
echo >> docker/packs.sha256
"$launcher" doctor
expect_error 'Run ./docker/container.sh setup --device' "$launcher" device -- true
mv "$tmp/packs" docker/packs.sha256
grep -Fx "Checking $image" "$tmp/setup"
grep -Fx "Checking $device" "$tmp/setup"
expect_error 'Missing arm-none-eabi-objcopy' docker run --rm --pull never --network none \
    --read-only --tmpfs /opt/arm/bin "$image" cyclo-doctor dev
expect_error 'unsupported USB device' "$launcher" doctor --device --usb /dev/null
expect_error 'unsupported USB device' "$launcher" device --usb /dev/null -- true
expect_error 'select a firmware directory' "$launcher" device --files /dev -- true

mkdir -p tools/sdk/{node_modules,dist}
touch tools/sdk/{node_modules,dist}/host-only
"$launcher" start
container_id=$(docker container inspect --format '{{.Id}}' "$project")
test "$(docker container inspect --format '{{.Config.Image}}' "$project")" = "$image"
mkdir -p "$tmp/second/docker"
cp docker/{container.sh,docker-compose.yml} "$tmp/second/docker/"
expect_error "belongs to" "$tmp/second/$launcher" start
expect_error "belongs to" "$tmp/second/$launcher" stop
"$launcher" start
test "$(docker container inspect --format '{{.Id}}' "$project")" = "$container_id"
# These checks expand in the container shell.
# shellcheck disable=SC2016
isolated='
    test "$(id -u)" = "$1"
    test "$(id -g)" = "$2"
    test "$1" != 0
    test "$(ls /sys/class/net)" = lo
    test ! -e /dev/bus/usb
    test ! -e /var/run/docker.sock
    test ! -e /work/tools/sdk/dist/host-only
    test ! -e /work/tools/sdk/node_modules/host-only
    test ! -w /opt/cyclo/sdk
'
"$launcher" enter -- sh -ec "$isolated" sh "$(id -u)" "$(id -g)"
"$launcher" enter -- make -j4 check
"$launcher" enter -- make -j4 transfer-test
# Like make package, reinstall the locked SDK in a separate, empty directory.
"$launcher" enter -- sh -ec '
    mkdir /tmp/sdk-archive
    cp tools/sdk/package*.json /tmp/sdk-archive/
    npm --prefix /tmp/sdk-archive ci --offline --ignore-scripts --no-audit --no-fund
    test -x /tmp/sdk-archive/node_modules/.bin/tsc
'
output=products/k1_hat_c5/app/build/rev07
bin=k1_hat_c5_rev07.bin
test -O "$output/$bin"
"$launcher" enter -- cyclo-firmware inspect "$output/$bin" > "$tmp/app"
grep -q '"boardId": "k1_hat_c5_rev07"' "$tmp/app"
"$launcher" stop
test -f tools/sdk/node_modules/host-only
test -f tools/sdk/dist/host-only
test ! -e tools/sdk/dist/cli.js
"$launcher" enter -- cyclo-firmware inspect "$output/$bin" > "$tmp/restarted"
cmp "$tmp/app" "$tmp/restarted"

# shellcheck disable=SC2016
"$launcher" device --files "$output" -- sh -ec "$isolated"'
    test ! -e /work/Makefile
    test ! -w /files
    cyclo-firmware inspect "/files/$3"
' sh "$(id -u)" "$(id -g)" "$bin" > "$tmp/device"
cmp "$tmp/app" "$tmp/device"
sha=$(sha256sum "$output/$bin" | cut -d' ' -f1)
"$launcher" device --files "$output" -- cyclo-flash-c5 --board-revision rev07 --id 1 \
    --app "/files/$bin" --sha256 "$sha" --json > "$tmp/plan"
python3 -c 'import json,sys; assert json.load(open(sys.argv[1]))["result"]["dryRun"]' "$tmp/plan"
expect_error "selected PCB" "$launcher" device --files "$output" -- cyclo-flash-c5 \
    --board-revision rev05 --id 1 --app "/files/$bin" --sha256 "$sha" --json
h5output=products/k1_hat_h5/app/build/rev07
h5bin=k1_hat_h5_rev07.bin
expect_error "renumber" "$launcher" device --files "$h5output" -- cyclo-flash-h5 \
    --board-revision rev07 --id 1 --app "/files/$h5bin" --port /dev/ttyACM0 \
    --sha256 "$(sha256sum "$h5output/$h5bin" | cut -d' ' -f1)" --execute --json
"$launcher" device --ethernet -- sh -ec 'test -e /sys/class/net/eth0; test ! -e /dev/bus/usb'

# A fresh snapshot is sufficient for the package builder. No remote or submodules.
git init -q
git add -- .
git -c user.email=offline@example.invalid -c user.name=offline commit -q -m "Offline provisioning fixture"
"$launcher" enter -- make provision-package
candidates=(out/cyclo-firmware-provision-*.zip)
test "${#candidates[@]}" = 1
zip=${candidates[0]}
"$launcher" enter -- python3 tests/test_bundle.py "$zip"
args=(--bundle "/files/${zip##*/}" --sha256 "$(sha256sum "$zip" | cut -d' ' -f1)" --json)
for rev in rev05 rev07; do
    "$launcher" device --files out -- cyclo-provision-hat --board-revision "$rev" "${args[@]}" > "$tmp/hat-$rev"
done
"$launcher" device --files out -- cyclo-provision-imu "${args[@]}" > "$tmp/imu"
python3 - "$tmp/hat-rev05" "$tmp/hat-rev07" "$tmp/imu" <<'PY'
import json, sys
for path, fixture in zip(sys.argv[1:], ("hat-rev05", "hat-rev07", "imu-rev07")):
    with open(path) as stream:
        doc = json.load(stream)
    assert doc["ok"] and doc["mode"] == "plan" and doc["plan"]["fixture"] == fixture
    assert "confirmErase" not in doc
PY
echo "Offline checkout, restart, provisioning and device checks passed."
