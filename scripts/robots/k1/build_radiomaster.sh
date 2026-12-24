#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build the K1 Pocket firmware for one transmitter from external/edgetx-k1-custom.
set -euo pipefail
root=$(cd -P "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
source=external/edgetx-k1-custom
image=ghcr.io/edgetx/edgetx-dev:2.12.0
fail() { echo "build_radiomaster.sh: $*" >&2; exit 1; }

serial=${1:-}
serial=${serial^^}
if [[ $# != 1 || ! $serial =~ ^SNPR50A[0-9]{4}$ ]]; then
    echo "Usage: scripts/robots/k1/build_radiomaster.sh SERIAL    (for example SNPR50A0000)" >&2
    exit 2
fi
cd "$root"
if [[ ! -e $source/.git ]] || git -C "$source" submodule status --recursive | grep -q '^-'; then
    fail "the EdgeTX source is missing. Run: git submodule update --init --recursive --depth 1 -- $source"
fi
[[ -z $(git -C "$source" status --porcelain) ]] || fail "$source has local changes. Commit or remove them first"
command -v docker >/dev/null || fail "install Docker first"
commit=$(git -C "$source" rev-parse --short=8 HEAD)

mkdir -p out
OUT=$(mktemp -d "$root/out/.pocket-XXXXXX")
export OUT
trap 'rm -rf -- "$OUT"' EXIT
echo "Building EdgeTX $commit for $serial. The first run also downloads the build image."
# Git finds a submodule by its place in the parent repository, so mount the
# whole checkout. The fixed time makes the image reproducible.
docker run --rm -u "$(id -u):$(id -g)" -v "$root":/w:ro -v "$OUT":/out --tmpfs /build:exec,mode=1777 \
    -e TZ=UTC -e SOURCE_DATE_EPOCH="$(git -C "$source" log -1 --format=%ct)" "$image" bash -ec "
    cmake -S /w/$source -B /build -DCMAKE_TOOLCHAIN_FILE=/w/$source/cmake/toolchain/arm-none-eabi.cmake \
        -DEdgeTX_SUPERBUILD=OFF -DNATIVE_BUILD=OFF -DPCB=X7 -DPCBREV=POCKET -DDEFAULT_MODE=1 \
        -DTRANSLATIONS=EN -DRADIOMASTER_RELEASE=OFF -DK1_BOOT_NAME=$serial
    cmake --build /build --target firmware -j\$(nproc)
    cp /build/firmware.bin /out/" > "$OUT/log" 2>&1 || { tail -n 40 "$OUT/log" >&2; fail "the build failed"; }

version=$(grep -aoE "edgetx-pocket-[0-9.]+ \($commit\)" "$OUT/firmware.bin" | head -n 1 | sed -E 's/edgetx-pocket-([0-9.]+) .*/\1/') ||
    fail "the image does not have the Git stamp $commit"
grep -aqF "K1BOOT: $serial" "$OUT/firmware.bin" || fail "the image does not have the serial $serial"
file=out/$serial-$version-POCKET.bin
mv -f "$OUT/firmware.bin" "$file"
sha=$(sha256sum "$file" | cut -d' ' -f1)
cat <<DONE
Firmware: $file
SHA-256:  $sha

Mount the SD card (see docs/radio-sources.md), then copy the files:
scripts/robots/k1/flash_radiomaster.sh $serial --all --firmware $file \\
  --sha256 $sha \\
  --confirm-serial $serial --robot-off --execute
DONE
