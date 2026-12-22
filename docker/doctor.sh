#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# This check does not open any serial, network or debug probe connection.
set -euo pipefail
echo "Cyclo $1 ($(cat /opt/cyclo/image-key))"
for tool in node python3 arm-none-eabi-objcopy cyclo-firmware; do
    command -v "$tool" >/dev/null || { echo "Missing $tool" >&2; exit 1; }
done
node --version
python3 --version
arm-none-eabi-objcopy --version | sed -n '1p'
(cd /opt/cyclo/sdk && node -e 'require("serialport"); import("./dist/index.js")')
case "$1" in
    dev)
        for tool in npm git cc c++ cmake make arm-none-eabi-gcc arm-none-eabi-g++; do
            command -v "$tool" >/dev/null || { echo "Missing $tool" >&2; exit 1; }
        done
        arm-none-eabi-gcc --version | sed -n '1p'
        test -x /opt/cyclo/sdk/node_modules/.bin/tsc || { echo 'Missing TypeScript compiler' >&2; exit 1; }
        ;;
    device)
        verify-firmware --help >/dev/null
        for tool in cyclo-flash-c5 cyclo-flash-h5 cyclo-flash-imu cyclo-provision-hat \
                    cyclo-provision-imu cyclo-stage-pocket; do
            "$tool" --help >/dev/null
        done
        python3 -c 'import serial, sys, usb.backend.libusb1 as u; sys.exit("libusb missing" if u.get_backend() is None else 0)'
        (cd "$PYOCD_PROJECT_DIR" && sha256sum -c packs.sha256)
        python3 - <<'PY'
import json
import subprocess
from pathlib import Path
import sys
from pyocd.probe.stlink_probe import StlinkProbe
from pyocd.probe.debug_probe import DebugProbe
sys.path.insert(0, "/opt/cyclo/tools/host")
from commands import cli
from bundle import TARGETS, BOOT, pack_hashes
from swd import debug_session
cli("version")
data = json.loads(subprocess.check_output(["pyocd", "json", "--targets"], timeout=120))
print("pyOCD", data["pyocd_version"])
targets = {t["name"] for t in data["targets"] if t["source"] == "pack"}
if data["pyocd_version"] != "0.44.1":
    raise SystemExit("unexpected pyOCD version")
class OfflineProbe(DebugProbe):
    unique_id = "offline"
    vendor_name = product_name = "offline"
    is_open = False

    def open(self):
        raise RuntimeError("doctor must never open a probe")

    def close(self):
        pass


packs = [str(Path("/opt/cyclo/packs") / name) for name in pack_hashes()]
for role in ("c5", "h5"):
    target = TARGETS[role][3]
    if data["status"] or target not in targets:
        raise SystemExit(f"Missing pyOCD target {target}")
    with debug_session(OfflineProbe(), role, packs) as session:
        session.target.create_flash()
        region = session.target.memory_map.get_region_for_address(BOOT)
        if (session.target.part_number.lower() != target or region.start != BOOT
                or region.length != 1024 * TARGETS[role][5] or not region.flash.is_erase_all_supported
                or region.flash.get_page_info(BOOT).size != (8192 if role == "c5" else 1024)):
            raise SystemExit(f"Invalid erase algorithm or flash layout for {target}")
    print(target, "OK")
PY
        ;;
    *) exit 2 ;;
esac
echo "Cyclo $1 OK"
