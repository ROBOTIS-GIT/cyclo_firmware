# SPDX-License-Identifier: Apache-2.0
"""Stage one verified Pocket firmware file on a previously identified SD card."""
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
from tempfile import mkdtemp, NamedTemporaryFile

from commands import Arguments, VERSION, digest, require


POCKET_VERSIONS = ("2.12.6", "2.10.0")


def regular(path, limit=512):
    require(path.is_file() and not path.is_symlink() and path.stat().st_size <= limit,
            f"expected regular file up to {limit} bytes: {path}")
    return path.read_bytes()


def check_image(source, serial, expected):
    versions = {f"{serial}-{v}-POCKET.bin": v for v in POCKET_VERSIONS}
    require(source.name in versions, f"expected one of {', '.join(versions)}")
    marker = f"edgetx-pocket-{versions[source.name]}".encode()
    data = regular(source, 1024 * 1024)
    require(digest(data) == expected and len(data) >= 32768, "Pocket image size or SHA-256 mismatch")
    stack, reset = struct.unpack_from("<II", data)
    require(stack == 0x10010000 and reset & 1 and 0x08000000 < reset < 0x08000000 + len(data)
            and re.search(re.escape(marker) + rb"(?=[\x00\s]|$)", data),
            "invalid Pocket vector or firmware version mismatch")
    names = set(re.findall(rb"K1BOOT:\s*(SNPR50A[0-9]{4})(?![0-9A-Za-z])", data))
    require(names == {serial.encode()} and data.count(b"K1BOOT:") == 1,
            "expected a single matching embedded K1BOOT serial")
    return data


def mount_id(root):
    require(os.geteuid() != 0, "run as the desktop user")
    require(root.is_absolute() and root.resolve(strict=True) == root, "use an explicit non-symlink mount")
    result = subprocess.check_output(["findmnt", "-J", "-M", root, "-o", "SOURCE,FSTYPE,OPTIONS,MAJ:MIN"],
                                     text=True, timeout=5)
    mount, = json.loads(result)["filesystems"]
    require(mount["fstype"] == "vfat" and "rw" in mount["options"].split(",")
            and Path(mount["source"]).is_block_device(), "use the mounted writable Pocket FAT volume")
    return mount["maj:min"], root.stat().st_dev


def card(root, serial):
    identity = mount_id(root)
    for folder in ("FIRMWARE", "MODELS", "RADIO", "SCRIPTS", "SOUNDS"):
        path = root / folder
        require(path.is_dir() and not path.is_symlink() and path.stat().st_dev == root.stat().st_dev,
                f"expected {folder} on the selected EdgeTX volume")
    name = regular(root / "RADIO/k1-radio-name.txt").decode("ascii").strip()
    require(name == serial, "wrong Pocket SD identity")
    for path in ("MODELS/model00.yml", "RADIO/radio.yml"):
        require(regular(root / path, 1024 * 1024), f"missing existing {path}")
    return identity


def replace(target, data):
    path = None
    try:
        with NamedTemporaryFile(dir=target.parent, prefix="cyclo-", delete=False) as fp:
            path = Path(fp.name)
            fp.write(data)
            fp.flush()
            os.fsync(fp.fileno())
        require(regular(path, 1024 * 1024) == data, "temporary file did not verify")
        os.replace(path, target)
        subprocess.run(["sync", "-f", target.parent], check=True, timeout=60)
        require(regular(target, 1024 * 1024) == data, f"readback failed: {target}")
    finally:
        if path is not None:
            path.unlink(missing_ok=True)


def stage(root, name, serial, data, report):
    identity = card(root, serial)
    target = root / "FIRMWARE" / name
    require(not target.is_symlink(), "refusing firmware symlink")
    old = regular(target, 1024 * 1024) if target.exists() else None
    if old == data:
        return "unchanged"
    if old is not None:
        backup = Path(mkdtemp(prefix="K1-backup-", dir=root)) / name
        replace(backup, old)
        report["backup"] = {"file": str(backup), "sha256": digest(old)}
        print(f"Verified backup: {backup}", file=sys.stderr)
    require(card(root, serial) == identity and not target.is_symlink() and
            (regular(target, 1024 * 1024) if target.exists() else None) == old, "Pocket SD changed")
    try:
        replace(target, data)
    except Exception:
        if card(root, serial) == identity:
            if old is None:
                target.unlink(missing_ok=True)
            elif regular(target, 1024 * 1024) != old:
                replace(target, old)
        raise
    return "staged"


def main():
    p = Arguments(description=__doc__, epilog="SD firmware file only. No internal flash, settings or ELRS changes.")
    p.add_argument("serial", type=str.upper, help="SNPR50A followed by four digits")
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--firmware", type=Path, help="serial-specific EdgeTX Pocket BIN")
    src.add_argument("--package", type=Path, help="explicit local package containing sdcard/FIRMWARE")
    p.add_argument("--sha256", required=True, help="trusted digest of the exact Pocket BIN")
    p.add_argument("--sd-root", type=Path, help="absolute Linux FAT mount for this serial")
    p.add_argument("--confirm-serial")
    p.add_argument("--robot-off", action="store_true", help="confirm the robot is powered off")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="check the source only (default)")
    mode.add_argument("--execute", action="store_true", help="copy to a previously identified Pocket SD")
    p.add_argument("--json", action="store_true")
    a = p.parse_args()
    if not re.fullmatch(r"SNPR50A[0-9]{4}", a.serial):
        p.error("invalid Pocket serial")
    if a.execute and not (a.sd_root and a.robot_off and a.confirm_serial == a.serial):
        p.error("--execute requires --sd-root, --robot-off and matching --confirm-serial")
    source = a.firmware
    if a.package:
        folder = a.package / "sdcard/FIRMWARE"
        choices = [folder / f"{a.serial}-{v}-POCKET.bin" for v in POCKET_VERSIONS]
        source = next((path for path in choices if os.path.lexists(path)), choices[0])
    report = {"schema": 1, "version": VERSION, "operation": "stage-pocket", "ok": False,
              "serial": a.serial, "target": f"FIRMWARE/{source.name}", "internalFlash": False}
    try:
        data = check_image(source, a.serial, a.sha256)
        report.update(sha256=digest(data), bytes=len(data),
                      rfHandoffMarkers=all(k in data for k in (b"K1RF/1 ON", b"K1RF/1 OFF")))
        report["result"] = stage(a.sd_root, source.name, a.serial, data, report) if a.execute else "plan"
        report["ok"] = True
    except (ValueError, OSError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=None if a.json else 2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
