# SPDX-License-Identifier: Apache-2.0
"""Stage a verified Pocket firmware file, or the whole SD package, on an identified SD card."""
import json
import os
from pathlib import Path, PurePosixPath
import re
import signal
import struct
import subprocess
import sys
from tempfile import mkdtemp, NamedTemporaryFile

from commands import ROOT, Arguments, VERSION, digest, require


POCKET_VERSIONS = ("2.12.6", "2.10.0")
FOLDERS = ("FIRMWARE", "MODELS", "RADIO", "SCRIPTS", "SOUNDS")
IDENTITY = "RADIO/k1-radio-name.txt"
SETTINGS = ("MODELS/model00.yml", "RADIO/k1-modes.txt")
MOUNT_HELP = ("Select USB Storage (SD) on the transmitter, mount the card and check it with: "
              "findmnt -t vfat. See docs/radio-sources.md.")


def regular(path, limit=512):
    require(path.is_file() and not path.is_symlink() and path.stat().st_size <= limit,
            f"expected regular file up to {limit} bytes: {path}")
    return path.read_bytes()


def check_image(source, serial, expected):
    # The package holds one generic K1 file. The embedded serial is checked below.
    versions = {f"{name}-{v}-POCKET.bin": v for name in (serial, "K1") for v in POCKET_VERSIONS}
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
    require(os.geteuid() != 0, "run this command as the desktop user, without sudo")
    require(root.is_absolute(), f"use an absolute path for --sd-root: {root}")
    require(root.exists(), f"{root} does not exist. {MOUNT_HELP}")
    require(root.is_dir(), f"{root} is not a folder. Use the folder where the card is mounted. {MOUNT_HELP}")
    require(root.resolve() == root, f"use the real folder, not a symlink: {root.resolve()}")
    result = subprocess.run(["findmnt", "-J", "-M", root, "-o", "SOURCE,FSTYPE,OPTIONS,MAJ:MIN"],
                            capture_output=True, text=True, timeout=5)
    require(result.returncode == 0, f"no SD card is mounted at {root}. {MOUNT_HELP}")
    mount, = json.loads(result.stdout)["filesystems"]
    require(mount["fstype"] == "vfat", f"{root} is not a FAT volume. {MOUNT_HELP}")
    require("rw" in mount["options"].split(","), f"the card at {root} is mounted read-only")
    require(Path(mount["source"]).is_block_device(), f"{root} is not the mounted card itself")
    require(os.access(root, os.W_OK), f"your user cannot write to {root}. "
            "Unmount the card and mount it with: -o uid=$(id -u),gid=$(id -g)")
    return mount["maj:min"], root.stat().st_dev


def find_card(serial):
    """Return the one mounted FAT volume with this K1 name."""
    result = subprocess.run(["findmnt", "-J", "-l", "-t", "vfat", "-o", "TARGET"],
                            capture_output=True, text=True, timeout=5)
    cards = []
    for mount in json.loads(result.stdout or '{"filesystems": []}')["filesystems"]:
        root = Path(mount["target"])
        try:
            if regular(root / IDENTITY).decode("ascii").strip() == serial:
                cards.append(root)
        except (OSError, ValueError):
            continue  # Another FAT volume, for example /boot/efi.
    require(cards, f"no mounted SD card is named {serial}. {MOUNT_HELP} "
            "Select a stock card, which has no name yet, with --sd-root")
    require(len(cards) == 1, f"more than one mounted card is named {serial}: "
            f"{', '.join(map(str, cards))}. Select one with --sd-root")
    return cards[0]


def card(root, serial, full=False):
    identity = mount_id(root)
    for folder in FOLDERS:
        path = root / folder
        require(path.is_dir() and not path.is_symlink() and path.stat().st_dev == root.stat().st_dev,
                f"expected {folder} on the selected EdgeTX volume")
    # A complete copy also prepares a stock card, which has no K1 name or model yet.
    if not full or (root / IDENTITY).exists():
        require((root / IDENTITY).exists(), f"the card has no {IDENTITY}. "
                "Prepare a stock transmitter with --all --replace-settings")
        name = regular(root / IDENTITY).decode("ascii").strip()
        require(name == serial, f"wrong Pocket SD identity: the card is {name}, not {serial}")
    for path in ("RADIO/radio.yml",) if full else ("MODELS/model00.yml", "RADIO/radio.yml"):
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


def package_files(package, version):
    """Return the checked SD files of a package, without firmware and radio settings."""
    root = package.resolve()
    manifest = json.loads(regular(root / "manifest.json", 1024 * 1024))
    require(manifest["firmware"]["version"].split("-")[0] == version,
            "the SD package and the firmware need the same EdgeTX version")
    files = {}
    for item in manifest["files"]:
        target = PurePosixPath(item["target"])
        if item["category"] == "firmware" or target == PurePosixPath("RADIO/radio.yml"):
            continue
        source = root / item["source"]
        require(source.resolve().is_relative_to(root) and target.parts[0] in FOLDERS
                and ".." not in target.parts, f"unexpected package path: {target}")
        data = regular(source, 1024 * 1024)
        require(digest(data) == item["sha256"], f"package SHA-256 mismatch: {target}")
        files[str(target)] = data
    return files


def current(root, target):
    path = root / target
    require(path.resolve() == root.resolve() / target, f"refusing symlink: {target}")
    return regular(path, 1024 * 1024) if path.exists() else None


def compare(root, name, serial, data, extra=None, replace_settings=False):
    """Return the wanted files, the action for each file and the old contents. Write nothing."""
    files = {**(extra or {}), f"FIRMWARE/{name}": data}
    if extra is not None and not (root / IDENTITY).exists():
        require(replace_settings or not (root / SETTINGS[0]).exists(),
                "the card has a model but no K1 name; use --replace-settings to install the K1 model")
        files[IDENTITY] = f"{serial}\n".encode()
    old = {target: current(root, target) for target in files}
    actions = {}
    for target in files:
        if old[target] is None:
            actions[target] = "add"
        elif target in SETTINGS and not replace_settings:
            actions[target] = "keep"
        else:
            actions[target] = "unchanged" if old[target] == files[target] else "replace"
    return files, actions, old


def stage(root, name, serial, data, report, extra=None, replace_settings=False):
    """Copy the firmware and, if given, the package files. Undo every change on failure."""
    full = extra is not None
    identity = card(root, serial, full)
    files, actions, old = compare(root, name, serial, data, extra, replace_settings)
    if full:
        report["files"] = actions
    changed = [target for target in files if actions[target] in ("add", "replace")]
    if "replace" in actions.values():
        folder = Path(mkdtemp(prefix="K1-backup-", dir=root))
        for target in changed:
            if old[target] is not None:
                (folder / target).parent.mkdir(parents=True, exist_ok=True)
                replace(folder / target, old[target])
        report["backupFolder"] = str(folder)
        firmware = f"FIRMWARE/{name}"
        if actions[firmware] == "replace":
            report["backup"] = {"file": str(folder / firmware), "sha256": digest(old[firmware])}
        print(f"Verified backup: {folder}", file=sys.stderr)
    require(card(root, serial, full) == identity and all(current(root, t) == old[t] for t in files),
            "Pocket SD changed")
    try:
        # The radio compiles each script again. An old .luac would hide the new script.
        for target in files:
            if target.endswith(".lua"):
                (root / target).with_suffix(".luac").unlink(missing_ok=True)
        for target in changed:
            (root / target).parent.mkdir(parents=True, exist_ok=True)
            replace(root / target, files[target])
    except BaseException:
        # Ctrl+C also restores the card. Ignore another one until that is done.
        handler = signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            if card(root, serial, full) == identity:
                for target in changed:
                    if old[target] is None:
                        (root / target).unlink(missing_ok=True)
                    elif current(root, target) != old[target]:
                        replace(root / target, old[target])
                report["restored"] = True
        finally:
            signal.signal(signal.SIGINT, handler)
        raise
    return "staged" if changed else "unchanged"


def main():
    p = Arguments(description=__doc__, epilog=
                  "SD card files only. No internal flash, radio.yml or ELRS changes. Replaced files are "
                  "saved in a K1-backup-* folder on the card. A failed or interrupted copy is undone. "
                  "Use --all --dry-run to see what would change on the mounted card. "
                  "docs/radio-sources.md shows how to mount the card.")
    p.add_argument("serial", type=str.upper, help="SNPR50A followed by four digits")
    p.add_argument("--firmware", type=Path, help="serial-specific EdgeTX Pocket BIN")
    p.add_argument("--package", type=Path,
                   help="local SD package; default with --all: external/radiomaster_sdcard")
    p.add_argument("--all", action="store_true",
                   help="also copy the scripts and voices of the SD package; the model and the motion "
                        "list are only added if the card has none")
    p.add_argument("--replace-settings", action="store_true",
                   help="with --all, REPLACE the model and the motion list on the card with the package "
                        "files: your own motion names and model changes are replaced; required for a "
                        "stock transmitter")
    p.add_argument("--sha256", required=True, help="trusted digest of the exact Pocket BIN")
    p.add_argument("--sd-root", type=Path, help="folder where the SD card is mounted, for example /mnt/k1radio; "
                   "if omitted, the mounted card with this serial is used")
    p.add_argument("--confirm-serial")
    p.add_argument("--robot-off", action="store_true", help="confirm the robot is powered off")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="write nothing (default)")
    mode.add_argument("--execute", action="store_true", help="copy to a previously identified Pocket SD")
    p.add_argument("--json", action="store_true")
    a = p.parse_args()
    if not re.fullmatch(r"SNPR50A[0-9]{4}", a.serial):
        p.error("invalid Pocket serial")
    if a.execute and not (a.robot_off and a.confirm_serial == a.serial):
        p.error("--execute requires --robot-off and matching --confirm-serial")
    if not a.all and (a.replace_settings or bool(a.firmware) == bool(a.package)):
        p.error("use --firmware or --package; --all accepts both and --replace-settings")
    package = a.package or ROOT / "external/radiomaster_sdcard"
    source = a.firmware
    if not source:
        folder = package / "sdcard/FIRMWARE"
        choices = [folder / f"{name}-{v}-POCKET.bin" for name in (a.serial, "K1") for v in POCKET_VERSIONS]
        source = next((path for path in choices if os.path.lexists(path)), choices[0])
    report = {"schema": 1, "version": VERSION, "operation": "stage-pocket", "ok": False,
              "serial": a.serial, "target": f"FIRMWARE/{source.name}", "internalFlash": False}
    try:
        data = check_image(source, a.serial, a.sha256)
        report.update(sha256=digest(data), bytes=len(data),
                      rfHandoffMarkers=all(k in data for k in (b"K1RF/1 ON", b"K1RF/1 OFF")))
        extra = package_files(package, source.name.split("-")[1]) if a.all else None
        if not a.sd_root and (a.execute or a.all):
            try:
                a.sd_root = find_card(a.serial)
            except ValueError as error:
                if a.execute:
                    raise
                report["note"] = f"package check only: {error}"
        if a.sd_root:
            report["sdRoot"] = str(a.sd_root)
        if a.all and not a.execute:
            if a.sd_root:
                card(a.sd_root, a.serial, True)
                report["files"] = compare(a.sd_root, source.name, a.serial, data, extra, a.replace_settings)[1]
            else:
                report["files"] = {t: "keep, or add if missing" if t in SETTINGS and not a.replace_settings
                                   else "copy" for t in (*extra, report["target"])}
        report["result"] = stage(a.sd_root, source.name, a.serial, data, report, extra,
                                 a.replace_settings) if a.execute else "plan"
        report["ok"] = True
    except (KeyError, ValueError, OSError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    except KeyboardInterrupt:
        report["error"] = "interrupted"
    print(json.dumps(report, indent=None if a.json else 2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
