# SPDX-License-Identifier: Apache-2.0
"""Verify a trusted, single-source provisioning ZIP before opening any probes."""
import io
import json
import re
from pathlib import Path
from struct import pack, unpack_from
import subprocess
from zipfile import ZipFile, ZIP_STORED
from zlib import crc32

from commands import ROOT, VERSION, cli, digest, require

BOOT, APP, H5_EEPROM = 0x08000000, 0x08020000, 0x080E0000
TARGETS = {
    "c5": ("k1_hat_c5", "k1_hat_c5", 213, "stm32c532cc", 0x44f, 256),
    "h5": ("k1_hat_h5", "k1_hat_h5", 210, "stm32h562agix", 0x484, 1024),
    "imu": ("cyclo_imu_h5", "k1_imu_rev07", 6040, "stm32h562agix", 0x484, 1024),
}
MATRIX = {f"{details[0]}-{rev}": role for role, details in TARGETS.items()
          for rev in ("rev05", "rev07") if role != "imu" or rev == "rev07"}
MAX_ZIP = 64 * 1024 * 1024


def h5_metadata(image, fw):
    """Initial area 0 of stm32_eeprom. Publish the valid flag last."""
    def signed(header):
        return header[:-4] + pack("<I", crc32(header))

    data = signed(pack("<IHHII", 0x45504131, 1, 16, 1, 0))
    values = [(2, APP), (3, len(image)), (4, crc32(image)), (5, fw), (6, 1), (1, 1)]
    for seq, (key, value) in enumerate(values, 1):
        payload = pack("<B" if key == 1 else "<I", value)
        header = pack("<IHHIHHHHII", 0x45505231, 1, 28, seq, 2, key, len(payload),
                      0, crc32(payload), 0)
        data += (signed(header) + payload).ljust(32, b"\xff")
    return data


def distinct(pairs):
    result = dict(pairs)
    require(len(result) == len(pairs), "duplicate manifest keys")
    return result


def pack_hashes():
    lock = ROOT / "docker/packs.sha256"
    if not lock.is_file():
        lock = ROOT / "packs/packs.sha256"
    return {name: sha for sha, name in (line.split() for line in lock.read_text().splitlines())}


def read_zip(path, expected):
    with path.open("rb") as fp:
        raw = fp.read(MAX_ZIP + 1)
    require(len(raw) <= MAX_ZIP and digest(raw) == expected, "provisioning ZIP size or SHA-256 mismatch")
    names = {"manifest.json", "LICENSE", "THIRD_PARTY_NOTICES.txt"}
    names.update(f"{board}-{role}.{ext}" for board in MATRIX
                 for role in ("app", "bootloader") for ext in ("bin", "elf"))
    with ZipFile(io.BytesIO(raw)) as archive:
        require(len(archive.namelist()) == len(names) and set(archive.namelist()) == names,
                "missing, duplicate or unexpected provisioning files")
        require(all(f.compress_type == ZIP_STORED and f.file_size <= 16 * 1024 * 1024
                    for f in archive.infolist()) and sum(f.file_size for f in archive.infolist()) <= MAX_ZIP,
                "bad archive format or size")
        return {name: archive.read(name) for name in names}


def check_elf(path, image, address):
    data = path.read_bytes()
    require(data[:6] == b"\x7fELF\x01\x01" and unpack_from("<HH", data, 16) == (2, 40),
            "expected executable ARM ELF")
    offset, = unpack_from("<I", data, 28)
    stride, count = unpack_from("<HH", data, 42)
    require(stride == 32 and 0 < count <= 128, "invalid ELF program headers")
    segments = []
    for n in range(count):
        kind, _, _, physical, size = unpack_from("<5I", data, offset + n * stride)
        if kind == 1 and size:
            require(address <= physical < physical + size <= address + len(image), "unexpected ELF load range")
            segments.append(physical)
    require(segments and min(segments) == address, "wrong ELF base")
    linked = path.with_suffix(".linked")
    subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", path, linked], check=True, timeout=15)
    require(linked.read_bytes() == image, f"{path.name}: BIN differs from ELF")


def check_image(board, role, item, files, tmp, commit, fw):
    target = MATRIX[board]
    _, loader, model, _, _, _ = TARGETS[target]
    app = role == "app"
    address = APP if app else BOOT
    expected_id = board.replace("-", "_") if app and target != "imu" else loader
    require((item["role"], item["base"], item["id"], item["commit"]) ==
            (role, address, expected_id, commit), f"{board}: unexpected role, address, identity or commit")
    for ext in ("bin", "elf"):
        name = f"{board}-{role}.{ext}"
        data = files[name]
        require(item[ext] == {"file": name, "bytes": len(data), "sha256": digest(data)},
                f"{name}: file or hash mismatch")
        (tmp / name).write_bytes(data)
    path = tmp / item["bin"]["file"]
    image = files[path.name]
    c5 = target == "c5"
    limit = (128 if c5 else 384) if app else (64 if c5 else 128)
    require(64 <= len(image) <= limit * 1024, f"{board}: invalid image size")
    stack, reset = unpack_from("<II", image)
    require(stack % 8 == 0 and 0x20000000 < stack <= (0x20010000 if c5 else 0x200a0000)
            and reset & 1 and address < reset < address + len(image), f"{board}: bad vector")
    check_elf(path.with_suffix(".elf"), image, address)
    if not app:
        require(image.count(loader.encode() + b"\0") == 1, f"{board}: invalid bootloader ID")
        return None
    report = cli("flash", "--dry-run", "--board", board, "--app", path,
                 "--sha256", item["bin"]["sha256"], "--id", "1")
    result = report["evidence"]["image"]
    require(report["result"]["dryRun"] and result["identity"]["modelNumber"] == model
            and result["identity"]["firmwareVersion"] == fw
            and result["identity"]["boardId"] == expected_id, "bad application identity")
    if target != "imu":
        return None
    manifest = result["imu"]
    base = manifest["offset"]
    require(not manifest["flags"] & 8, "dirty IMU build")
    return {"flags": manifest["flags"], "git_revision": image[base+48:base+64].rstrip(b"\0").decode("ascii"),
            "sensor_to_body_qualification": manifest["sensorToBodyQualification"],
            "qualification_marking": image[base+168:base+224].rstrip(b"\0").decode("ascii")}


def verify_bundle(path, sha256, tmp):
    files = read_zip(path, sha256)
    doc = json.loads(files["manifest.json"], object_pairs_hook=distinct)
    commit = doc["commit"]
    require(doc["kind"] == "provisioning-candidate" and doc["schema"] == 1
            and doc["hardware"] == "unverified" and re.fullmatch("[0-9a-f]{40}", commit)
            and doc["compiler"] and set(doc["boards"]) == MATRIX.keys()
            and doc["verification"] == dict.fromkeys(["host_tests", "image_matrix", "simulated_transfer"], "pass"),
            "invalid provisioning manifest")
    require(doc["notices"] == {name: digest(files[name]) for name in ("LICENSE", "THIRD_PARTY_NOTICES.txt")},
            "notice hash mismatch")
    runtime = doc["runtime"]
    objcopy = subprocess.check_output(["arm-none-eabi-objcopy", "--version"], text=True).splitlines()[0]
    require(runtime == {"cli": VERSION, "pyocd": "0.44.1", "packs": pack_hashes(), "objcopy": objcopy},
            "provisioning runtime mismatch")
    cli("version")
    for board, info in doc["boards"].items():
        role = MATRIX[board]
        require((info["product"], info["revision"], info["model"]) ==
                (*board.split("-"), TARGETS[role][2])
                and type(info["fw"]) is int and 1 <= info["fw"] <= 255
                and set(info["images"]) == {"bootloader", "app"}, f"{board}: product or firmware mismatch")
        for kind, item in info["images"].items():
            imu = check_image(board, kind, item, files, tmp, commit, info["fw"])
            if kind == "app":
                require(imu == info["imu_manifest"] and (not imu or imu["git_revision"] == commit[:12]),
                        f"{board}: wrong IMU build or qualification")
    return doc
