# SPDX-License-Identifier: Apache-2.0
"""The only ST-LINK programming path. No unlock, sector fallback or erase retry."""
from contextlib import contextmanager, ExitStack
import os
from pathlib import Path
import struct

from bundle import APP, BOOT, H5_EEPROM, TARGETS, h5_metadata, pack_hashes
from commands import digest, require


def find_probes(probes, serials):
    chosen = {}
    for role, serial in serials.items():
        matches = [p for p in probes if p.unique_id and p.unique_id.upper() == serial.upper()]
        require(serial and len(matches) == 1, f"{role}: expected one ST-LINK with the exact serial")
        chosen[role] = matches[0]
    require(len({p.unique_id.upper() for p in chosen.values()}) == len(chosen),
            "use two different HAT probes")
    return chosen


def debug_session(probe, role, packs):
    from pyocd.core.session import Session
    return Session(probe, auto_open=False, options={
        "target_override": TARGETS[role][3], "pack": packs, "connect_mode": "attach",
        "auto_unlock": False, "resume_on_disconnect": False, "frequency": 1000000,
        "cache.enable_memory": False, "cache.enable_register": False,
        "cache.read_code_from_elf": False, "pack.debug_sequences.enable": False,
        "no_config": True, "user_script": os.devnull,
    })


@contextmanager
def attach(serials, pack_dir):
    import pyocd
    from pyocd.probe.stlink_probe import StlinkProbe

    require(pyocd.__version__ == "0.44.1", "use pyOCD 0.44.1 from the Cyclo device image")
    packs = []
    for name, expected in pack_hashes().items():
        path = Path(pack_dir).resolve() / name
        require(digest(path.read_bytes()) == expected, f"{name}: device pack mismatch")
        packs.append(str(path))
    probes = find_probes(StlinkProbe.get_all_connected_probes(), serials)
    with ExitStack() as stack:
        targets = {}
        for role, probe in probes.items():
            session = stack.enter_context(debug_session(probe, role, packs))
            session.open()
            targets[role] = session.target
        yield targets


def read(target, base, length):
    result = bytearray()
    for offset in range(0, length, 4096):
        n = min(4096, length - offset)
        part = target.read_memory_block8(base + offset, n)
        require(len(part) == n, f"short SWD read at {base + offset:#x}")
        result.extend(part)
    return bytes(result)


def inspect_target(role, target):
    """Attach/read only. Do not assume that a previous loader or ID is current."""
    _, _, _, chip, device_id, kib = TARGETS[role]
    measured = target.read32(0x44024000) & 0xfff, target.read16(0x08fff80c)
    require(measured == (device_id, kib), f"{role}: wrong MCU or flash size, check ST-LINK assignments")
    uid = struct.pack("<III", *(target.read32(0x08fff800 + n) for n in (0, 4, 8)))
    require(uid not in (bytes(12), b"\xff" * 12), f"{role}: invalid device UID")
    region = target.memory_map.get_region_for_address(BOOT)
    require(region and region.is_flash and region.start == BOOT and region.length == kib * 1024
            and region.flash and region.flash.is_erase_all_supported, f"{role}: full user flash erase unavailable")
    page = region.flash.get_page_info(BOOT)
    require(page and page.base_addr == BOOT and page.size == (8192 if role == "c5" else 1024),
            f"{role}: unexpected pack page size")
    if role != "c5":
        boot = read(target, BOOT, APP - BOOT)
        conflict = b"k1_imu" if role == "h5" else b"k1_hat_h5"
        require(conflict not in boot, f"{role}: opposite H5 product detected on the selected probe")
    return {"target": chip, "uid": uid.hex(), "device_id": device_id, "flash_kib": kib, "page": page.size}


def inspect_all(targets):
    result = {role: inspect_target(role, target) for role, target in targets.items()}
    require(len({p["uid"] for p in result.values()}) == len(result), "ambiguous physical targets")
    return result


def verify_bytes(target, addr, expected):
    require(read(target, addr, len(expected)) == expected, f"SWD byte comparison failed at {addr:#x}")


def install(role, target, expected, loader, app, fw, progress):
    """One destructive attempt. Verify all erased bytes before the first program operation."""
    require(inspect_target(role, target) == expected, f"{role}: target changed before erase")
    target.reset_and_halt()
    require(inspect_target(role, target) == expected, f"{role}: target changed on halt")
    flash = target.memory_map.get_region_for_address(BOOT).flash
    data = [(BOOT, loader)]
    if role == "h5":
        data.extend([(APP, app), (H5_EEPROM, h5_metadata(app, fw))])
    try:
        progress("erase", role)
        flash.init(flash.Operation.ERASE)
        flash.erase_all()
        flash.uninit()
        progress("blank-check", role)
        verify_bytes(target, BOOT, b"\xff" * (expected["flash_kib"] * 1024))
        progress("program", role)
        flash.init(flash.Operation.PROGRAM)
        page = expected["page"]
        for base, image in data:
            # Both pinned algorithms accept 16-byte rows. Leave unused EEPROM
            # rows untouched, including their ECC, for subsequent appends.
            raw = image + b"\xff" * (-len(image) % 16)
            for start in range(0, len(raw), page):
                flash.program_page(base + start, list(raw[start:start + page]))
        flash.uninit()
    finally:
        flash.cleanup()
    progress("compare", role)
    for base, image in data:
        verify_bytes(target, base, image)
    if role == "c5":
        # STM32C532 main-flash EMPTY latch, also cleared by the C5 loader.
        acr = 0x40022000
        target.write32(acr, target.read32(acr) & ~(1 << 16))
        require(not target.read32(acr) & (1 << 16), "C5 FLASH_ACR EMPTY latch is still set")
    progress("reset", role)
    target.reset()
