"""Verify the default matrix without hardware or a pre-existing firmware archive."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
from struct import pack, unpack_from
from tempfile import TemporaryDirectory
from xml.etree import ElementTree
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
APP = 0x08020000
BOOT = 0x08000000
LOADER_IDS = {"k1_hat_h5": "k1_hat_h5", "k1_hat_c5": "k1_hat_c5", "cyclo_imu_h5": "k1_imu_rev07"}

# These objects hold optional measurement state. Ordinary error and traffic
# counters remain in the application and are deliberately excluded here.
PROFILE_SYMBOLS = {
    "k1_hat_h5": {"bridge_timing_trace_active"},
    "k1_hat_c5": {"g_c5_dxl_rx_bytes", "g_c5_dxl_ping_requests"},
    "cyclo_imu_h5": {"fifo_gap_active", "dxl_direct_snapshot_profile_timing"},
}


def require(ok, message):
    if not ok:
        raise SystemExit(message)


def check_linked_bytes(path, image):
    elf = path.with_suffix(".elf")
    with TemporaryDirectory() as tmp:
        linked = Path(tmp) / "linked.bin"
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", elf, linked], check=True)
        require(linked.read_bytes() == image, f"{path}: bytes differ from {elf}")


def check_application(product, path, image, *, profiling=False):
    """Check the linked state and the exact bytes intended for transfer."""
    check_linked_bytes(path, image)
    elf = path.with_suffix(".elf")
    output = subprocess.check_output(["arm-none-eabi-nm", "--defined-only", elf], text=True)
    # LTO may add a private suffix to a symbol.
    symbols = {line.split()[-1].partition(".")[0] for line in output.splitlines() if line.strip()}
    require("Reset_Handler" in symbols, f"{elf}: missing application symbols")
    if product == "k1_hat_c5":
        # STM32C532 LPDMA1 channel 0 is external IRQ 23. A weak alias would
        # route the very first wrap to Default_Handler.
        handler = "LPDMA1_CH0_IRQHandler"
        strong = [int(parts[0], 16) for line in output.splitlines()
                  if len(parts := line.split()) == 3 and parts[1:] == ["T", handler]]
        vector, = unpack_from("<I", image, (16 + 23) * 4)
        require(len(strong) == 1 and vector == (strong[0] | 1),
                f"{elf}: missing or misrouted C5 DXL RX interrupt")
    markers = PROFILE_SYMBOLS[product]
    found = markers & symbols
    expected = markers if profiling else set()
    require(found == expected, f"{elf}: unexpected profiling state for {sorted(found ^ expected)}")


def image_path(root, product, rev, role, *, make_env=None):
    folder = root / "products" / product / role
    if product in ("cyclo_imu_h5", "k1_hat_h5"):
        target = "print-app-bin" if role == "app" else "print-boot-bin"
        args = ["make", "--no-print-directory", "-s", target]
        if product == "k1_hat_h5":
            args.append(f"REV={rev}")
        path = folder / subprocess.check_output(args, cwd=folder, text=True, env=make_env).strip()
    else:
        path, = (folder / "build" / rev).glob("*.bin")
    return path


def load(root, product, rev, role, *, make_env=None):
    path = image_path(root, product, rev, role, make_env=make_env)
    image = path.read_bytes()
    if role == "app":
        check_application(product, path, image)
    else:
        check_linked_bytes(path, image)
        loader_id = LOADER_IDS[product].encode("ascii") + b"\0"
        require(image.count(loader_id) == 1, f"{path}: missing or ambiguous loader ID")
    c5 = product.endswith("c5")
    if c5:
        # The CMSIS startup object is shared with the vendor package. Verify
        # the linker hook in each image so a missing --wrap cannot pass CI.
        reset = subprocess.check_output(
            ["arm-none-eabi-objdump", "--disassemble=Reset_Handler", path.with_suffix(".elf")],
            text=True)
        require("<__wrap_SystemInit>" in reset, f"{path}: missing early PB15 hold")
    start, limit = (APP, 128 if c5 else 384) if role == "app" else (BOOT, 64 if c5 else 128)
    require(8 <= len(image) <= limit * 1024, f"{path}: invalid image size")
    stack, entry = unpack_from("<II", image)
    require(stack % 8 == 0 and 0x20000000 < stack <= (0x20010000 if c5 else 0x200A0000),
            f"{path}: unexpected stack pointer")
    require(entry & 1 and start <= (entry & ~1) < start + len(image),
            f"{path}: invalid Thumb reset vector")
    print(f"{sha256(image).hexdigest()}  {path.relative_to(root)} ({len(image)} bytes)")
    return image


# Expected application metadata, separate from the boot protocol and CT schema.
APPLICATIONS = {
    # product        image name   model  KiB
    "k1_hat_h5": ("k1_hat_h5", 210, 384),
    "k1_hat_c5": ("k1_hat_c5", 213, 128),
    "cyclo_imu_h5": ("k1_imu", 6040, 384),
}


HAT_REVISIONS = ("rev05", "rev07")
IMU_REVISION = "rev07"

VERSION_HEADERS = {
    "k1_hat_h5": ("Core/Inc/hub_settings.h", "FW_VER"),
    "k1_hat_c5": ("App/Inc/dxl/k1_dxl_ct.h", "K1_FIRMWARE_VERSION"),
    "cyclo_imu_h5": ("App/Inc/control_table/icm_dxl_ct.h", "ICM_FIRMWARE_VERSION"),
}


def firmware_version(product, root=ROOT):
    header, macro = VERSION_HEADERS[product]
    path = root / "products" / product / "app" / header
    values = re.findall(rf"^[ \t]*#define[ \t]+{macro}\b(.*)$", path.read_text(), re.M)
    require(len(values) == 1, f"{path}: expected one definition of {macro}")
    match = re.fullmatch(r"([1-9][0-9]{0,2})[uU]?", values[0].strip())
    require(match and int(match[1]) <= 255, f"{path}: expected {macro} in 1..255")
    return int(match[1])


def check_identity(product, rev, image, root=ROOT):
    prefix, model, size = APPLICATIONS[product]
    version = firmware_version(product, root)
    header = pack("<IHHII", 0x43594249, 1, 64, APP, size * 1024)
    require(image.count(header) == 1, f"{product}: missing or ambiguous identity")
    pos = image.index(header)
    expected = pack("<HH32s", version, model, f"{prefix}_{rev}".encode())
    require(image[pos+16:pos+52] == expected, f"{product}: wrong image identity for {rev}")
    return pos


def check_hat(root, product, *, make_env=None):
    apps = {}
    normalized = []
    boots = []
    for rev in HAT_REVISIONS:
        boots.append(load(root, product, rev, "bootloader", make_env=make_env))
        app = load(root, product, rev, "app", make_env=make_env)
        pos = check_identity(product, rev, app, root)
        apps[f"{product}-{rev}"] = app
        normalized.append(app[:pos+20] + app[pos+52:])
    require(boots[0] == boots[1], f"{product}: bootloaders diverged")
    if product == "k1_hat_h5":
        require(normalized[0] == normalized[1], "H5 changed outside the PCB identifier")
    else:
        require(normalized[0] != normalized[1], "C5 board profiles unexpectedly identical")
    return apps


def check_model(root, product):
    _, model, _ = APPLICATIONS[product]
    version = firmware_version(product, root)
    device = ElementTree.parse(root / "models" / f"{product}.xml").getroot()
    require(device.get("ModelNumber") == str(model) and
            1 <= int(device.get("MinimumFirmwareVersion", "0")) <= version <= 255,
            f"{product}: wrong XML identity")
    fields = {0: (2, model), 6: (1, version)}
    if product == "k1_hat_c5":
        fields[1602] = (2, 33)
        for offset, value in enumerate((1, 1, 0, 0, 1, 0)):
            fields[1856 + offset] = (1, value)
        for channel in range(16):
            fields[1764 + channel * 2] = (2, 1500)
    for address, (length, value) in fields.items():
        item = device.find(f".//Item[@Address='{address}']")
        require(item is not None and item.get("Init") == str(value) and
                item.get("Length") == str(length) and item.get("RW") == "1",
                f"{product}: wrong read-only XML field at address {address}")


def imu_manifest(imu):
    header = pack("<IHH", 0x494D554D, 1, 432)
    require(imu.count(header) == 1, "missing or ambiguous IMU manifest")
    offset = imu.index(header)
    require(offset + 432 <= len(imu), "truncated IMU manifest")
    require(unpack_from("<H", imu, offset + 10)[0] == 7 and
            unpack_from("<I", imu, offset + 20)[0] == 1000 and
            unpack_from("<H", imu, offset + 26)[0] == 1 and
            imu[offset+88:offset+112].rstrip(b"\0") == b"BSS10_A01_E001_REV07",
            "wrong IMU revision, schema or output rate")
    return {
        "flags": unpack_from("<H", imu, offset + 12)[0],
        "git_revision": imu[offset+48:offset+64].rstrip(b"\0").decode("ascii"),
        "sensor_to_body_qualification": imu[offset+144:offset+168].rstrip(b"\0").decode("ascii"),
        "qualification_marking": imu[offset+168:offset+224].rstrip(b"\0").decode("ascii"),
    }


def check_matrix(root=ROOT, *, make_env=None):
    """Return exactly the application bytes checked against their linked ELFs."""
    for product in APPLICATIONS:
        check_model(root, product)
    apps = check_hat(root, "k1_hat_h5", make_env=make_env)
    apps.update(check_hat(root, "k1_hat_c5", make_env=make_env))
    load(root, "cyclo_imu_h5", IMU_REVISION, "bootloader", make_env=make_env)
    imu = load(root, "cyclo_imu_h5", IMU_REVISION, "app", make_env=make_env)
    check_identity("cyclo_imu_h5", IMU_REVISION, imu, root)
    meta = imu_manifest(imu)
    require(meta["qualification_marking"] == "PRODUCTION" and not meta["flags"] & (1 << 6),
            "expected production IMU metadata")
    apps[f"cyclo_imu_h5-{IMU_REVISION}"] = imu
    return apps


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--profiles", type=Path, nargs=3, metavar=("HAT_H5", "HAT_C5", "IMU_H5"),
                        help="verify the three instrumented app binaries instead of the product matrix")
    args = parser.parse_args()
    if args.profiles:
        for product, path in zip(PROFILE_SYMBOLS, args.profiles, strict=True):
            image = path.read_bytes()
            check_application(product, path, image, profiling=True)
            check_identity(product, IMU_REVISION if product == "cyclo_imu_h5" else HAT_REVISIONS[0], image)
            if product == "cyclo_imu_h5":
                meta = imu_manifest(image)
                require(meta["qualification_marking"] == "PROFILE" and meta["flags"] & (1 << 6),
                        "instrumented IMU image must require explicit characterization opt-in")
            print(f"{product} profiling markers verified")
    else:
        check_matrix()
