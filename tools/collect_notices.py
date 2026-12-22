#!/usr/bin/env python3
"""Collect redistribution notices for the firmware matrix without building images."""

from collections import defaultdict
from pathlib import Path
import re
import shutil

ROOT = Path(__file__).resolve().parents[1]
ETHERNET = "products/k1_hat_h5/app/Ethernet"
C5_HAL = "mx_stm32c5xx_hal_drivers_license.md"
DOCUMENTS = (
    "THIRD_PARTY.md",
    "LICENSE",
    "third_party/stm32c5/arch/cmsis/LICENSE.md",
    "third_party/stm32c5/stm32c5xx_dfp/LICENSE.md",
    "third_party/stm32c5/stm32c5xx_drivers/LICENSE.md",
    "third_party/stm32h5/CMSIS/LICENSE.txt",
    "third_party/stm32h5/CMSIS/Device/ST/STM32H5xx/LICENSE.md",
    "third_party/stm32h5/CMSIS/Device/ST/STM32H5xx/LICENSE.txt",
    "third_party/stm32h5/STM32H5xx_HAL_Driver/LICENSE.md",
    "third_party/stm32h5/STM32H5xx_HAL_Driver/LICENSE.txt",
    "products/cyclo_imu_h5/platform/vendor/LICENSE.md",
    "products/cyclo_imu_h5/platform/vendor/README.md",
    "products/k1_hat_h5/common/USB/README.md",
    "products/k1_hat_h5/common/USB/LICENSE.stm32-mw-usb-device.md",
    f"{ETHERNET}/LICENSE.ioLibrary_Driver.txt",
    "libs/imu_vqf/LICENSE",
    "libs/imu_vqf/NOTICE.md",
)


def read(path: Path) -> bytes:
    data = path.read_bytes()
    if not data.strip():
        raise ValueError(f"Empty notice in {path}")
    return data


def wiznet_notice(path: Path) -> bytes:
    # The source files carry redistribution terms in addition to license.txt.
    match = re.search(
        rb"^//! Copyright \(c\) +\d{4}, WIZnet .*?^//! THE POSSIBILITY OF SUCH DAMAGE\.",
        read(path), re.MULTILINE | re.DOTALL,
    )
    if not match or b"Redistributions in binary form" not in match[0]:
        raise ValueError(f"Review the WIZnet notice in {path}")
    return re.sub(rb"^//! ?", b"", match[0], flags=re.MULTILINE)


def source_credits() -> bytes:
    # Some component licenses list only a subset of the source copyright years.
    credits = set()
    for pattern in (
        "third_party/**/*.[ch]", "platform/stm32h5/**/*.[chs]",
        "products/*/*/Core/**/*.[chs]", "products/*/*/*.ld", "products/*/*/linker/*.ld",
        "products/k1_hat_c5/app/generated/**/*.[ch]", "products/k1_hat_c5/boards/**/*.[ch]",
        "products/cyclo_imu_h5/platform/**/*.[ch]",
    ):
        for path in ROOT.glob(pattern):
            for line in path.read_bytes().splitlines():
                text = line.strip(b" /*\t")
                if text.startswith(b"Copyright (c)"):
                    credits.add(text)
    if not credits:
        raise ValueError("No STM32 or CMSIS source credits found")
    return b"\n".join(sorted(credits))


def collect(toolchain: Path) -> bytes:
    # Preserve the original texts. Identical copies share one section.
    sections = defaultdict(list)
    for name in DOCUMENTS:
        sections[read(ROOT / name)].append(name)
    sections[source_credits()].append("STM32 and CMSIS source file credits")
    generated = [
        f"products/k1_hat_c5/{directory}/{C5_HAL}"
        for directory in ("app/generated/hal", "boards/rev05", "boards/rev07")
    ]
    texts = {read(ROOT / name) for name in generated}
    if len(texts) != 1:
        raise ValueError("C5 generated HAL notices differ")
    sections[texts.pop()].extend(generated)

    for base in ("W5300/w5300", "socket", "wizchip_conf", "Internet/DHCP/dhcp"):
        for suffix in ("c", "h"):
            name = f"{ETHERNET}/{base}.{suffix}"
            sections[wiznet_notice(ROOT / name)].append(name)

    licenses = read(toolchain)
    if b"GCC RUNTIME LIBRARY EXCEPTION" not in licenses or b"NEWLIB" not in licenses:
        raise ValueError(f"Expected the Arm GNU Toolchain license file in {toolchain}")
    sections[licenses].append("Arm GNU Toolchain license.txt (full distribution)")

    parts = [b"Cyclo Firmware distribution notices"]
    for body, sources in sections.items():
        parts.append(b"=" * 72 + b"\n" + "\n".join(sources).encode() + b"\n\n" + body)
    return b"\n\n".join(parts) + b"\n"


if __name__ == "__main__":
    compiler = shutil.which("arm-none-eabi-gcc")
    if not compiler:
        raise SystemExit("Put the Arm GNU Toolchain used to build the images on PATH.")
    content = collect(Path(compiler).resolve().parents[1] / "license.txt")
    output = ROOT / "out/THIRD_PARTY_NOTICES.txt"
    output.parent.mkdir(exist_ok=True)
    output.write_bytes(content)
    print(output.relative_to(ROOT))
