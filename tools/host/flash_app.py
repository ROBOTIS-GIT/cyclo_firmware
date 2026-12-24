# SPDX-License-Identifier: Apache-2.0
"""Run the same validated application update with local builds or supplied files."""
from pathlib import Path
import os
import subprocess
import sys

from commands import Arguments, CLI, ROOT, cli, digest


def local_image(product, rev, no_build):
    folder = ROOT / "products" / product / "app"
    if not folder.is_dir():
        raise ValueError("pass --app and --sha256 in the device image")
    if not no_build:
        subprocess.run(["make", f"BOARD={product}-{rev}", "app"], cwd=ROOT, check=True, stdout=sys.stderr)
    if product == "k1_hat_c5":
        path, = (folder / "build" / rev).glob("*.bin")
        return path
    name = subprocess.check_output(["make", "-s", "--no-print-directory", f"REV={rev}", "print-app-bin"],
                                   text=True, cwd=folder).strip()
    return folder / name


def main(product):
    c5 = product == "k1_hat_c5"
    imu = product == "cyclo_imu_h5"
    p = Arguments(description="Check a single application offline. Only --execute updates and restarts the board.")
    if not imu:
        p.add_argument("--board-revision", type=str.lower, required=True, choices=["rev05", "rev07"],
                       help="check the physical PCB marking before selecting")
    else:
        p.add_argument("--board-profile", type=str.lower, choices=["rev07"], default="rev07")
    p.add_argument("--id", *(["--c5-id"] if c5 else []), required=True, help="current unicast ID")
    if c5:
        p.add_argument("--hat", "--host", help="H5 IPv4 address (management UDP 5008, C5 5006)")
        p.add_argument("--h5-id")
        p.add_argument("--h5-uid", help="12-byte UID in control-table byte order (lowercase hex)")
    else:
        p.add_argument("--port", *([] if imu else ["--h5-vcp", "--vcp"]),
                       help="U2D2 port" if imu else "H5 control port")
        p.add_argument("--no-reboot", action="store_true", help="verify and leave the loader active")
        p.add_argument("--usb-serial")
        p.add_argument("--baud", help="application baud in bps")
        p.add_argument("--rate", help="loader transfer rate index (default 2)")
    if imu:
        p.add_argument("--allow-characterization", action="store_true", help="accept an IMU profile, experiment or older characterization build")
    image = p.add_mutually_exclusive_group()
    image.add_argument("--app", "--bin", type=Path, help="use this binary instead of a local build")
    image.add_argument("--no-build", action="store_true", help="reuse the selected local build")
    p.add_argument("--sha256", help="trusted image digest, required for external files and execution")
    p.add_argument("--no-enter", action="store_true", help="loader already active at 115200 bps")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", "--no-flash", action="store_true", help="file checks only (default)")
    mode.add_argument("--execute", action="store_true", help="write the application, restart and check identity")
    p.add_argument("--timeout", help="read timeout in ms")
    p.add_argument("--json", action="store_true")
    a = p.parse_args(sys.argv[2:])
    rev = "rev07" if imu else a.board_revision
    if (a.execute or a.app) and not a.sha256:
        p.error("use a trusted --sha256 for supplied binaries and all writes")
    if a.execute and (not a.hat if c5 else not a.port):
        p.error("select --hat" if c5 else "select --port")
    if c5 and a.execute and not a.h5_uid:
        p.error("use the H5 status UID for --h5-uid")
    cli("version")
    app = a.app or local_image(product, rev, a.no_build)
    sha = a.sha256 or digest(app.read_bytes())
    args = ["flash", "--board", f"{product}-{rev}", "--id", a.id, "--app", str(app),
            "--sha256", sha, "--execute" if a.execute else "--dry-run"]
    if c5 or not a.no_reboot:
        args.append("--run")
    if not a.no_enter:
        args.append("--from-app")
    for key in ("port", "usb_serial", "baud", "rate", "hat", "h5_id", "h5_uid", "timeout"):
        value = getattr(a, key, None)
        if value is not None:
            args.extend(["--" + key.replace("_", "-"), value])
    if imu and a.allow_characterization:
        args.append("--allow-characterization")
    if a.json:
        args.append("--json")
    os.execvp(CLI[0], [*CLI, *args])


if __name__ == "__main__":
    try:
        main(sys.argv[1])
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f"Application check failed: {exc}")
