# SPDX-License-Identifier: Apache-2.0
"""Provision one isolated K1 fixture. Never auto-select a probe or retry an erase."""
import json
import os
from pathlib import Path
import re
import signal
import socket
import sys
from tempfile import TemporaryDirectory
import time

from bundle import APP, BOOT, TARGETS, verify_bundle
from commands import Arguments, VERSION, cli, digest, require
import swd

HAT = "192.168.200.200"
K1_IDS = {"h5": 200, "c5": 201, "imu": 202}


def arguments(kind, argv):
    p = Arguments(description=__doc__, epilog="Execution destroys ALL user flash including factory records, "
                  "settings and calibration. Use one disconnected bench fixture. No automatic retry or backup.")
    p.add_argument("--bundle", required=True, type=Path)
    p.add_argument("--sha256", required=True, help="independently trusted digest of the provisioning ZIP")
    p.add_argument("--fixture", help="confirm physical marking and wiring: hat-rev05, hat-rev07 or imu-rev07")
    p.add_argument("--pack-dir", default=os.environ.get("PYOCD_PROJECT_DIR", "/opt/cyclo/packs"))
    p.add_argument("--keep-default-ids", "--skip-board-ids", action="store_true", help="leave devices at ID 1 instead of 200/201/202")
    p.add_argument("--json", action="store_true")
    modes = p.add_mutually_exclusive_group()
    modes.add_argument("--dry-run", "--check", "--check-only", action="store_true", help="offline file and plan checks (default)")
    modes.add_argument("--preflight", action="store_true", help="read the selected SWD identities and print a plan digest")
    modes.add_argument("--execute", action="store_true", help="full erase and install after preflight")
    p.add_argument("--confirm-erase", help="digest printed by --preflight for this exact fixture and image set")
    if kind == "hat":
        p.add_argument("--board-revision", type=str.lower, choices=("rev05", "rev07"), required=True)
        p.add_argument("--c5-stlink", help="exact C5 ST-LINK serial")
        p.add_argument("--h5-stlink", help="exact H5 ST-LINK serial")
    else:
        p.set_defaults(board_revision="rev07")
        p.add_argument("--stlink", help="exact IMU ST-LINK serial")
        p.add_argument("--port", help="U2D2 TTY")
        p.add_argument("--usb-serial", help="exact U2D2 serial from list-ports")
        p.add_argument("--allow-characterization", action="store_true", help="accept unqualified IMU bench image")
    a = p.parse_args(argv)
    a.kind = kind
    a.serials = {"c5": a.c5_stlink, "h5": a.h5_stlink} if kind == "hat" else {"imu": a.stlink}
    fixture = f"{kind}-{a.board_revision}"
    if (a.fixture or a.preflight or a.execute) and a.fixture != fixture:
        p.error(f"check the actual PCB and fixture, expected --fixture {fixture}")
    if a.execute != (a.confirm_erase is not None) or (a.execute and not re.fullmatch("[0-9a-f]{64}", a.confirm_erase)):
        p.error("use --execute with the matching --confirm-erase SHA-256 from --preflight")
    if any(a.serials.values()) or a.preflight or a.execute:
        if not all(s and re.fullmatch("[a-zA-Z0-9-]+", s) for s in a.serials.values()):
            p.error("select each ST-LINK by its complete serial")
        a.serials = {role: serial.upper() for role, serial in a.serials.items()}
        if len(set(a.serials.values())) != len(a.serials):
            p.error("C5 and H5 need different ST-LINK probes")
    if kind == "imu" and (a.preflight or a.execute) and not (a.port and a.usb_serial and a.allow_characterization):
        p.error("supply --port, --usb-serial and --allow-characterization for the IMU bench fixture")
    return a


def endpoint(a):
    if a.kind == "imu":
        path = str(Path(a.port).resolve(strict=True))
        ports = [p for p in cli("list-ports")["result"] if p.get("serialNumber") == a.usb_serial]
        require(len(ports) == 1 and ports[0]["path"] == path and path.startswith("/dev/ttyUSB")
                and os.access(path, os.R_OK | os.W_OK), "expected one accessible U2D2 at the selected port and serial")
        return {"port": path, "serial": a.usb_serial}
    # Query the local route only. No packet, H5 management write or socket protocol change.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.connect((HAT, 5008))
        return {"host": HAT, "source": udp.getsockname()[0], "management": 5008, "c5": 5006}


def make_plan(a, doc):
    devices = {}
    for role, probe in a.serials.items():
        board = TARGETS[role][0] + "-" + a.board_revision
        info = doc["boards"][board]
        devices[role] = {"probe": probe, "board": board, "id": 1 if a.keep_default_ids else K1_IDS[role],
                         "method": {"imu": "SWD + U2D2", "h5": "SWD + boot metadata", "c5": "SWD + H5 Ethernet"}[role],
                         "firmware": info}
    return {"fixture": f"{a.kind}-{a.board_revision}", "bundle": a.sha256, "commit": doc["commit"],
            "erase": "all user flash including factory, EEPROM and calibration", "backup": False,
            "hardware": doc["hardware"], "devices": devices, "runtime": doc["runtime"]}


def token(plan):
    return digest(json.dumps(plan, sort_keys=True, separators=(",", ":")).encode())


def link_options(plan, role, ident):
    target = ["--board", plan["devices"][role]["board"], "--id", str(ident)]
    if role == "imu":
        return target + ["--port", plan["endpoint"]["port"], "--usb-serial", plan["endpoint"]["serial"]]
    return target + ["--udp", HAT + (":5008" if role == "h5" else ":5006")]


def status(plan, role, ident, wait=False):
    opts = link_options(plan, role, ident)
    end = time.monotonic() + (20 if wait else 0)
    while True:
        try:
            result = cli("status", *opts)["result"]
            break
        except ValueError as e:
            if time.monotonic() >= end or not any(reason in str(e) for reason in
                                                 ("packet timeout", "ECONNREFUSED", "EHOSTUNREACH")):
                raise
            time.sleep(.25)
    identity = result["identity"]
    require((identity["id"], identity["baudIndex"], identity["modelNumber"], identity["firmwareVersion"])
            == (ident, 8, TARGETS[role][2], 1), f"{role}: unexpected post-install identity")
    if role != "c5":
        require(result.get("uid") == plan["targets"][role]["uid"], f"{role}: application and SWD UIDs differ")
    return result


def empty_imu(plan, ident):
    opts = link_options(plan, "imu", ident)

    def read(addr, size):
        result = cli("dxl-read", *opts, "--address", addr, "--length", size)["result"]
        data = bytes(result["bytes"])
        require(len(data) == size, "short IMU control-table read")
        return data

    fields = bytes(12) + read(12, 36)
    require(fields[28:40].hex() == plan["targets"]["imu"]["uid"], "different IMU during calibration check")
    require(fields[12] == 1 and fields[13] == fields[15] == fields[26] == fields[27] == 0
            and not any(fields[44:48]), "IMU backup, calibration or pending command found")
    sample = bytes(124) + read(124, 196)
    require(sample[130] == sample[233] == sample[234] == 0 and not any(sample[237:239])
            and sample[239] <= 1 and sample[315] <= 1, "gyro or six-face calibration not empty")
    require(sample[188] == sample[189] == sample[193] == sample[317] == sample[319] == 0
            and sample[192] == sample[316] == 1, "unexpected Level calibration or reboot state")
    trim = read(576, 5)
    require(trim[0] == 1 and trim[1] == trim[3] == trim[4] == 0, "manual trim active or pending")
    return {"gyro": "empty", "sixFace": "empty", "level": "empty", "backup": "empty",
            "manualTrim": "inactive", "sourceFlags": 0}


def transfer(plan, tmp, role):
    device = plan["devices"][role]
    image = device["firmware"]["images"]["app"]["bin"]
    args = ["--board", device["board"], "--id", "1", "--app", tmp / image["file"], "--sha256", image["sha256"]]
    if role == "imu":
        args.extend(["--port", plan["endpoint"]["port"], "--usb-serial", plan["endpoint"]["serial"],
                     "--allow-characterization"])
    else:
        args.extend(["--hat", HAT, "--h5-id", "1", "--h5-uid", plan["targets"]["h5"]["uid"]])
    # The CLI bounds each operation and restores the route in finally. Do not kill it mid-restore.
    report = cli("flash", *args, "--expect-empty", "--run", "--execute", timeout=None)["evidence"]
    require(not report["loader"]["appValid"] and report["installed"]["appValid"], "expected a fresh loader")
    if role == "c5":
        require(report["restored"] and report["saved"]["protocol"] == 1, "check H5 route restoration")
    else:
        require(report["reconnected"]["uid"] == plan["targets"][role]["uid"], "U2D2 reached a different IMU")
    return report


def program(a, tmp, plan, result):
    def progress(stage, role):
        result["stage"] = stage
        result["active"] = role
        print(f"{role}: {stage}", file=sys.stderr, flush=True)

    def image(role, kind):
        desc = plan["devices"][role]["firmware"]["images"][kind]["bin"]
        data = (tmp / desc["file"]).read_bytes()
        require(digest(data) == desc["sha256"], "staged image changed")
        return data

    result["stage"] = "preflight"
    plan["endpoint"] = endpoint(a)
    with swd.attach(a.serials, a.pack_dir) as targets:
        plan["targets"] = swd.inspect_all(targets)
        if not a.execute:
            result["confirmErase"] = token(plan)
            return
        require(token(plan) == a.confirm_erase, "preflight digest mismatch, check probes, UIDs, fixture and plan")
        require(endpoint(a) == plan["endpoint"] and swd.inspect_all(targets) == plan["targets"],
                "fixture changed before erase")
        result["swd"] = {}
        for role, target in targets.items():
            identity = plan["targets"][role]
            swd.install(role, target, identity, image(role, "bootloader"), image(role, "app"), progress)
            result["swd"][role] = {"blankVerifiedBytes": identity["flash_kib"] * 1024, "loaderVerified": True}

    app_role = "imu" if a.kind == "imu" else "c5"
    if a.kind == "hat":
        progress("ethernet", "h5")
        status(plan, "h5", 1, wait=True)
    else:
        time.sleep(.6)
    progress("transfer", app_role)
    require(endpoint(a) == plan["endpoint"], "application endpoint changed")
    result["transfer"] = transfer(plan, tmp, app_role)
    for role, device in plan["devices"].items():
        progress("id", role)
        status(plan, role, 1)
        if device["id"] != 1:
            cli("dxl-write", *link_options(plan, role, 1), "--register", "ID", "--value", device["id"], "--execute")
            status(plan, role, device["id"])

    # Verify physical flash as well as the loader's CRC, then check persistence after a fresh reset.
    with swd.attach(a.serials, a.pack_dir) as targets:
        require(swd.inspect_all(targets) == plan["targets"], "target changed before final comparison")
        for role, target in targets.items():
            progress("final-compare", role)
            swd.verify_bytes(target, BOOT, image(role, "bootloader"))
            swd.verify_bytes(target, APP, image(role, "app"))
            result["swd"][role]["appVerified"] = True
        for target in targets.values():
            target.reset()
    time.sleep(1)
    result["readback"] = {}
    for role in (["imu"] if a.kind == "imu" else ["h5", "c5"]):
        progress("restart", role)
        ident = plan["devices"][role]["id"]
        after = status(plan, role, ident, wait=True)
        require(status(plan, role, ident)["identity"] == after["identity"], "unstable application identity")
        result["readback"][role] = {"identity": after["identity"], "uid": after.get("uid")}
    if a.kind == "imu":
        progress("calibration", "imu")
        result["calibration"] = empty_imu(plan, plan["devices"]["imu"]["id"])
    else:
        for address, expected in ((39, [1]), (59, [8]), (65, [8, 0, 0])):
            actual = cli("dxl-read", *link_options(plan, "h5", plan["devices"]["h5"]["id"]),
                         "--address", address, "--length", len(expected))["result"]["bytes"]
            require(actual == expected, "unexpected channel 6 configuration after reboot")
    result.update(stage="verified", active=None)


def main(a):
    result = {"schema": 1, "version": VERSION, "operation": "provision", "stage": "bundle",
              "mode": "execute" if a.execute else "preflight" if a.preflight else "plan", "ok": False}
    try:
        with TemporaryDirectory() as directory:
            tmp = Path(directory)
            doc = verify_bundle(a.bundle, a.sha256, tmp)
            plan = result["plan"] = make_plan(a, doc)
            result["stage"] = "plan"
            if a.preflight or a.execute:
                program(a, tmp, plan, result)
            result["ok"] = True
    except (Exception, KeyboardInterrupt) as exc:
        result["error"] = {"code": "E_" + result["stage"].upper().replace("-", "_"),
                           "message": str(exc) or type(exc).__name__}
        if a.execute:
            print("STOP. The flash or route state may be incomplete. Inspect before any further erase.", file=sys.stderr)
    print(json.dumps(result, indent=None if a.json else 2))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    sys.exit(main(arguments(sys.argv[1], sys.argv[2:])))
