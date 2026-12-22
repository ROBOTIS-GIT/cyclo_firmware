# SPDX-License-Identifier: Apache-2.0
"""Shared entry points for checkout builds and the offline Cyclo device image."""
import argparse
import hashlib
import json
import signal
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
SDK = ROOT / "tools/sdk/dist/cli.js"
if not SDK.is_file() and (ROOT / "sdk/dist/cli.js").is_file():
    SDK = ROOT / "sdk/dist/cli.js"
CLI = ["node", str(SDK)] if SDK.is_file() else ["cyclo-firmware"]
VERSION = "1.0.0"


class Arguments(argparse.ArgumentParser):
    def __init__(self, **options):
        super().__init__(allow_abbrev=False, **options)

    def parse_args(self, args=None, namespace=None):
        seen = set()
        for arg in args if args is not None else sys.argv[1:]:
            if arg.startswith("--"):
                key = arg.split("=", 1)[0]
                action = self._option_string_actions.get(key)
                dest = action.dest if action else key
                if dest in seen:
                    self.error(f"duplicate option {key}")
                seen.add(dest)
        return super().parse_args(args, namespace)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def transfer(argv):
    # subprocess.run can kill the CLI on Ctrl-C before its finally block runs.
    # Let it finish the current packet and restore the H5 route, then stop.
    with subprocess.Popen(argv, text=True, stdout=subprocess.PIPE, start_new_session=True) as proc:
        try:
            stdout, _ = proc.communicate()
        except KeyboardInterrupt:
            proc.send_signal(signal.SIGINT)
            stdout, _ = proc.communicate()
            print(stdout, file=sys.stderr)
            raise
        return subprocess.CompletedProcess(argv, proc.returncode, stdout)


def cli(operation, *args, timeout=90):
    argv = [*CLI, operation, *map(str, args), "--json"]
    proc = transfer(argv) if operation == "flash" and "--execute" in argv else subprocess.run(
        argv, text=True, stdout=subprocess.PIPE, timeout=timeout)
    data = json.loads(proc.stdout)
    require(data["schema"] == 1 and data["version"] == VERSION and data["operation"] == operation,
            "unexpected Cyclo CLI contract")
    if proc.returncode or not data["ok"]:
        raise ValueError(json.dumps(data))
    return data
