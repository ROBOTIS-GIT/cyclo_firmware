#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compare an application with a trusted manifest for a selected physical PCB."""

import argparse
from hashlib import sha256
import json
from pathlib import Path


def verify(manifest, board, image, *, require_release=False):
    if (manifest["schema"] != 1 or manifest["role"] != "product-application"
            or manifest["kind"] not in ("candidate", "release")):
        raise ValueError("Unsupported application manifest")
    if require_release and manifest["kind"] != "release":
        raise ValueError("This package is a candidate")
    if board not in manifest["boards"]:
        raise ValueError(f"No image for {board} in this package")
    info = manifest["boards"][board]
    if len(image) != info["bytes"] or sha256(image).hexdigest() != info["sha256"]:
        raise ValueError(f"Size or SHA-256 mismatch for {board}")
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("board", help="BOARD from the PCB table in README.md")
    parser.add_argument("app", type=Path)
    parser.add_argument("--require-release", action="store_true", help="reject candidate manifests")
    args = parser.parse_args()
    try:
        manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
        info = verify(manifest, args.board, args.app.read_bytes(), require_release=args.require_release)
        print(f"Matched {manifest['kind']} {args.board} FW{info['fw']} from {manifest['commit']}")
        if "imu_manifest" in info:
            imu = info["imu_manifest"]
            print(imu["sensor_to_body_qualification"], imu["qualification_marking"])
    except (OSError, ValueError, TypeError, KeyError) as error:
        raise SystemExit(f"Verification failed. {error}") from error


if __name__ == "__main__":
    main()
