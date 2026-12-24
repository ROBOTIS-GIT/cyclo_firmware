#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build committed Cyclo applications and prepare a local candidate or release ZIP."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
from zipfile import ZipFile, ZipInfo

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
from check_images import APPLICATIONS, LOADER_IDS, check_matrix, image_path, imu_manifest, require

# Hardware records are reviewed by the maintainer. Never infer them from host tests.
CHECKS = {
    "k1_hat_h5": ("usb_ethernet_switch", "channel_6", "multichannel_latency_loss", "boot_recovery"),
    "k1_hat_c5": ("remote2_pins_default", "power", "radio_loss", "h5_update_recovery"),
    "cyclo_imu_h5": ("sensor_clock", "six_faces", "calibration_retention",
                     "loaded_1khz_gaps_latency", "slow_rotation", "boot_recovery"),
}
# imu_build_manifest.h marks lab, dirty, analysis and CORDIC HIL builds.
IMU_NON_PRODUCT = (1 << 2) | (1 << 3) | (1 << 5) | (1 << 14)
IMU_CHARACTERIZATION_ONLY = 1 << 0
IMU_ATTITUDE_UNQUALIFIED = 1 << 1
IMU_DEPLOYABLE_CHARACTERIZATION = 1 << 6


PRODUCT_NAMES = {"k1_hat_h5": "K1 HAT H5", "k1_hat_c5": "K1 HAT C5", "cyclo_imu_h5": "CYCLO IMU H5"}


def release_notes(changelog, boards, tag=None):
    """Check the newest changelog entry against the verified application matrix."""
    sections = re.split(r"^## (.+)$", changelog, flags=re.MULTILINE)
    tags = sections[1::2]
    require(tags and len(set(tags)) == len(tags), "Missing or duplicate release heading")
    versions = []
    for name in tags:
        match = re.fullmatch(r"v(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)", name)
        require(match, f"Invalid release heading: {name}")
        versions.append(tuple(map(int, match.groups())))
    require(versions == sorted(versions, reverse=True), "Put the newest release first")
    require(tag is None or tag == tags[0], f"Expected release tag {tags[0]}")

    entry = re.split(r"^### (.+)$", sections[2], flags=re.MULTILINE)
    expected = {f"{name} (FW{APPLICATIONS[key][3]})": key for key, name in PRODUCT_NAMES.items()}
    require(not entry[0].strip() and sorted(entry[1::2]) == sorted(expected),
            "Expected product headings: " + ", ".join(expected))
    repo = "https://github.com/" + os.environ.get("GITHUB_REPOSITORY", "ROBOTIS-GIT/cyclo_firmware")
    docs = f"{repo}/blob/{tags[0]}/docs"
    assets = f"{repo}/releases/download/{tags[0]}"
    rows = ["| Product | Model | PCB | FW | Download |", "| --- | ---: | --- | ---: | --- |"]
    changes = []
    for heading, text in zip(entry[1::2], entry[2::2]):
        require(text.strip(), f"Missing changes for {heading}")
        product = expected[heading]
        targets = sorted(b for b in boards if b.split("-")[0] == product)
        if targets:
            changes.append(f"### {PRODUCT_NAMES[product]}\n\n{text.strip()}")
        for board in targets:
            info = boards[board]
            revision = board.split("-")[1].upper()
            rows.append(f"| {PRODUCT_NAMES[product]} | {info['model']} | {revision} | {info['fw']} | "
                        f"[BIN]({assets}/{info['file']}) |")
    notes = [f"## {tags[0]}",
             "Match the PCB revision printed on the board. These applications require bootloader v1.",
             "\n".join(rows),
             f"[Verify downloads]({docs}/releases.md#check-a-download) · "
             f"[Install firmware]({docs}/flashing.md#update-only-the-app)",
             "## Changes", *changes]
    return tags[0], "\n\n".join(notes) + "\n"


def encoded(value):
    return (json.dumps(value, indent=2, sort_keys=True) + "\n").encode()


def hardware_template(commit, apps):
    boards = {}
    for board, image in apps.items():
        product, _ = board.split("-")
        boards[board] = {
            "sha256": sha256(image).hexdigest(),
            "record_id": "",
            "checks": dict.fromkeys(CHECKS[product], "pending"),
        }
    return {"commit": commit, "boards": boards}


def validate_records(template, evidence):
    require(isinstance(evidence, dict) and evidence.keys() == template.keys()
            and evidence["commit"] == template["commit"], "Expected records for this exact commit")
    boards = evidence["boards"]
    require(isinstance(boards, dict) and boards and boards.keys() <= template["boards"].keys(),
            "Specify at least one supported PCB in the hardware record")
    for board, record in boards.items():
        expected = template["boards"][board]
        require(isinstance(record, dict) and record.keys() == expected.keys()
                and record["sha256"] == expected["sha256"], f"{board}: wrong record or app hash")
        require(record["checks"] == dict.fromkeys(expected["checks"], "pass"),
                f"{board}: incomplete hardware checks")
        require(isinstance(record["record_id"], str)
                and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,63}", record["record_id"]),
                f"{board}: supply a public test record ID")


def bundle(commit, compiler, apps, notices, evidence=None, *, changelog=None, tag=None):
    template = hardware_template(commit, apps)
    files = dict(notices)
    if evidence is None:
        files["hardware-checks.json"] = encoded(template)
        records = template["boards"]
    else:
        validate_records(template, evidence)
        records = evidence["boards"]

    if changelog is None:
        changelog = (ROOT / "CHANGELOG.md").read_text(encoding="utf-8")
    boards = {}
    for board, record in records.items():
        product, rev = board.split("-")
        prefix, model, _, fw = APPLICATIONS[product]
        name = f"{board}-app-fw{fw}-{commit[:12]}.bin"
        image = apps[board]
        info = {
            "file": name, "app_id": f"{prefix}_{rev}", "model": model, "fw": fw,
            "bytes": len(image), "sha256": record["sha256"],
            "hardware": {"checks": record["checks"], "record_id": record["record_id"]},
        }
        if product == "cyclo_imu_h5":
            meta = imu_manifest(image)
            require(meta["git_revision"] == commit[:12] and not meta["flags"] & IMU_NON_PRODUCT,
                    "IMU source revision or build flags do not match a clean product build")
            if evidence is not None:
                require(not meta["flags"] & (IMU_CHARACTERIZATION_ONLY | IMU_ATTITUDE_UNQUALIFIED |
                                             IMU_DEPLOYABLE_CHARACTERIZATION)
                        and meta["sensor_to_body_qualification"] == "PRODUCTION"
                        and meta["qualification_marking"] == "PRODUCTION",
                        "expected production IMU firmware")
            info["imu_manifest"] = meta
        files[name] = image
        boards[board] = info

    version, notes = release_notes(changelog, boards, tag)
    if evidence is not None:
        files["RELEASE_NOTES.md"] = notes.encode()

    files["manifest.json"] = encoded({
        "schema": 1, "kind": "candidate" if evidence is None else "release",
        **({"tag": version} if evidence is not None else {}),
        "commit": commit, "compiler": compiler, "role": "product-application",
        "verification": {"host_tests": "pass", "image_matrix": "pass",
                         "simulated_transfer": "pass"}, "boards": boards,
    })
    files["SHA256SUMS"] = b"".join(
        f"{sha256(data).hexdigest()}  {name}\n".encode() for name, data in sorted(files.items())
    )
    return files


def provision_bundle(root, env, commit, compiler, apps, notices):
    """Use the exact binaries and linked ELFs from the matrix that just passed transfer-test."""
    candidate = json.loads(bundle(commit, compiler, apps, notices)["manifest.json"])
    files = dict(notices)
    boards = {}
    for board, info in candidate["boards"].items():
        product, rev = board.split("-")
        images = {}
        for role, base in (("bootloader", 0x08000000), ("app", 0x08020000)):
            path = image_path(root, product, rev, role, make_env=env)
            role_id = LOADER_IDS[product] if role == "bootloader" else info["app_id"]
            item = {"role": role, "base": base, "id": role_id, "commit": commit}
            for ext in ("bin", "elf"):
                artifact = path.with_suffix("." + ext)
                # HAT builds include absolute checkout paths in DWARF. Ship
                # symbols and loadable sections, then check the actual BIN.
                # The production IMU ELF already omits debug information.
                if ext == "elf" and product.startswith("k1_hat_"):
                    stripped = root / "out" / f"{board}-{role}.elf"
                    subprocess.run(["arm-none-eabi-objcopy", "--strip-debug", artifact, stripped],
                                   env=env, check=True)
                    artifact = stripped
                data = artifact.read_bytes()
                if ext == "elf":
                    linked = root / "out" / f"{board}-{role}.linked"
                    subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", artifact, linked],
                                   env=env, check=True)
                    require(linked.read_bytes() == files[item["bin"]["file"]],
                            f"{board}: packaged {role} ELF and BIN differ")
                    require(os.fsencode(root) not in data, f"{board}: temporary build path in ELF")
                if role == "app" and ext == "bin":
                    require(data == apps[board], f"{board}: application changed after verification")
                name = f"{board}-{role}.{ext}"
                files[name] = data
                item[ext] = {"file": name, "bytes": len(data), "sha256": sha256(data).hexdigest()}
            images[role] = item
        boards[board] = {"product": product, "revision": rev, "images": images,
                         "model": info["model"], "fw": info["fw"], "imu_manifest": info.get("imu_manifest")}

    packs = {name: digest for digest, name in (line.split() for line in
             (root / "docker/packs.sha256").read_text().splitlines())}
    pyocd = next(line.split()[0].split("==")[1] for line in
                 (root / "docker/requirements.txt").read_text().splitlines() if line.startswith("pyocd=="))
    cli = json.loads((root / "tools/sdk/package.json").read_text())["version"]
    objcopy = subprocess.check_output(["arm-none-eabi-objcopy", "--version"], text=True, env=env).splitlines()[0]
    files["manifest.json"] = encoded({
        "schema": 1, "kind": "provisioning-candidate", "commit": commit, "compiler": compiler,
        "runtime": {"cli": cli, "pyocd": pyocd, "packs": packs, "objcopy": objcopy},
        "verification": candidate["verification"], "hardware": "unverified",
        "notices": {name: sha256(data).hexdigest() for name, data in notices.items()}, "boards": boards,
    })
    return files


def write_zip(path, files):
    # Stable ordering, timestamps and modes. Never expose a partially written archive.
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=path.parent) as tmp:
        temp = Path(tmp) / path.name
        with ZipFile(temp, "w") as archive:
            for name, data in sorted(files.items()):
                archive.writestr(ZipInfo(name), data)
        temp.replace(path)


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()


def build(commit, jobs, evidence, provisioning=False, tag=None):
    # Only the pinned source and ordinary build tools enter the build. Ignore
    # caller Make overrides, local experiments and artifacts from earlier builds.
    env = {"PATH": os.environ["PATH"], "HOME": str(Path.home()), "LC_ALL": "C",
           "GIT_REVISION": commit[:12], "GIT_DIRTY": "0"}
    with TemporaryDirectory() as tmp:
        root = Path(tmp)

        def run(*args):
            subprocess.run(args, cwd=root, env=env, check=True)

        git("archive", "--format=tar", "-o", str(root / "source.tar"), commit)
        run("tar", "-xf", "source.tar")
        (root / "source.tar").unlink()
        changelog = (root / "CHANGELOG.md").read_text(encoding="utf-8")
        run("npm", "--prefix", "tools/sdk", "ci", "--ignore-scripts", "--no-audit", "--no-fund")
        # transfer-test depends on images, which builds and verifies all ten binaries.
        run("make", f"-j{jobs}", "test", "transfer-test")
        run(sys.executable, "tools/collect_notices.py")
        compiler = subprocess.check_output(["arm-none-eabi-gcc", "--version"],
                                           env=env, text=True).splitlines()[0]
        notices = {"LICENSE": (root / "LICENSE").read_bytes(),
                   "THIRD_PARTY_NOTICES.txt": (root / "out/THIRD_PARTY_NOTICES.txt").read_bytes()}
        apps = check_matrix(root, make_env=env)
        if provisioning:
            return provision_bundle(root, env, commit, compiler, apps, notices)
        return bundle(commit, compiler, apps, notices, evidence, changelog=changelog, tag=tag)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("candidate", "release", "provision"))
    parser.add_argument("--tag", help="require this release tag in CHANGELOG.md")
    parser.add_argument("--evidence", type=Path, help="completed hardware-checks.json for release")
    parser.add_argument("-j", type=int, default=8, help="parallel build jobs (default 8)")
    args = parser.parse_args()
    if (args.kind == "release") != bool(args.evidence) or args.j < 1:
        parser.error("use candidate, provision or release --evidence FILE with a positive job count")
    if args.tag is not None and args.kind != "release":
        parser.error("--tag requires release")
    commit = git("rev-parse", "--verify", "HEAD")
    if git("status", "--porcelain"):
        require(args.kind == "candidate", "Use a clean checkout for provisioning and releases")
        print("Ignoring local changes. Candidate source is committed HEAD only.", flush=True)
    print(f"Building {args.kind} from {commit}", flush=True)
    evidence = None
    if args.evidence:
        evidence = json.loads(args.evidence.read_text(encoding="utf-8"))
        require(isinstance(evidence, dict) and evidence.get("commit") == commit,
                "Expected hardware records for this exact commit")
    files = build(commit, args.j, evidence, args.kind == "provision", args.tag)
    # Different sets of qualified boards can be released from the same commit.
    suffix = "-" + sha256(files["manifest.json"]).hexdigest()[:12] if evidence else ""
    path = ROOT / "out" / f"cyclo-firmware-{args.kind}-{commit[:12]}{suffix}.zip"
    write_zip(path, files)
    print(f"{sha256(path.read_bytes()).hexdigest()}  {path.relative_to(ROOT)}")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        raise SystemExit(str(error)) from error
