#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Validate general release notes and product FW changes locally and in CI."""

import argparse
import json
from pathlib import Path
import re
import sys

from check_images import APPLICATIONS, HAT_REVISIONS, IMU_REVISION, ROOT, firmware_version, require

PRODUCT_NAMES = {"k1_hat_h5": "K1 HAT H5", "k1_hat_c5": "K1 HAT C5", "cyclo_imu_h5": "CYCLO IMU H5"}
GENERAL = "General"
NO_CHANGES = re.compile(r"(?:[-*] )?No changes\.?", re.IGNORECASE)
TAG = re.compile(r"v(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)")


def published_versions(manifest):
    """Collapse PCB revisions into one version per product, rejecting inconsistent releases."""
    require(isinstance(manifest, dict) and manifest.get("schema") == 1
            and manifest.get("kind") == "release" and manifest.get("role") == "product-application",
            "Expected a published application release manifest")
    tag = manifest.get("tag")
    boards = manifest.get("boards")
    require(isinstance(tag, str) and TAG.fullmatch(tag), "Invalid published release tag")
    require(isinstance(boards, dict) and boards, f"{tag}: missing published boards")
    commit = manifest.get("commit")
    require(isinstance(commit, str) and re.fullmatch(r"[a-f0-9]{40}", commit) and commit != "0" * 40,
            f"{tag}: invalid published commit")
    versions = {}
    for board, info in boards.items():
        product, _, rev = board.partition("-")
        revisions = (IMU_REVISION,) if product == "cyclo_imu_h5" else HAT_REVISIONS
        require(product in PRODUCT_NAMES and rev in revisions and isinstance(info, dict),
                f"{tag}: invalid published board {board}")
        fw = info.get("fw")
        require(type(fw) is int and 1 <= fw <= 255, f"{tag}: invalid FW for {board}")
        require(versions.setdefault(product, fw) == fw, f"{tag}: conflicting FW values for {product}")
    return tag, versions


def release_entries(tag, body):
    parts = re.split(r"^### (.*)$", body, flags=re.MULTILINE)
    require(len(parts) > 1 and not parts[0].strip(), f"{tag}: expected General or product headings")
    general = None
    products = {name: key for key, name in PRODUCT_NAMES.items()}
    entries = {}
    for heading, text in zip(parts[1::2], parts[2::2]):
        text = text.strip()
        require(text, f"{tag}: missing changes for {heading}")
        if heading == GENERAL:
            require(general is None, f"{tag}: duplicate heading for General")
            require(not NO_CHANGES.fullmatch(text), f"{tag}: General needs a description")
            general = text
            continue
        match = re.fullmatch(r"(.+) \(FW([1-9][0-9]{0,2})\)", heading)
        require(match and match[1] in products and int(match[2]) <= 255,
                f"{tag}: invalid product heading {heading!r}")
        product = products[match[1]]
        require(product not in entries, f"{tag}: duplicate heading for {match[1]}")
        entries[product] = (int(match[2]), text)
    return general, entries


def check_changelog(changelog, tag=None, *, root=ROOT, published=None):
    """Return the newest tag and its changes. Omitted products keep their last recorded FW."""
    require(PRODUCT_NAMES.keys() == APPLICATIONS.keys(), "Define a changelog name for every product")
    parts = re.split(r"^## (.*)$", changelog, flags=re.MULTILINE)
    tags = parts[1::2]
    require(tags and len(set(tags)) == len(tags), "Missing or duplicate release heading")
    versions = []
    for name in tags:
        match = TAG.fullmatch(name)
        require(match, f"Invalid release heading: {name}")
        versions.append(tuple(map(int, match.groups())))
    require(versions == sorted(versions, reverse=True), "Put the newest release first")
    require(tag is None or tag == tags[0], f"Expected release tag {tags[0]}")

    baseline, previous = published_versions(published) if published is not None else (None, {})
    if baseline:
        require(baseline in tags, f"Missing published release {baseline} in CHANGELOG.md")
        require(tag != baseline, f"{baseline} has already been published")

    # Replay the history so a product may be absent for any number of releases.
    recorded = {}
    for name, body in reversed(list(zip(tags, parts[2::2]))):
        general, products = release_entries(name, body)
        changes = {GENERAL: general} if general else {}
        for product, (fw, text) in products.items():
            old = recorded.get(product, 0)
            label = f"{name}: {PRODUCT_NAMES[product]}"
            require(fw >= old, f"{label} decreased from FW{old} to FW{fw}")
            # Accept the previous full-list format without copying placeholders into release notes.
            placeholder = NO_CHANGES.fullmatch(text)
            if fw == old:
                require(placeholder, f"{label} still uses FW{fw}. Omit it or increment the FW.")
            else:
                require(not placeholder, f"{label} needs a description for FW{fw}")
                changes[product] = text
            recorded[product] = fw
        if name == baseline:
            require(recorded == previous, f"{name}: CHANGELOG.md disagrees with the published manifest")

    require(changes, f"{tags[0]}: expected general or product changes")
    for product, name in PRODUCT_NAMES.items():
        fw = firmware_version(product, root)
        require(recorded.get(product) == fw,
                f"{tags[0]}: expected ### {name} (FW{fw}) for the current firmware")
        if baseline and baseline != tags[0] and previous.get(product) != fw:
            require(product in changes, f"{tags[0]}: missing changes for {name} since {baseline}")
    return tags[0], changes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", help="new tag requested by the release workflow")
    parser.add_argument("--published", type=Path, help="manifest.json from the latest published release")
    args = parser.parse_args()
    published = None
    if args.published:
        published = json.loads(args.published.read_text(encoding="utf-8"))
        require(isinstance(published, dict), "Expected a release manifest object")
    text = (ROOT / "CHANGELOG.md").read_text(encoding="utf-8")
    tag, changes = check_changelog(text, args.tag, published=published)
    print(f"{tag} changes: {', '.join(PRODUCT_NAMES.get(key, key) for key in changes)}")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as error:
        sys.exit(str(error))
