#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Report which product builds consume changed library files."""

import argparse
import json
import os
from pathlib import Path
import re
import subprocess

from check_changelog import PRODUCT_NAMES, published_versions
from check_images import ROOT, firmware_version


def library_dependencies(root):
    """Collect compiler inputs from the clean product matrix, merging PCB revisions."""
    inputs = {}
    for product in PRODUCT_NAMES:
        for role in ("app", "bootloader"):
            paths = set()
            build = root / "products" / product / role / "build"
            for dep in build.rglob("*.d"):
                if dep.relative_to(build).parts[0] in ("profile", "experiment"):
                    continue
                # Make and CMake emit relative and absolute paths respectively.
                # Read only prerequisites, excluding the object target and -MP stubs.
                rule = dep.read_text(encoding="utf-8").replace("\\\n", " ").partition("\n")[0]
                for token in rule.partition(":")[2].split():
                    _, sep, path = ("/" + os.path.normpath(token)).partition("/libs/")
                    if sep:
                        paths.add(path)
            inputs[f"{product}/{role}"] = sorted(paths)
    return inputs


def changed_files(base, published, root=ROOT):
    """Compare the PR merge or push with its base. New branches and releases use the published SHA."""
    for ref in (base, published.get("commit")):
        if not isinstance(ref, str) or not re.fullmatch(r"[a-f0-9]{40}", ref) or ref == "0" * 40:
            continue
        result = subprocess.run(
            ["git", "diff", "--name-only", "--no-renames", "-z", ref, "HEAD", "--", "libs/",
             ":(glob)products/**/Makefile", ":(glob)products/**/*.mk", ":(glob)products/**/CMakeLists.txt",
             ":(glob)products/**/*.cmake"],
            cwd=root, capture_output=True)
        if result.returncode == 0:
            return ref, [os.fsdecode(p) for p in result.stdout.split(b"\0") if p]
    return None, []


def affected_targets(changed, inputs):
    """Use file matches first. A deleted file or source list may only match at library level."""
    consumers = {}
    for target, files in inputs.items():
        for path in files:
            consumers.setdefault(path, set()).add(target)
            consumers.setdefault(path.split("/")[0], set()).add(target)
    libraries = {}
    for full_path in changed:
        if not full_path.startswith("libs/"):
            continue
        path = full_path.removeprefix("libs/")
        lib, _, rest = path.partition("/")
        if (rest.split("/")[0] in ("test", "tests", "docs", "examples", "host")
                or rest.endswith(".md") or rest in ("LICENSE", "Makefile", ".gitignore")):
            continue
        # Never interpolate an arbitrary Git path into Markdown or a workflow command.
        name = lib if re.fullmatch(r"[A-Za-z0-9_.-]+", lib) else "unknown"
        targets, indirect = libraries.get(name, (set(), False))
        targets.update(consumers.get(path, consumers.get(lib, ())))
        libraries[name] = (targets, indirect or path not in consumers)
    return libraries


def report(base, changed, inputs, published, root=ROOT):
    lines = ["## Shared library impact", ""]
    if not base:
        message = "No comparison commit available. Review library changes manually."
        return lines + [message], [message]
    lines.append(f"Compared with `{base[:12]}`. Review behavior before deciding on FW bumps.")
    if any(path.startswith("products/") for path in changed):
        lines.append("Product build files changed. Review added or removed library dependencies manually.")
    missing = [target for target, files in inputs.items() if not files]
    if missing:
        lines.append("Missing dependency data for " + ", ".join(missing) + ". Review manually.")
    libraries = affected_targets(changed, inputs)
    if not libraries:
        return lines + ["", "No reportable files changed under `libs/`."], []
    previous = {}
    if published:
        tag, previous = published_versions(published)
        lines.append(f"Application FW comparisons use {tag}.")
    lines.append("Matches use the current build only. Removed dependencies may be absent.")
    lines += ["", "| Library | Applications | Bootloaders | Match |", "| --- | --- | --- | --- |"]
    notices = []
    for lib, (targets, indirect) in sorted(libraries.items()):
        apps, loaders = [], []
        for product, name in PRODUCT_NAMES.items():
            if f"{product}/app" in targets:
                fw = firmware_version(product, root)
                prior = previous.get(product)
                status = f"FW{fw}"
                if prior == fw:
                    status += " unchanged"
                elif prior:
                    status = f"FW{prior} → FW{fw}"
                apps.append(f"{name} ({status})")
            if f"{product}/bootloader" in targets:
                loaders.append(name)
        match = "library estimate" if indirect else "compiler input"
        if not targets:
            match = "unmapped, review manually"
        app_list, loader_list = ", ".join(apps) or "—", ", ".join(loaders) or "—"
        lines.append(f"| `{lib}` | {app_list} | {loader_list} | {match} |")
        notices.append(f"{lib} ({match}) • Applications {app_list} • Bootloaders {loader_list}")
    return lines, notices


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dependencies", type=Path, help="JSON from package_firmware.py --dependencies")
    parser.add_argument("--base", help="PR base or pre-push commit SHA")
    parser.add_argument("--published", help="previous release manifest.json")
    args = parser.parse_args()
    inputs = json.loads(args.dependencies.read_text(encoding="utf-8"))
    published = json.loads(Path(args.published).read_text(encoding="utf-8")) if args.published else {}
    base, changed = changed_files(args.base, published)
    lines, notices = report(base, changed, inputs, published)
    print("\n".join(lines))
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as summary:
            print("\n".join(lines), file=summary)
        for message in notices:
            print(f"::notice title=Shared library impact::{message}")


if __name__ == "__main__":
    main()
