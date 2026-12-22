#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Run in the checkout and in the allowlisted BuildKit context.
set -euo pipefail
export LC_ALL=C
unset CDPATH
cd -P "$(dirname "$0")/.."
shopt -s globstar || { echo "Use Bash 4 or later" >&2; exit 1; }

platform=${1%/v8}
stage=$2
files=(docker/Dockerfile docker/Dockerfile.dockerignore docker/docker-compose.yml
       docker/doctor.sh docker/image-key.sh tools/sdk/package.json tools/sdk/package-lock.json
       tools/sdk/tsconfig.json tools/sdk/src/**/*.ts)
case "$stage" in
    dev) ;;
    device)
        files+=(docker/requirements.txt docker/packs.sha256 tools/verify_firmware.py LICENSE
                tools/host/*.py scripts/robots/k1/*.sh scripts/k1_imu_rev07/*.sh) ;;
    *) echo "Unknown stage $stage" >&2; exit 1 ;;
esac

hash=(sha256sum)
if ! command -v sha256sum >/dev/null; then hash=(shasum -a 256); fi
{
    printf '%s\n' "$platform" "$stage"
    for file in "${files[@]}"; do
        if [[ ! -f $file || ! -r $file ]]; then
            echo "Cyclo: missing input $file, restore the checkout" >&2
            exit 1
        fi
    done
    # Include each relative path so renames invalidate the installed CLI.
    "${hash[@]}" "${files[@]}"
} | "${hash[@]}" | cut -d ' ' -f1
