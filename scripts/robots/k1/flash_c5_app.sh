#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
root=$(cd -P "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
exec python3 "$root/tools/host/flash_app.py" k1_hat_c5 "$@"
