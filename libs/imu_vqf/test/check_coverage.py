#!/usr/bin/env python3
"""Fail when llvm-cov JSON totals do not meet the required thresholds."""

import argparse
import json
import math
import sys


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--min-lines", type=float, required=True)
    parser.add_argument("--min-branches", type=float, required=True)
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    try:
        report = json.load(sys.stdin)
        totals = report["data"][0]["totals"]
        line_percent = float(totals["lines"]["percent"])
        branch_percent = float(totals["branches"]["percent"])
    except (IndexError, KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
        print(f"coverage gate: invalid llvm-cov report: {error}", file=sys.stderr)
        return 2

    if not math.isfinite(line_percent) or not math.isfinite(branch_percent):
        print("coverage gate: non-finite coverage percentage", file=sys.stderr)
        return 2

    passed = (
        line_percent >= args.min_lines
        and branch_percent >= args.min_branches
    )
    result = "PASS" if passed else "FAIL"
    print(
        "coverage gate: "
        f"lines {line_percent:.2f}% (minimum {args.min_lines:.2f}%), "
        f"branches {branch_percent:.2f}% "
        f"(minimum {args.min_branches:.2f}%): {result}"
    )
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
