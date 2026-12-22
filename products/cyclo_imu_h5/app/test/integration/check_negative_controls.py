#!/usr/bin/env python3
"""Prove that the integrated oracle detects known failures without a checkout.

Only temporary source copies are compiled. The user's index/worktree is never
modified, and compile failures/timeouts do not count as expected test failures.
"""
import argparse
import pathlib
import re
import subprocess

TEST_DIR = pathlib.Path(__file__).resolve().parents[1]
ROOT = TEST_DIR.parents[3]
DXL_SOURCE = "libs/dxl_slave/src/dxl_slave.c"
POLICY_SOURCE = "products/cyclo_imu_h5/app/App/Src/services/imu_service_policy.c"


def command(args, *, cwd=ROOT):
    return subprocess.run(args, cwd=cwd, text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, timeout=60, check=True).stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=pathlib.Path,
                        default=TEST_DIR / "build/dxl-imu-negative-controls")
    parser.add_argument("--cc", default="cc")
    args = parser.parse_args()
    destination = args.output_dir.resolve()
    destination.mkdir(parents=True, exist_ok=True)
    # Deliberately reintroduce two independent RX bugs into temporary copies.
    current = (ROOT / DXL_SOURCE).read_text()
    # Replace the function body, not a particular HAL access. Both DMA views
    # and byte readers must be tested against the same two faulty policies.
    def faulty_drain(filename, behavior):
        pattern = r"(static void dxl_slave_fast_tail_drain_after_first\([^)]*\)\s*)\{.*?\n\}"
        body = """{
    if (slave->sync_total < 2u) return;
    uint16_t left = all_devices_data_total - data_length + 4u * (slave->sync_total - 1u);
    dxl_hal_t *hal = slave->hal;
    """ + behavior + "\n}"
        modified, matches = re.subn(pattern, lambda m: m[1] + body, current, flags=re.S)
        if matches != 1:
            raise RuntimeError("expected one Fast response tail handler for mutation")
        path = destination / filename
        path.write_text(modified)
        return path

    spinning = faulty_drain("dxl_slave_spinning.c",
                            "while (hal->available(hal) < left) {}")
    consuming = faulty_drain("dxl_slave_consuming.c",
                             "uint8_t byte;\n    while (left && hal->read(hal, &byte, 1u) == 1u) --left;")

    current = (ROOT / POLICY_SOURCE).read_text()
    # Drop the pending FIFO gap so the next batch incorrectly processes stale data.
    pattern = r"(imu_service_fifo_gap_action_t imu_service_fifo_gap_action\([^)]*\)\s*)\{.*?\n\}"
    mutant, count = re.subn(pattern, r"\1{\n  (void)known_gap_pending;\n  (void)batch_index;\n  (void)batch_count;\n  return IMU_SERVICE_FIFO_PROCESS;\n}", current, count=1, flags=re.S)
    if count != 1:
        raise RuntimeError("could not locate the production FIFO policy for mutation")
    mutant_source = destination / "imu_service_policy_no_gap.c"
    mutant_source.write_text(mutant)

    def run(label, scenario, variables, expected, should_fail=True):
        build = destination / label
        binary = build / "dxl_imu_harness"
        build_log = command(["make", "--no-print-directory", f"CC={args.cc}",
                             f"BUILD_DIR={build}", str(binary), *variables], cwd=TEST_DIR)
        (destination / f"{label}-build.log").write_text(build_log)
        result = subprocess.run([str(binary), "--scenario", scenario, "--trace",
                                 str(destination / f"{label}.jsonl")], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30)
        (destination / f"{label}.log").write_text(result.stdout)
        valid_status = result.returncode == 1 if should_fail else result.returncode == 0
        if not valid_status or expected not in result.stdout:
            raise RuntimeError(f"unexpected {label} result ({result.returncode}):\n{result.stdout}")
        print(f"PASS negative-control {label}: {expected}")

    run("tail-polling", "minimal", [f"DXL_IMU_SLAVE_SOURCE={spinning}"],
        "++calls <= CALL_BUDGET")
    run("tail-consumption", "minimal", [f"DXL_IMU_SLAVE_SOURCE={consuming}"],
        "nodes[0].writes == 1u")
    run("no-fifo-resync", "sample-recovery", [f"DXL_IMU_POLICY_SOURCE={mutant_source}"],
        "now_us - last_publication_us < 20000u")
    run("fixed-tail", "minimal", [], "PASS minimal", should_fail=False)
    run("fixed-fifo", "sample-recovery", [], "PASS sample-recovery", should_fail=False)
    print(f"Evidence: {destination}")


if __name__ == "__main__":
    main()
