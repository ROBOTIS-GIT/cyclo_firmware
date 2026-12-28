# Contributing

Start with a supported board from the [build matrix](README.md).
Keep wiring changes in its PCB profile. Share code only where its behavior
and data ownership agree across products. Keep application and bootloader
layout changes explicit and review them as a pair.

## Reproduce a problem

For a bug report, give the commit, board and PCB revision, exact command
or packet, expected result and observed result. Include a short, redacted
log. For timing reports, specify where you measured the interval and the
traffic on the other channels. Use [private reporting](SECURITY.md) for
security issues.

## Verify a change

Follow the [release rules](docs/releases.md#versioning) and run
`python3 tools/check_changelog.py`. Use `### General` for release-wide
changes. It can stand alone when no product FW changes. List each new
product or FW increase under its own product heading.
For library edits, review the [affected apps and bootloaders](docs/releases.md#shared-library-impact)
in the CI summary before deciding which product versions to increment.

Start with the [build instructions](README.md#build). Before submitting a
change, run the following on a clean checkout.

```sh
npm --prefix tools/sdk ci
make -j8 check
make -j8 profiles
make -j8 transfer-test
make -C libs/imu_vqf cordic-integration-test fast-m33-test
make -C products/cyclo_imu_h5/app/test test-dxl-imu-negative-controls
```

`make profiles` builds instrumented HAT H5 and C5 (REV05), and IMU H5
(REV07) apps in their own `build/profile/` subdirectories. Run application
experiments with `make BOARD=... app`, for example with `H5_FMC_EXPERIMENT=1`.
These use `build/experiment/`. Product checks (`images`, `check` and
`transfer-test`) reject the registered profiling and experiment flags and
custom output directories. Register new flags in the app Makefile before
including [app-build.mk](products/app-build.mk).

Keep each application binary next to its unstripped ELF. Both matrix checks
regenerate the binary from that ELF and compare every byte. They check for
selected instrumentation state in the profile build and reject it in the
product build. Update [the marker list](tools/check_images.py) if a recorder
changes its symbol names. Operational traffic counters are available in
both builds.

The DXL dispatch tests replay identical inputs with the HAL tracing hook
enabled and disabled.

For IMU changes, these optional host tests use Clang with libFuzzer,
AddressSanitizer and UndefinedBehaviorSanitizer. No hardware is required.

```sh
make -C libs/icm426xx_imu fuzz-smoke
make -C libs/imu_core fuzz-smoke
make -C products/cyclo_imu_h5/app/test fuzz-precision-level-smoke
```

Each target runs one million inputs by default. Set `FUZZ_RUNS=10000`
for a shorter run or replace `-smoke` with `-hour` for a timed run
(`FUZZ_SECONDS=3600`). Crash inputs go to the target's build directory.

Report the compiler version, target, test conditions and any remaining hardware
checks. For a pure refactor compare emitted bytes under identical build metadata.
Record changes in timing, flash and RAM separately. Keep generated binaries,
local paths, device logs, credentials and production calibration out of Git.
Preserve upstream copyright and license notices.

Before distributing an image, verify physical PCB selection, boot entry,
reset and recovery on a spare board. Measure link behavior at the actual line
rates. Check power and remote failsafe on both HAT revisions and verify IMU
calibration, axes, sample rate and timing under communication load. Host
protocol tests do not cover these physical checks.
The [release guide](docs/releases.md) describes how to bind the results to
the tested PCB, source commit and application hash.
