# Application packages

Use the physical PCB revision in the [board table](../README.md) to select
an app. Both HAT revisions report FW1. The common bootloader cannot identify
the wiring. For the installed bootloader and recovery steps, see
[Updating and recovery](updating.md).

For initial programming on a bench, use the separate
[provisioning candidate](flashing.md#provision-a-bench-fixture). That ZIP
contains loaders and ELFs, uses a different manifest and requires the
provisioning verifier. It cannot serve as an approved application release.

## Check a download

Start with a ZIP and manifest from a trusted publisher. Extract the ZIP in
an empty directory. From the repository root, check the extracted files,
then the specific app you intend to send. For example, for a C5 REV05 board
with the files extracted under `out/download`, run

```sh
(cd out/download && sha256sum -c SHA256SUMS)
python3 tools/verify_firmware.py --require-release out/download/manifest.json \
    k1_hat_c5-rev05 out/download/k1_hat_c5-rev05-app-fw1-*.bin
```

The second check compares the actual bytes with the selected board's length
and SHA-256, even if the file has been renamed. For bench evaluation of a
candidate, omit `--require-release`. Neither command opens a device. Hashes
can detect a file mix-up or corruption. They cannot authenticate a publisher
who supplied both the image and the manifest. The SDK still accepts custom
applications independently of this distribution process.

## Prepare a candidate

Use the [build prerequisites](../README.md#build) including the complete
Arm GNU Toolchain with its license file, Node.js and npm. Git and tar are
required. The first run needs access to the locked SDK dependencies.
The [development container](containers.md#first-run) preloads them during
setup and supports offline packaging from a regular clone.

```sh
make package
```

The command exports the current commit to a temporary directory. Commit
any firmware changes you want included first. Local build directories, edits
and Make flag overrides are excluded. It runs the host tests, verifies all
ten application and bootloader builds, and simulates transfers of all five
apps at every supported baud index. The transfer test uses simulated storage.
It cannot establish physical bus timing or recovery.

The resulting `out/cyclo-firmware-candidate-<commit>.zip` contains only
the five product apps and the following files.

| File | Purpose |
| --- | --- |
| `manifest.json` | Full commit, compiler, board, embedded app ID, model, FW, length, SHA-256, verification status and IMU qualification flags |
| `hardware-checks.json` | Blank hardware test record keyed by PCB and application hash |
| `LICENSE`, `THIRD_PARTY_NOTICES.txt` | Project license and [distribution notices](../THIRD_PARTY.md) |
| `SHA256SUMS` | SHA-256 of every other archive entry |

## Prepare a release

Copy `hardware-checks.json` outside the extracted package, for example to
`out/reviewed.json`. Preserve the commit and hashes. Keep only the boards
being released. On each physical PCB, test the exact candidate bytes and
record conditions, measurements and the applicable acceptance criteria.

| Product | Required observations |
| --- | --- |
| K1 HAT H5 | USB and Ethernet handoff, channel 6, multi-channel latency and loss, boot entry and recovery |
| K1 HAT C5 | Remote2 pins, automatic start and passthrough recovery, physical E-stop and Remote1 stop, power behavior, radio loss, update and recovery through H5 |
| Cyclo IMU H5 | Sensor clock, six-face axes, retained calibration, sample gaps and latency under 1 kHz traffic, slow rotation, boot entry and recovery |

For each retained board set every completed, accepted check to `pass`.
Give `record_id` a public test reference of 1–64 letters, digits, dots,
underscores or hyphens, starting with a letter or digit. Keep serial numbers,
calibration and raw logs private. A maintainer must review the measurements.
The tool checks the record structure and its link to the binary. It cannot
verify that a physical test took place.

From a clean checkout of the same commit, run

```sh
make release EVIDENCE=out/reviewed.json
```

This repeats the clean build and checks. Any stale hash, missing check or
pending result stops the operation. The current IMU identifies itself as
`DEFERRED_HW_SIX_FACE` and `CHARACTERIZATION_ONLY;ATTITUDE_UNQUALIFIED`.
A hardware record cannot override these restrictions. HAT boards can be
qualified independently.

The resulting `out/cyclo-firmware-release-<commit>-<manifest-hash>.zip`
includes the reviewed entries in the manifest. Both filename hashes use
12 hexadecimal characters. Review the files and notices before distribution.
These commands do not flash boards, sign artifacts, create tags or publish.
