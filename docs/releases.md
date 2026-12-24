# Application packages

Use the physical PCB revision in the [board table](../README.md) to select
an app. Both HAT revisions share a product FW number. The common bootloader cannot identify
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

For each push to `main`, the [Firmware workflow](https://github.com/ROBOTIS-GIT/cyclo_firmware/actions/workflows/firmware.yml)
builds a candidate ZIP. Sign in to GitHub, open the successful run for
your commit and download the artifact within 30 days. Candidates are
development builds. Use [Releases](https://github.com/ROBOTIS-GIT/cyclo_firmware/releases)
for published applications.

### Build locally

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
| `manifest.json` | Full commit, compiler, board, embedded app ID, model, FW, length, SHA-256, verification status and IMU build metadata |
| `hardware-checks.json` | Blank hardware test record keyed by PCB and application hash |
| `LICENSE`, `THIRD_PARTY_NOTICES.txt` | Project license and [distribution notices](../THIRD_PARTY.md) |
| `SHA256SUMS` | SHA-256 of every other archive entry |

## Versioning

A distribution tag such as `v1.0.0` groups independently versioned products.
The device reports its own one-byte application FW at address 6. HAT REV05
and REV07 share a number per processor. Bootloader and wire protocol versions
are independent.

Before packaging, prepend a section to [CHANGELOG.md](../CHANGELOG.md) using
the existing headings. Use a new `vMAJOR.MINOR.PATCH` in descending order.
Increment the FW only for products whose firmware changed. For unchanged
products keep the previous number and write `No changes.` under the heading.
Describe user-visible changes and any required update steps.

Set the FW number in the product header and update the corresponding model XML.
[Image checks](../tools/check_images.py) and packaging read the version from the
header in the build source. Use a decimal integer from 1 to 255.

| Product | Header | Macro |
| --- | --- | --- |
| K1 HAT H5 | [hub_settings.h](../products/k1_hat_h5/app/Core/Inc/hub_settings.h) | `FW_VER` |
| K1 HAT C5 | [k1_dxl_ct.h](../products/k1_hat_c5/app/App/Inc/dxl/k1_dxl_ct.h) | `K1_FIRMWARE_VERSION` |
| CYCLO IMU H5 | [icm_dxl_ct.h](../products/cyclo_imu_h5/app/App/Inc/control_table/icm_dxl_ct.h) | `ICM_FIRMWARE_VERSION` |

Run `make models` after XML edits. XML address 6 holds the target FW. Keep `MinimumFirmwareVersion`
at the oldest version whose identity, UID and update entry are compatible.
Raise it when those operations change. Only entry into the bootloader
accepts this range. The new application must report the target FW after
restart. Packaging checks the newest headings against the expected FW numbers
and verifies the compiled identities and model files. The maintainer decides
which products need a version bump.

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
pending result stops the operation. Each board can be released independently.

The resulting `out/cyclo-firmware-release-<commit>-<manifest-hash>.zip`
includes the tag and reviewed entries in the manifest. `RELEASE_NOTES.md`
lists the included boards and their product changes. Both filename hashes use
12 hexadecimal characters. Review the files and notices before distribution.
These commands do not flash boards, sign artifacts, create tags or publish.

## Draft a GitHub release

In **Actions → Release → Run workflow**, select `main`, enter a new tag
matching the newest changelog entry and paste the reviewed JSON as one line. Use only public
information in workflow inputs. Alternatively, from the repository root run

```sh
gh workflow run release.yml --ref main -f tag=v1.0.0 \
    -f evidence="$(jq -c . out/reviewed.json)"
```

The workflow rebuilds the selected commit. If `main` has moved since the
candidate was tested, use the new candidate and repeat the hardware checks.
After verification, the workflow creates a draft with the packaged release notes,
the release ZIP, individual app binaries, manifest, checksums and licenses.
The standalone `SHA256SUMS` also covers the ZIP. Bootloaders are excluded.

The download table links to the individual binaries once the release is public.
Check the target commit, board list and attached files before choosing
**Publish release**. The tag identifies the distribution and does not
change the firmware version reported by a device.
