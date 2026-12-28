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
    k1_hat_c5-rev05 out/download/k1_hat_c5-rev05-app-fw2-*.bin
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
| `LICENSE`, `THIRD_PARTY_NOTICES.txt` | Project license and [distribution notices](../THIRD_PARTY.md) |
| `SHA256SUMS` | SHA-256 of every other archive entry |

## Versioning

A distribution tag such as `v1.0.0` groups independently versioned products.
The device reports its own one-byte application FW at address 6. HAT REV05
and REV07 share a number per processor. Bootloader and wire protocol versions
are independent.

When preparing a release, prepend a new `vMAJOR.MINOR.PATCH` section to
[CHANGELOG.md](../CHANGELOG.md). Keep releases in descending order. Use
`### General` once for release-wide changes such as installation instructions
or build requirements. It has no FW number and can stand alone when no
product FW changes. For example, the following is a complete release entry.

```markdown
## v1.0.1

### General

- Report which apps and bootloaders use changed shared libraries in CI.
```

List each new or updated product once with its FW number. Product notes can
stand alone or follow `General` under the same tag. When the C5 update ships
in a later release, add a new section above the previous release.

```markdown
## v1.0.2

### K1 HAT C5 (FW2)

- Update the chest LED patterns on REV05 and REV07.
```

Describe user-visible changes and any required update steps. Leave earlier
releases in place. An omitted product keeps its last recorded FW, even
across several releases. The first release lists all products. Older full
lists with `No changes.` for unchanged products still work.

Every packaged PCB remains in the download table and manifest. Release
notes show `General` first when present, then the products that changed.
For a General-only release, leave product FW headers and model versions
unchanged.

For a product change, set the FW in its header and update the model XML.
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
restart. The maintainer decides which products need a version bump.
Packaging compares the recorded versions with the headers and verifies
the compiled identities and model files.

### Check the changelog

Run `python3 tools/check_changelog.py` to check local edits without building
firmware or contacting GitHub. It rejects missing descriptions, unknown
or duplicate products, FW decreases and mismatches with product headers.
Each release needs a description under `General` or a product heading.
An empty, duplicate or versioned `General` section fails validation, as
does a `General` section containing only `No changes.`. Every new product or
FW increase still needs its own product entry.

On pushes, pull requests and manual releases, the build action also reads
`manifest.json` from the latest published, non-prerelease GitHub release.
It checks the historical FW numbers at that tag and requires the newest
section to list every product with a new or increased FW since publication.
A candidate can rebuild the current release. Every new release needs a
new tag, including a General-only release. A repository with no
published release uses the local check. If the release list or manifest cannot be
downloaded, candidate builds warn and continue with local checks. Release
builds stop. A downloaded manifest with an invalid commit, unknown PCB or
inconsistent FW values fails both builds.

To repeat that check with a trusted copy of the last published manifest,
run the following before drafting a new release. Substitute the actual new
tag from the top of the changelog.

```sh
python3 tools/check_changelog.py --published out/download/manifest.json --tag v1.0.2
```

### Shared library impact

After a successful package build, the Firmware and Release workflows show
**Shared library impact** in the job summary and add a notice per changed
library. Pull requests compare the tested merge with the PR base. Pushes
compare with the previous tip. New branches, unavailable push commits and
manual releases use the last published commit when available. The summary
identifies the comparison commit or reports that manual review is needed.

The report matches changes under `libs/` to compiler dependency files from
the clean build, grouping PCB revisions by product. It lists applications
and bootloaders separately and compares application FW numbers with the
published manifest. For example, `dxl_slave.c` is used by all three apps.
The report uses the current build only. A library-level estimate for a
deleted file can miss products that stopped using the library. Review
changes to product build files for added or removed dependencies.
Check unmapped changes manually. Edits confined to documentation, examples
and host tests do not trigger product notices.

Review the behavior of each listed product before updating its FW and
changelog. The report is advisory. All boards still build and the dependency
report stays outside the firmware ZIP.

## Prepare a release

Run `make release` from a clean checkout to build
`out/cyclo-firmware-release-<commit>.zip` for all five board configurations.
The ZIP includes the release tag in the manifest and the download table,
general notes and product changes in `RELEASE_NOTES.md`. Local packaging
does not create a tag or publish a release.

## Draft a GitHub release

In **Actions → Release → Run workflow**, select `main` and enter the tag
from the newest changelog entry. For example, from the repository root run

```sh
gh workflow run release.yml --ref main -f tag=v1.0.2
```

The workflow rebuilds the selected commit and runs the automated checks.
After verification, the workflow creates a draft with the packaged release notes,
the release ZIP, individual app binaries, manifest, checksums and licenses.
The standalone `SHA256SUMS` also covers the ZIP. Bootloaders are excluded.

The download table links to the individual binaries once the release is public.
Check the target commit, board list and attached files before choosing
**Publish release**. The tag identifies the distribution and does not
change the firmware version reported by a device.
