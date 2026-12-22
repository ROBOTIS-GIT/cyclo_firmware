# Optional K1 radio sources

A normal clone is sufficient for the [Cyclo containers](containers.md),
HAT and IMU builds, and simulated transfers. The launcher does not run
Git submodule commands. The build context excludes `external/`.

## Public sources

Run from a fresh checkout to populate EdgeTX (including its nested
dependencies), ExpressLRS and the hardware definitions.

```sh
git submodule update --init --recursive --depth 1 -- \
    external/edgetx-k1-custom external/ExpressLRS external/Targets
git submodule status --recursive
```

Expect a leading space on each checked-out line. A leading `-` means the
module is not initialized, `+` indicates a different commit and `U` a
merge conflict. Pocket SD files are distributed separately.

## Source pins

| Role | Path | Branch | Commit |
| --- | --- | --- | --- |
| Pocket firmware | `external/edgetx-k1-custom` | `feature-k1-edgetx` | [3a446bf1](https://github.com/ROBOTIS-GIT/edgetx/tree/3a446bf1f9d0c77c979d97671679dfc928e3a0cc) |
| ELRS upload tools | `external/ExpressLRS` | `feature-k1-rx` | [5ad8f1a3](https://github.com/ROBOTIS-GIT/ExpressLRS/tree/5ad8f1a31b15107d87de8628da82837cc623154b) |
| Hardware definitions | `external/Targets` | `feature-ai-sapiens-rx` | [1835b09e](https://github.com/ROBOTIS-GIT/Targets/tree/1835b09eb8cbdfc8c9ccc8a45e39d83cdad8322e) |

Use `git ls-tree HEAD:external` for the full pinned IDs. The branch names
identify the source lines. Avoid `--remote` when reproducing these pins.
Each module retains its own license and notices.

The ExpressLRS upload tools and the firmware installed on the transmitter
and receiver have independent versions.

## Stage one Pocket firmware file

Build the [K1 Pocket firmware](https://github.com/ROBOTIS-GIT/edgetx/blob/3a446bf1f9d0c77c979d97671679dfc928e3a0cc/docker/README.md)
with the transmitter serial. Copy `build-k1-docker/arm-none-eabi/firmware.bin`
to `out/<serial>-2.12.6-POCKET.bin`. The [EdgeTX license and component notices](https://github.com/ROBOTIS-GIT/edgetx/blob/3a446bf1f9d0c77c979d97671679dfc928e3a0cc/NOTICE.md)
apply to that firmware.

Use [flash_radiomaster.sh](../scripts/robots/k1/flash_radiomaster.sh)
for a serial-specific EdgeTX 2.12.6 Pocket image. The default plan checks
the filename, vector, Pocket marker, embedded `K1BOOT` serial and trusted
SHA-256. RF handoff markers are reported for inspection only.
Replace the example serial and set `POCKET_SHA` to the approved BIN digest.

```sh
scripts/robots/k1/flash_radiomaster.sh SNPR50A0000 \
  --firmware out/SNPR50A0000-2.12.6-POCKET.bin --sha256 "$POCKET_SHA" --json
```

Use `--package "$POCKET_PACKAGE"` in place of `--firmware FILE`
to select the exact serial under `sdcard/FIRMWARE` in a local
package directory outside the checkout. If both versions are present, the
script selects 2.12.6. It accepts 2.10.0 when the newer file is absent or
when selected explicitly with `--firmware`. The filename and embedded
version must match.

For a previously configured Pocket, power off the robot. On native Linux
mount the Pocket FAT volume, confirm the card identity and ensure the
filesystem is healthy. Keep the SD card in the radio. Set `SD_ROOT` to
the absolute mount point and use the desktop user. The following command
writes one firmware file to the card.

```sh
scripts/robots/k1/flash_radiomaster.sh SNPR50A0000 \
  --firmware out/SNPR50A0000-2.12.6-POCKET.bin --sha256 "$POCKET_SHA" \
  --sd-root "$SD_ROOT" --confirm-serial SNPR50A0000 --robot-off --execute
```

The target must have a matching `RADIO/k1-radio-name.txt`, the EdgeTX
directories, an existing model and radio settings. The script backs up a
different BIN before replacement, syncs the new file and verifies its
contents. It preserves models, settings, scripts, voices and internal memory.
Safely unmount the volume. Copying the file does not install EdgeTX or
update the ELRS transmitter or receiver.
