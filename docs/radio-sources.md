# K1 transmitter and radio sources

To set up a transmitter, download the [public sources](#public-sources) and
follow [Set up a RadioMaster Pocket](#set-up-a-radiomaster-pocket).

A normal clone is sufficient for the [Cyclo containers](containers.md),
HAT and IMU builds, and simulated transfers. The launcher does not run
Git submodule commands. The build context excludes `external/`.

## Public sources

Run from a fresh checkout to populate EdgeTX (including its nested
dependencies), the Pocket SD package, ExpressLRS and the hardware
definitions.

```sh
git submodule update --init --recursive --depth 1 -- \
    external/edgetx-k1-custom external/radiomaster_sdcard \
    external/ExpressLRS external/Targets
git submodule status --recursive
```

Expect a leading space on each checked-out line. A leading `-` means the
module is not initialized, `+` indicates a different commit and `U` a
merge conflict.

## Source pins

| Role | Path | Branch | Commit |
| --- | --- | --- | --- |
| Pocket firmware | `external/edgetx-k1-custom` | `feature-k1-edgetx` | [66e8c14f](https://github.com/ROBOTIS-GIT/edgetx/tree/66e8c14f006337d71e82e2f5de56495d9d51ad8b) |
| Pocket SD package | `external/radiomaster_sdcard` | `main` | [af561b96](https://github.com/ROBOTIS-GIT/radiomaster_sdcard/tree/af561b966937c69d0fd7f2045748133bdf693eb9) |
| ELRS upload tools | `external/ExpressLRS` | `feature-k1-rx` | [5ad8f1a3](https://github.com/ROBOTIS-GIT/ExpressLRS/tree/5ad8f1a31b15107d87de8628da82837cc623154b) |
| Hardware definitions | `external/Targets` | `feature-ai-sapiens-rx` | [1835b09e](https://github.com/ROBOTIS-GIT/Targets/tree/1835b09eb8cbdfc8c9ccc8a45e39d83cdad8322e) |

The transmitter releases its own stop request at startup. The README at
`66e8c14f` still describes the previous behavior; see the
[corrected description](https://github.com/ROBOTIS-GIT/edgetx/blob/c278d66ef8631d41b1fd5a2c939ca86aa1204831/README.md#safety).

Use `git ls-tree HEAD:external` for the full pinned IDs. The branch names
identify the source lines. Avoid `--remote` when reproducing these pins.
Each module retains its own license and notices.

The ExpressLRS upload tools and the firmware installed on the transmitter
and receiver have independent versions.

## Set up a RadioMaster Pocket

| Part | Steps |
| --- | --- |
| Build | [Build the firmware](#build-the-firmware) |
| Copy to the SD card | [Connect](#1-connect-the-transmitter), [mount](#3-mount-the-sd-card), [preview](#5-preview-the-changes), [copy](#6-copy-the-files), [eject](#7-eject-the-sd-card) |
| Install | [Write Firmware](#8-install-the-firmware) |
| Help | [Common errors](#common-errors) |

### Build the firmware

The firmware contains the serial of the transmitter, so build it once for each
transmitter. You need a Linux computer with Docker and the
[public sources](#public-sources). Run this command from the repository root
and replace the example serial:

```sh
scripts/robots/k1/build_radiomaster.sh SNPR50A0000
```

The script writes `out/SNPR50A0000-2.12.6-POCKET.bin`, checks its serial and
source commit, and prints the SHA-256 and the command to copy it. The first run
also downloads the build image `ghcr.io/edgetx/edgetx-dev:2.12.0`.
The [EdgeTX license and component notices](https://github.com/ROBOTIS-GIT/edgetx/blob/66e8c14f006337d71e82e2f5de56495d9d51ad8b/NOTICE.md)
apply to that firmware.

Use this script instead of `docker/container.sh` in `external/edgetx-k1-custom`.
That helper cannot read the source commit inside a submodule.

### Check a firmware file

[flash_radiomaster.sh](../scripts/robots/k1/flash_radiomaster.sh) checks the
filename, vector, Pocket marker, embedded `K1BOOT` serial and SHA-256 before
every copy. Without `--execute` it only checks and writes nothing.
RF handoff markers are reported for inspection only.

Use `--package external/radiomaster_sdcard` in place of `--firmware FILE`
to select the image under `sdcard/FIRMWARE` in the SD package. The
package image `K1-2.12.6-POCKET.bin` has the generic serial `SNPR50A0000`.
If both versions are present, the script selects 2.12.6. It accepts 2.10.0
when the newer file is absent or when selected explicitly with `--firmware`.
The filename and embedded version must match.

### Copy the SD card files

The commands below copy files to the SD card of the transmitter. They do not
install the firmware. Use a native Linux computer and your normal desktop
user, without `sudo` for the script. Keep the SD card in the transmitter.

### 1. Connect the transmitter

1. Turn off the robot.
2. Turn on the transmitter and connect its top USB-C port to the computer.
3. Select **USB Storage (SD)** on the transmitter.

### 2. Find the SD card

```sh
lsblk -o NAME,SIZE,FSTYPE,MODEL,MOUNTPOINT
```

Find the disk with the model `RMPocketRadio` and the partition below it.
In this example the partition is `sda1`. The name can differ on your computer.

```text
NAME          SIZE FSTYPE MODEL         MOUNTPOINT
sda           477M        RMPocketRadio
└─sda1        476M vfat
```

### 3. Mount the SD card

If `MOUNTPOINT` already shows a folder, for example `/media/user/942A-310B`,
the desktop has mounted the card. Continue with step 4 and use that folder.

If it is empty, check and mount the partition. Replace `sda1` with the name
from step 2.

```sh
sudo fsck.vfat -n /dev/sda1
sudo mkdir -p /mnt/k1radio
sudo mount -o uid=$(id -u),gid=$(id -g) /dev/sda1 /mnt/k1radio
```

Do not continue if `fsck.vfat` reports errors. Back up the card first.

### 4. Check the transmitter name

```sh
findmnt -t vfat
cat /mnt/k1radio/RADIO/k1-radio-name.txt
```

The name must be the serial of your transmitter, for example `SNPR50A0000`.
The script stops if the name and the serial in the command differ. A stock
transmitter does not have this file yet.

### 5. Preview the changes

```sh
POCKET_BIN=out/SNPR50A0000-2.12.6-POCKET.bin
POCKET_SHA=$(sha256sum "$POCKET_BIN" | cut -d' ' -f1)
scripts/robots/k1/flash_radiomaster.sh SNPR50A0000 --all \
  --firmware "$POCKET_BIN" --sha256 "$POCKET_SHA" --dry-run
```

`POCKET_SHA` must be the SHA-256 that the build script printed. For a file from
someone else, use the digest that you received with it instead. The preview writes nothing and shows one
action for each file:

| Action | Meaning |
| --- | --- |
| `add` | The card does not have this file. |
| `replace` | The file differs. The old file is saved before it is replaced. |
| `keep` | Your model or motion list stays on the card. |
| `unchanged` | The card already has the same file. |

### 6. Copy the files

```sh
scripts/robots/k1/flash_radiomaster.sh SNPR50A0000 --all \
  --firmware "$POCKET_BIN" --sha256 "$POCKET_SHA" \
  --confirm-serial SNPR50A0000 --robot-off --execute
```

The copy is complete when the result shows `"ok": true`. Do not disconnect
the cable while the script runs. Press Ctrl+C to stop and undo the copy.

| Option | Effect |
| --- | --- |
| none | Copy only the firmware file. |
| `--all` | Also copy the Lua scripts and voices of `external/radiomaster_sdcard`. Keep the model `MODELS/model00.yml` and the motion list `RADIO/k1-modes.txt`; add them only if the card has none. |
| `--all --replace-settings` | Also replace the model and the motion list. **Your own motion names and model changes are replaced.** Required for a stock transmitter, because the stock model does not have the K1 channels. |
| `--sd-root DIR` | Use the card mounted at `DIR`. Without this option, the script uses the mounted card that has the serial in the command. Required for a stock transmitter and if two cards have the same name. |

For a stock transmitter, add `--replace-settings --sd-root /mnt/k1radio` to
the commands in steps 5 and 6. Calibrate the sticks and check the channels
before you connect a robot.

The script checks each package file against `manifest.json` and verifies each
file after writing. It saves replaced files in a `K1-backup-*` folder on the
card, and restores them if the copy fails. It deletes the old `.luac` files,
creates a missing `RADIO/k1-radio-name.txt` and never changes
`RADIO/radio.yml`.

### 7. Eject the SD card

Use the folder and the disk name from steps 2 and 3.

```sh
sync
sudo umount /mnt/k1radio
sudo eject /dev/sda
```

Disconnect the cable after the last command finishes.

### 8. Install the firmware

1. Turn off the transmitter.
2. Hold both horizontal trims inward and turn on the transmitter.
3. Select **Write Firmware** and choose the file with your serial, for example
   `SNPR50A0000-2.12.6-POCKET.bin`.
4. Restart the transmitter. Check that **SYS > VERSION** shows
   `ROBOTIS K1 custom branch` and `66e8c14f`.

This keeps the installed bootloader. It does not update the ELRS transmitter
or receiver.

### Remove old backups

The script never deletes the `K1-backup-*` folders. A firmware update adds
about 0.5 MB. Keep the newest folder until the transmitter works with the new
files. If you used `--replace-settings`, first copy the folder to your
computer: it can hold the only copy of your model and motion list.

To delete an old backup, mount the card again (steps 1 to 4) and remove that
folder by its full name. Then eject the card (step 7).

### Common errors

| Message | What to do |
| --- | --- |
| `no mounted SD card is named ...` | Repeat steps 1 to 4. For a stock transmitter, add `--sd-root` and `--replace-settings`. |
| `no SD card is mounted at ...` | The folder exists, but the card is not mounted there. Repeat step 3. |
| `... is not a folder` | Use the mount folder, for example `/mnt/k1radio`, not `/dev/sda1`. |
| `your user cannot write to ...` | Unmount the card and mount it again with the `uid` and `gid` options from step 3. |
| `the card at ... is mounted read-only` | Unmount the card and check it with `fsck.vfat -n`. |
| `wrong Pocket SD identity ...` | The card belongs to another transmitter. Check the serial in the command and the connected transmitter. |
| `the card has a model but no K1 name ...` | This is a stock card. Add `--replace-settings`. |
| `Pocket image size or SHA-256 mismatch` | The firmware file or the digest is wrong. Build or download the file again. |
