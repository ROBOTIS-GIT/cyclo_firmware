# CYCLO Firmware

Open-source firmware for the ROBOTIS CYCLO platform and DYNAMIXEL-based robot systems.

This repository includes the K1 HAT and CYCLO IMU applications, the DYNAMIXEL
communication stack, sensor fusion libraries, bootloaders and firmware update tools.
It also has the tools to set up the RadioMaster Pocket transmitter of the K1.

[Build](#build) · [Read a board](docs/first-read.md) · [Update firmware](docs/flashing.md) · [Set up the K1 transmitter](#k1-transmitter) · [Contribute](CONTRIBUTING.md)

## Boards

| `BOARD` | Function | App ID | Default app file |
| --- | --- | --- | --- |
| `k1_hat_h5-rev05` | DYNAMIXEL Hub | `k1_hat_h5_rev05` | `dynamixel_hub_app.bin` |
| `k1_hat_h5-rev07` | DYNAMIXEL Hub | `k1_hat_h5_rev07` | `k1_hat_h5_rev07.bin` |
| `k1_hat_c5-rev05` | Power, BMS and remote, PB12/PB13 modification | `k1_hat_c5_rev05` | `k1_hat_c5.bin` |
| `k1_hat_c5-rev07` | Power, BMS and remote, J22 | `k1_hat_c5_rev07` | `k1_hat_c5_rev07.bin` |
| `cyclo_imu_h5-rev07` | ICM-42688-P, 1 kHz orientation | `k1_imu_rev07` | `k1_imu_rev07.bin` |

Choose the image by **PCB revision and app ID**. REV05 and REV07 use
different wiring but share a loader board name for each processor. All five
applications report FW1. See [flash layout and recovery IDs](docs/updating.md).

**CYCLO IMU H5 is for bench evaluation only.** Attitude accuracy and
six-face hardware validation are pending. See [IMU qualification](docs/flashing.md#qualification-and-recovery).

## Control tables

Choose a table by DYNAMIXEL model number. Each HAT processor uses the
same table on REV05 and REV07.

| Product | Model number | Device definition | Data names and units |
| --- | ---: | --- | --- |
| K1 HAT H5 | 210 | [XML](models/k1_hat_h5.xml) | [.model](models/k1_hat_h5.model) |
| K1 HAT C5 | 213 | [XML](models/k1_hat_c5.xml) | [.model](models/k1_hat_c5.model) |
| CYCLO IMU H5 | 6040 | [XML](models/cyclo_imu_h5.xml) | [.model](models/cyclo_imu_h5.model) |

Firmware, bootloader and update protocol versions start at 1.
For H5, use the [VCP channel mask](docs/first-read.md#select-h5-usb-channels)
to select UARTs. The default mask is 31 (channels 1–5). Use 32 for channel 6 alone.

The IMU table includes `angular_velocity`, `linear_acceleration` and
`orientation` aliases. Indirect windows list their starting addresses.
After editing an XML file, run `make models` to regenerate the tables.
Use `make check-models` to verify them. See [first read](docs/first-read.md)
for register offsets, units and decoding examples.

## Build

```sh
git clone https://github.com/ROBOTIS-GIT/cyclo_firmware.git
cd cyclo_firmware
```

The STM32 dependencies are included. You can build all five targets and
run the host tests without hardware or submodules.

### Docker

From the repository root, run these commands with Docker Compose installed.

```sh
./docker/container.sh enter -- make -j4 BOARD=k1_hat_h5-rev07 app
./docker/container.sh enter -- make -j4 check
./docker/container.sh stop
```

The first run builds the development image. See [containers](docs/containers.md)
for setup, standalone Docker builds and USB access.

### Native Linux

Add the `bin` directory of Arm GNU Toolchain 14.3.Rel1 for `arm-none-eabi`
to `PATH`. C5 applications also require CMake 3.20+. The optional serial
SDK uses Node.js 22 or later and npm.

```sh
make                                        # list supported targets
make -j8 BOARD=k1_hat_c5-rev05 firmware     # app and bootloader
make -j8 BOARD=k1_hat_h5-rev07 app
make -j8 BOARD=cyclo_imu_h5-rev07 bootloader
make -j8 check                              # build all ten images and run host tests
```

Build outputs are under `products/<product>/<app or bootloader>/build/`.
Use a clean checkout when switching between native and Docker builds.
For host tests alone, run `make -j8 test` with GNU Make, a native C/C++
compiler and Python 3.10+. No Arm compiler is required for those tests.

## Firmware updates

[Verify the download](docs/releases.md#check-a-download) and follow the
[flashing guide](docs/flashing.md). An app update retains board settings.
**Full provisioning erases all user flash, including calibration and factory records.**
A HAT reset can interrupt actuator power.

Keep the HAT on an isolated network with trusted hosts. The UART bridge
and management service (port 5008) do not authenticate senders. Hosts on
the network can send actuator commands or request a reboot.

## K1 transmitter

The K1 uses a RadioMaster Pocket with a custom EdgeTX 2.12.6 firmware and an SD
card package. You need Linux, Docker and the serial of your transmitter, for
example `SNPR50A0000`.

1. Download the sources and build the firmware for your transmitter:

   ```sh
   git submodule update --init --recursive --depth 1 -- \
       external/edgetx-k1-custom external/radiomaster_sdcard
   scripts/robots/k1/build_radiomaster.sh SNPR50A0000
   ```

2. Connect the transmitter as **USB Storage (SD)** and
   [mount its SD card](docs/radio-sources.md#1-connect-the-transmitter).
3. Run the copy command that the build script printed. It copies the firmware
   file, scripts and voices, and keeps your model and motion list. A stock
   transmitter needs [two more options](docs/radio-sources.md#6-copy-the-files).
4. Eject the card and select
   [**Write Firmware**](docs/radio-sources.md#8-install-the-firmware) on the
   transmitter. Copying the files does not install the firmware.

The [transmitter guide](docs/radio-sources.md#set-up-a-radiomaster-pocket)
explains each step, the options and the common errors.

## Development

- [Source layout and board differences](docs/architecture.md)
- [Build and verify packages](docs/releases.md)
- [K1 transmitter guide and radio sources](docs/radio-sources.md)
- [Contributing and verification](CONTRIBUTING.md)
- [Reporting security issues](SECURITY.md)
- [Bootloader wire protocol](libs/bootloader/README.md)
- [DYNAMIXEL slave](libs/dxl_slave/README.md)
- [VQF implementation](libs/imu_vqf/README.md)

## Licensing

Cyclo's own code is licensed under [Apache-2.0](LICENSE) unless marked
otherwise. The [third-party inventory](THIRD_PARTY.md) lists the terms for
bundled components. In particular, the K1 HAT H5 USB Device Library is
restricted to use with ST microcontrollers or microprocessors under
[ST SLA0044](products/k1_hat_h5/common/USB/LICENSE.stm32-mw-usb-device.md).
Keep its [source notices](products/k1_hat_h5/common/USB/README.md) with it.

The optional modules in `external/` keep their own licenses. EdgeTX is
licensed under GPL-2.0, and ExpressLRS and its Targets under GPL-3.0. A
transmitter firmware that you build from them is not covered by Apache-2.0.
