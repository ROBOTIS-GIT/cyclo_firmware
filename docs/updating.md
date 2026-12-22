# Application updates and recovery

Match the actual PCB marking and wiring to the [board matrix](../README.md).
The two revisions of a HAT processor share a loader board name. Check the application
ID separately. A valid CRC and the correct processor do not identify the
wiring. Check power, stop control traffic and mechanically support the robot
before any reboot. A HAT reset can interrupt actuator power.

| Product | Board name in INFO | Update transport | Boot partition | Application at `0x08020000` |
| --- | --- | --- | --- | --- |
| `k1_hat_h5` | `k1_hat_h5` | Native USB CDC and UDP 5008 by default | 128 KiB | 384 KiB |
| `k1_hat_c5` | `k1_hat_c5` | USART2 through H5 channel 6 (UART7) | 64 KiB | 128 KiB |
| `cyclo_imu_h5` | `k1_imu_rev07` | RS-485 UART5 | 128 KiB | 384 KiB |

Check the exact loader board name in INFO before updating an installed device.
Both HAT H5 revisions report `k1_hat_h5`. Select `k1_hat_h5_rev05` or
`k1_hat_h5_rev07` from the PCB marking. A different loader board name requires
separate board identification and service, even if the flash layout matches.

Use `BootloaderClient.flash` to check the loader board name, protocol, flash layout,
application ID and numeric [model number](../README.md#control-tables)
before BEGIN. The low-level BEGIN packet carries no board or model ID.

On HAT H5 and IMU H5, Factory Data state 6 at address 2817 indicates an
invalid payload, including a model mismatch. The record stays in flash.
IMU calibration is stored separately.

Bootloader v1 uses wire protocol v1, unicast **ID 1**, an entry speed of
**115200 bps** (index 2) and a 16-byte flash program unit. Pass the
application ID to the CLI for app entry and readback. The SDK uses ID 1
for all bootloader commands. BEGIN must include the 12-byte MCU UID from
INFO. A mismatch stops the update before invalidation or erase.

Keep one loader active per bus. Before entering a directly connected IMU,
the CLI checks ID 1 at entry speed. It cannot detect a loader at another
rate. For H5 and IMU, the CLI compares the loader UID with the running app
during application entry. The C5 app has no UID register. Its managed route
checks the H5 UID and pins the C5 UID from the first INFO for the transfer.

The boot partition starts at `0x08000000`. On C5 the space between the
boot and application partitions includes the fault journal and emulated
EEPROM. Preserve those pages. Use a board-specific programming procedure
and a recovery probe for first installation of a bootloader. Updating the app
does not change the installed loader.

For app updates with a current loader, use the [wrapper commands](flashing.md#update-only-the-app)
or the SDK's `planApp` and `flashApp` with an explicit PCB and trusted
SHA-256. The [ST-LINK provisioning procedure](flashing.md#provision-a-bench-fixture)
erases all user flash and is intended for a separate bench fixture.

## Entry and speed

1. Record the device ID, active settings and any IMU calibration. Select a
   single target and the correct transport. For C5 use the managed H5
   Ethernet route with the H5 UID from `status`.
2. The normal app accepts DYNAMIXEL bootloader entry (instruction `0xA0`).
   The [SDK](../tools/sdk/src/bootloader-client.ts) supports application entry
   and a raw recovery handshake. Reconnect at 115200 bps and check INFO.
3. To test speed without writing flash, first put the device in loader mode.
   Run `node tools/sdk/dist/cli.js probe PORT PRODUCT UNICAST_ID BAUD_INDEX`
   with the product name from the table. The probe checks the reply at the
   requested speed and returns to 115200. Index 2 checks the existing link.
   Run `cyclo-firmware help` for the explicit write and recovery commands.
4. The CLI and `flashApp` default to the entry rate at index 2. The
   lower-level `BootloaderClient.flash` can negotiate index 6 when
   advertised and supported by the host.
   An explicit unsupported rate fails before erase. After a successful transfer,
   check INFO for the valid bit, length and CRC32, then invoke `runApp()`.
   Verify the application ID, version and settings after reconnecting.
5. Application transfer and factory reset are separate operations. A factory
   reset can discard user settings and IMU mounting calibration. Follow the
   board's service procedure and verify calibration before resuming operation.

| CT index | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| bps | 9600 | 57600 | 115200 | 1000000 | 2000000 | 3000000 | 4000000 | 4500000 | 6000000 |

Support in INFO describes the loader. The host adapter, driver, clock and
physical bus must also support the chosen speed. USB line coding on the H5
loader only checks agreement with the host. To change only UART7 through the H5 app, select VCP mask 32.
Loader negotiation never updates the saved application baud. Use the baud mask
reported by INFO.

## Interrupted update

The bootloader writes one application slot. An interruption after BEGIN
may require sending the complete image again. Keep other writers off the
bus. Re-enter at 115200 bps and verify INFO before restarting. Before BEGIN
the target reverts after three idle seconds. After BEGIN reset the target if
the link is lost. A missing or invalid app leaves the loader available on
the transport above. Loss of the loader itself requires board-level recovery.
CRC checks detect transfer errors and do not authenticate the publisher.
