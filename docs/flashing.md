# K1 firmware tools

Use this guide for one isolated bench fixture. Check the PCB marking,
cables, power and ownership of the port before connecting. Stop other
control software. A HAT reset can interrupt actuator power. Keep the robot
disconnected and use spare hardware for the first test.

| Task | Command in the device image | Checkout entry point |
| --- | --- | --- |
| HAT C5 app over H5 Ethernet | `cyclo-flash-c5` | [flash_c5_app.sh](../scripts/robots/k1/flash_c5_app.sh) |
| HAT H5 app with an installed loader | `cyclo-flash-h5` | [flash_h5_app.sh](../scripts/robots/k1/flash_h5_app.sh) |
| IMU REV07 app through U2D2 | `cyclo-flash-imu` | [flash_app.sh](../scripts/k1_imu_rev07/flash_app.sh) |
| HAT REV05 or REV07, both processors | `cyclo-provision-hat` | [provision_new_board.sh](../scripts/robots/k1/provision_new_board.sh) |
| IMU REV07, loader and app | `cyclo-provision-imu` | [provision.sh](../scripts/k1_imu_rev07/provision.sh) |
| Pocket transmitter, firmware build | Not included | [build_radiomaster.sh](../scripts/robots/k1/build_radiomaster.sh) |
| Pocket transmitter, SD card files | `cyclo-stage-pocket` (inspection) | [flash_radiomaster.sh](../scripts/robots/k1/flash_radiomaster.sh) |

The build script writes only to `out/`. The other six wrappers default to an
**offline plan**. The app wrappers update the
application slot and retain settings. Provisioning **erases all user flash**
including the loader, app, factory records, settings, calibration and on-board
backup. Save any required data separately before erasing.
See [qualification and recovery](#qualification-and-recovery).

## Build and check files offline

Run from the checkout root. Use a regular, clean Git clone on Linux and
follow the [container requirements](containers.md). HAT and IMU have no
radio source or SD dependency.

```sh
./docker/container.sh setup --device
./docker/container.sh device -- cyclo-firmware version --json
./docker/container.sh enter -- scripts/robots/k1/flash_c5_app.sh --board-revision rev07 --id 1
./docker/container.sh enter -- scripts/robots/k1/flash_h5_app.sh --board-revision rev07 --id 1
./docker/container.sh enter -- scripts/k1_imu_rev07/flash_app.sh --id 1 --allow-characterization
```

The development shell builds the selected app. `--no-build` reuses its
existing output. Use `--app FILE --sha256 HEX` for an external BIN
(`--bin` is an alias). The device image only accepts supplied files.
Every write requires a trusted digest of the exact bytes. A digest calculated
from an untrusted download cannot establish its origin. Keep the standalone
[application package](releases.md) and provisioning ZIP separate.

### Native SDK

On Linux with Node.js 22+ and the [build prerequisites](../README.md#build),
install dependencies and test the updater without a physical board.

```sh
npm --prefix tools/sdk ci
make -j8 transfer-test
node tools/sdk/dist/cli.js inspect products/k1_hat_c5/app/build/rev05/k1_hat_c5.bin
```

The tests run the TypeScript sender against the C bootloader with simulated
storage, loopback sockets and pseudo-terminals. They do not measure UART timing.

## Read an existing device

Use current IDs and addresses. Factory firmware defaults to ID 1 on each
independent link. The examples below use configured K1 IDs. The HAT commands
expect a dedicated Ethernet connection to `192.168.200.200`. Confirm the
host route first. The launcher never sets a host address or changes routes.

```sh
./docker/container.sh device --ethernet -- cyclo-firmware status \
  --board k1_hat_h5-rev07 --id 200 --udp 192.168.200.200:5008 --json
./docker/container.sh device --ethernet -- cyclo-firmware status \
  --board k1_hat_c5-rev07 --id 201 --udp 192.168.200.200:5006 --json

port=/dev/ttyUSB0  # example U2D2 node, confirm on this host
./docker/container.sh device --usb "$port" -- cyclo-firmware list-ports --json
./docker/container.sh device --usb "$port" -- cyclo-firmware status \
  --board cyclo_imu_h5-rev07 --id 202 --port "$port" --usb-serial "$U2D2_SERIAL" --json
```

Read the U2D2 serial from `list-ports` and the H5 UID from `status`
(`result.uid`, 24 lowercase hex digits in control-table order).
Check the [first-read fields and units](first-read.md). `status` only
pings and reads the running application. The HAT model and the loader board name
are shared across revisions of a processor. They cannot detect a mistaken
physical PCB selection. Compare the printed revision with `--board`.

## Update only the app

Use a v1 loader and a matching FW1 application. The following
example validates an extracted, trusted C5 REV07 BIN under `out/download`
without contacting the board. Set `C5_SHA` and `C5_BIN` to the SHA-256
and basename from the reviewed manifest. An app package uses a name such as
`k1_hat_c5-rev07-app-fw1-<commit12>.bin`.

```sh
./docker/container.sh device --files out/download -- cyclo-flash-c5 \
  --board-revision rev07 --id 201 --app "/files/$C5_BIN" \
  --sha256 "$C5_SHA" --json
```

Use the actual filename in the mounted folder. For an installed C5 app, add
`--ethernet` to the launcher and supply the H5 ID and UID. **The next
command writes the app and restarts C5.**

```sh
./docker/container.sh device --ethernet --files out/download -- cyclo-flash-c5 \
  --board-revision rev07 --id 201 --app "/files/$C5_BIN" \
  --sha256 "$C5_SHA" --hat 192.168.200.200 --h5-id 200 --h5-uid "$H5_UID" --execute
```

Disconnect H5 USB before using Ethernet. The updater checks UDP 5008 for
the H5 UID, bridge profile, status version and Ethernet ownership.
Channel 6 must be idle
with no pending changes, port 5006 and an applied rate of 6 Mbps. If the
layout differs, update the H5 app first. It saves the protocol and
baud, uses TCP and 115200 bps for transfer, closes the data socket before
changing speed, then restores and reads back the saved route. An unresolved
restore reports `E_RESTORE`. Check the saved route before any further work.

For IMU, supply the mapped `--port`, `--usb-serial` and current `--id`.
The default app speed is 6000000 bps. Use `--baud` for a different saved
speed and `--rate` for a supported [loader index](updating.md#entry-and-speed)
(default 2). The current IMU image requires `--allow-characterization`.
Keep the adapter connected to the same IMU for the whole operation.

H5 maintenance updates via the control serial port can renumber the device
on reset. Run that workflow on native Linux with the [SDK installed](#native-sdk).
Use `--port` with the control interface and the USB serial from
`node tools/sdk/dist/cli.js list-ports`. The updater follows the same serial
on interface 00 through app and loader modes. Fixed Docker device mappings
cannot follow this transition. On a host with a loader already active,
`--no-enter --no-reboot` can verify the written H5 or IMU app and leave
the loader active. Use the native CLI for the subsequent reset.

By default the wrappers enter from the app, write, verify, commit, restart
and read the identity again. `--no-enter` starts with an active loader at
115200 bps. Check the loader board name and recovery ID first. For an unrecognized
loader or a blank board, use the separate provisioning procedure.

## Provision a bench fixture

`make provision-package` exports a clean committed HEAD, rebuilds the
five firmware pairs and checks them in simulation. The ZIP contains each
loader and app as BIN and ELF, the manifest, license and notices. The build
removes HAT debug paths and checks that all ten packaged ELFs reproduce their
BIN files byte for byte. The manifest records
the commit, tool versions, pack hashes, roles, addresses, sizes, identifiers,
file hashes, IMU qualification and unverified hardware state.

```sh
./docker/container.sh enter -- make provision-package
bundle=cyclo-firmware-provision-$(git rev-parse HEAD | cut -c1-12).zip
./docker/container.sh enter -- python3 tests/test_bundle.py "out/$bundle"
```

Record the SHA-256 printed by the trusted build as `BUNDLE_SHA`. Check
that the manifest commit matches the intended source. Use a dedicated
folder for `--files`. The Bash examples below assume `out` contains only
reviewed artifacts.

```sh
image=(--bundle "/files/$bundle" --sha256 "$BUNDLE_SHA")
./docker/container.sh device --files out -- cyclo-provision-hat \
  --board-revision rev07 "${image[@]}" --json
./docker/container.sh device --files out -- cyclo-provision-imu "${image[@]}" --json
```

The verifier checks the complete ZIP and each file before opening any
probe. It compares each BIN with the linked ELF, checks the MCU layout,
rejects mixed roles or builds and runs the SDK image policy on every app.

### HAT preflight

1. Confirm the actual HAT revision. Use separate ST-LINKs for C5 and H5,
   external power and the dedicated Ethernet connection. Use the unique
   probe serials and the current Linux USB bus nodes. Match the cables to
   the board. `--fixture` is an operator confirmation of the physical setup.
2. Set `C5_USB` and `H5_USB` to the two `/dev/bus/usb/BBB/DDD` paths.
   Set `C5_PROBE` and `H5_PROBE` to their complete ST-LINK serials.
3. For REV05 change **both** the board revision and fixture below.
   Run a fresh preflight whenever a board, connection or option changes.

```sh
hat=(./docker/container.sh device --ethernet --usb "$C5_USB" --usb "$H5_USB" \
  --files out -- cyclo-provision-hat --board-revision rev07 --fixture hat-rev07 \
  --c5-stlink "$C5_PROBE" --h5-stlink "$H5_PROBE" "${image[@]}")
"${hat[@]}" --preflight
```

The preflight reads both MCUs with auto-unlock disabled. It checks the
local Ethernet route without sending a packet. A blank H5 cannot confirm
Ethernet connectivity. The first connection to the H5 app after programming
must return the UID read over SWD before the C5 transfer can begin.

### IMU preflight

Use one IMU REV07, one ST-LINK and its U2D2 cable on an isolated bus.
Set `IMU_USB` to the ST-LINK bus node and `IMU_PROBE` to its full serial.
Set `port` and `U2D2_SERIAL` as in the status example. HAT and IMU use
the same H5 MCU. Inspect the physical label and follow both cables.
An opposite product marker in an existing loader blocks the operation.
A blank chip has no such marker. The adapter serial identifies the U2D2,
so the MCU UID is checked again through the app after the transfer.

```sh
imu=(./docker/container.sh device --usb "$IMU_USB" --usb "$port" \
  --files out -- cyclo-provision-imu --fixture imu-rev07 --stlink "$IMU_PROBE" \
  --port "$port" --usb-serial "$U2D2_SERIAL" --allow-characterization "${image[@]}")
"${imu[@]}" --preflight
```

### Separate erase authorization

Review the selected fixture, MCU types, probe serials, UIDs, endpoint,
bundle hash, destination IDs and erase scope. The preflight makes no
flash writes, resets or deliberate halts. It attaches a debugger and
reads the targets. It works independently of an old app ID or model number.
Use `--keep-default-ids` in the command array before preflight to leave
each new device at ID 1.

**Execution permanently erases existing user flash on the selected
fixture, including calibration and factory data.** When authorized for
that board, set `CONFIRM` to its returned `confirmErase` value and run
only the matching command. The token binds the plan to the measured
devices. It provides no authentication.

```sh
# HAT only
"${hat[@]}" --execute --confirm-erase "$CONFIRM"
```

```sh
# IMU only
"${imu[@]}" --execute --confirm-erase "$CONFIRM"
```

The tool rechecks the selections before erasing. It verifies every erased
byte, programs and compares the loaders, and installs the apps.

- HAT uses SWD for both loaders, the H5 app and its boot metadata.
  C5 receives its app through H5 Ethernet. The default final IDs are
  H5 200 and C5 201.
- IMU uses SWD for the loader and U2D2 for the app. The default final
  ID is 202. The tool checks for an empty gyro, six-face, Level and
  backup state with inactive manual trim.

The last check compares the app and loader bytes through SWD, resets
the targets and reads the running applications again. Only `stage`
`verified` with `ok` true indicates completion. Perform the separate
IMU calibration and backup workflow before using a freshly erased IMU.

## Qualification and recovery

The current IMU build is marked `CHARACTERIZATION_ONLY`,
`ATTITUDE_UNQUALIFIED` and `DEFERRED_HW_SIX_FACE`. The explicit bench
flag retains those limitations. A successful transfer cannot qualify the
sensor or prove calibration. Run the [hardware checks](releases.md#prepare-a-release)
on the exact image you intend to deploy.

Keep the tool output. On a timeout or a lost connection, stop and inspect
the last stage. An erase is never retried automatically. A HAT can have
one processor partly programmed. Check power, wiring, SWD identity, the
saved H5 route and the loader state. After an interrupted app write, see
[recovery](updating.md#interrupted-update). Ctrl-C requests cancellation
at a packet boundary. A power loss or a forced kill can leave a route
unrestored. Repeat preflight before any new full erase.

For the Pocket transmitter, see the [transmitter guide](radio-sources.md#set-up-a-radiomaster-pocket).

## CLI and SDK contract

In the device image, run `cyclo-firmware help`. For a native checkout,
build with `npm --prefix tools/sdk ci` and `npm --prefix tools/sdk run build`,
then use `node tools/sdk/dist/cli.js`. Import the Node SDK from
`@cyclo/firmware-sdk` or the browser module from `@cyclo/firmware-sdk/browser`.
Each app command requires a physical `--board` profile, a unicast `--id`
and one endpoint. The file-only plan can omit the endpoint.

| Operation | Behavior |
| --- | --- |
| `version`, `inspect APP.bin`, `list-ports` | Show capabilities, local metadata and hash, or serial endpoints |
| `dxl-ping`, `dxl-read`, `status` | Ping, read a named field or an address range, or identify and read product fields |
| `dxl-write`, `dxl-reboot` | Require `--execute`. Write a raw ID, Return Delay Time or supported LED value and read back, or request reboot |
| `entry`, `info`, `probe` | Request loader entry with `--execute`, read active loader INFO, or probe an active loader rate |
| `flash` | Check the image offline. Add `--execute` for transfer with device-side VERIFY and COMMIT. `--from-app` enters the loader and `--run` restarts and reconnects |
| `verify`, `run` | Compare the valid bit, stored size and CRC32 reported by INFO to a checked file. `run --execute` also starts the verified app and confirms its identity |

Use `--json` for a single machine-readable reply. Check `schema` (1),
`version` (1.0.0) and `operations` under `result` of the version command.
The CLI reports `operation`, `target`, `stage`, `ok`, `result`, `error` and
`evidence`. A failure returns a nonzero exit status and an `error.code`
such as `E_IMAGE`, `E_LOADER`, `E_FLASH` or `E_RESTORE`. Progress goes to
stderr. Treat invalid or absent output as a failure. The provisioning
wrapper adds `mode`, `plan` and, on preflight, `confirmErase`. Use the
wrapper's exit status as well as its report.

The browser transport takes an explicitly selected Web Serial port or a
binary WebSocket. Importing the SDK does not open a device.

## H5 Ethernet maintenance

The H5 loader supports USB and Ethernet by default. Use Ethernet only on a
trusted, isolated maintenance link. Build for the printed PCB revision (rev05 or rev07).

```sh
make -C products/k1_hat_h5/bootloader REV=rev07
```

The loader is under `products/k1_hat_h5/bootloader/build/rev07/udp/`.
For USB only, append `BOOT_UDP=0` and use the image in `build/rev07/`.
Provision the loader once via SWD. An app update cannot replace the installed loader.
Keep USB available for recovery. The loader uses static IPv4
`192.168.200.200/24` and UDP 5008 regardless of application settings.
Use the same address in the application for an end-to-end update.

Stop control, support the robot and disconnect USB before Ethernet entry.
Use the built SDK and a trusted app hash. The second command erases and
replaces the application. Verify the PCB revision separately.

```sh
node tools/sdk/dist/cli.js status --board k1_hat_h5-rev07 --id 200 --udp 192.168.200.200:5008
node tools/sdk/dist/cli.js flash --board k1_hat_h5-rev07 --id 200 --udp 192.168.200.200:5008 \
  --from-app --app "$H5_BIN" --sha256 "$H5_SHA" --execute --run
```

Normal startup with a valid app does not open the loader socket. Boot entry
or an invalid app enables maintenance. USB takes priority. For an active
loader, use `info` with the application ID and omit `--from-app` when flashing.
Use ID 1 for a blank device. After 30 seconds of inactivity a valid app
restarts. If a transfer stops before COMMIT, wait 30 seconds without
sending requests so the loader releases the original peer. Reconnect with
`info` and restart the entire transfer. There is one application slot and no
automatic rollback.

During H5 UDP flashing the CLI handles failures separately.

- A missing WRITE reply triggers up to two retries of that chunk.
- If communication breaks, the CLI opens a new socket and probes the
  loader for up to 45 seconds. It allows three recovery attempts. An
  incomplete image requires a new transfer. After the last chunk, a
  valid image with matching length and CRC32 needs no further erase.
- An explicit WRITE flash error triggers up to three full retries.
  Each retry rechecks the image and loader before erasing the app.

For supervised maintenance on stable power, add `--retry-until-success`
to remove both retry limits during transfer. Repeated erases wear flash.
Stop with Ctrl+C. Identity, image, erase and verification errors still
stop the operation. Keep the same board connected throughout recovery.

Each UDP datagram carries one complete bootloader request. Send INFO before BEGIN
and keep the same source address and port through COMMIT. The loader accepts
sequential writes and acknowledges a repeat of the last successful chunk.
CRC and peer tracking do not authenticate senders or firmware. Anyone with
access to this link could install firmware. Keep it isolated.
