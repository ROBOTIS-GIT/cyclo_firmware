# STM32 bootloader

`libs/bootloader` contains the board-independent core used by the K1 HAT and
Cyclo IMU bootloaders. Board projects provide startup code, UART or USB glue, flash
erase/program/read hooks, cache handling, linker scripts, and EEPROM metadata
access.

The parser checks the CRC and uses fixed-size buffers without heap allocation.

## Boot Modes

Every supported board starts at the bootloader flash base after reset.

Normal reset flow:

1. Initialize clocks, flash/EEPROM access, and the board transport.
2. Wait for raw byte `O` on the board transport for the board timeout.
3. If `O` is received, echo `O` and stay in bootloader protocol mode.
4. If no `O` is received, validate app metadata and vector table.
5. Jump to the app only when metadata, CRC32, stack pointer, and reset handler
   are valid.
6. Stay in bootloader mode if the app is missing or invalid.

Application-requested entry flow:

1. Running app receives normal Dynamixel instruction `0xA0`.
2. App sends a normal DXL OK status response.
3. App writes a retained RAM entry request and resets.
4. The loader consumes the retained request. UART and USB sessions wait
   for `RUN_APP` and successful app validation.
5. With [H5 UDP maintenance](../../docs/flashing.md#h5-ethernet-maintenance)
   enabled and USB disconnected, the loader listens on UDP 5008. After
   30 seconds of inactivity it restarts a valid app or releases a locked
   session for recovery if the app is invalid.

The retained request format is defined in `include/bootloader_entry.h`. Current
fixed request addresses are:

```text
K1 HAT C5                 0x2000FFF0
HAT H5 and Cyclo IMU H5   0x2003FFF0
```

The app and bootloader linker scripts reserve this 16-byte area by shortening
the primary RAM region so stack/data cannot overwrite it.

## Bootloader Protocol

Bootloader packets use Dynamixel Protocol 2.0 framing with reserved byte `0x0B`:

```text
FF FF FD 0B ID LEN_L LEN_H INST PARAMS... CRC_L CRC_H
```

The normal application DXL protocol uses reserved byte `0x00`. The different
reserved byte lets the downloader distinguish app traffic from bootloader
traffic.

Instructions:

```text
0x40 INFO
0x41 BEGIN
0x42 WRITE
0x43 VERIFY
0x44 COMMIT
0x45 ABORT
0x46 RUN_APP
0x47 SET_BAUD (optional UART negotiation)
0x55 STATUS
```

Status packets use the same `0x0B` reserved byte. The first status parameter is
the bootloader result code:

```text
0x00 OK
0x01 BAD_PACKET
0x02 BAD_CRC
0x03 BAD_ADDRESS
0x04 BAD_LENGTH
0x05 FLASH_ERROR
0x06 VERIFY_FAILED
0x07 APP_INVALID
0x08 BUSY
```

Firmware download flow:

1. `INFO` reads the board name, app range, flash program unit, preferred chunk size,
   current app metadata, supported baud indices, active index and MCU UID.
2. `BEGIN` invalidates `BOOT/APP_VALID`, records expected size/CRC/version, and
   erases only the app region.
3. `WRITE` programs chunks by app-base-relative offset and checks each chunk
   CRC32.
4. `VERIFY` recomputes the full app CRC32 and validates the vector table.
5. `COMMIT` writes boot metadata and marks the app valid.
6. `RUN_APP` validates again, deinitializes USB/interrupt state, sets VTOR/MSP,
   and jumps to the app reset handler.

## Board Port Contract

Each board bootloader builds a `bl_config_t` with:

- board name and MCU UID
- supported baud indices, entry index and transport callbacks
- app flash base and max size
- the physical application erase unit, independent of the program unit
- valid RAM range for vector validation
- flash program unit, erase unit, and preferred chunk size
- flash `erase`, `program`, `read`, and cache-invalidate hooks
- boot metadata `get/put` hooks backed by unified EEPROM

Board bootloaders also provide:

- a UART, USB CDC or optional H5 UDP transport feeding the shared packet parser
- a `RUN_APP` path that waits for TX completion, resets into app-jump mode, and
  then jumps only after validation
- linker-script protection for the retained boot-entry request

`BEGIN` validates the application range, rounds its requested image size up
with checked arithmetic to `app_erase_unit`, and rejects a zero, misaligned, or
partition-incompatible erase configuration before invalidating application
metadata. The board erase hook receives only that bounded physical range. No
shared-core default erase geometry or silent fallback is permitted.

## Application Contract

Applications that want downloader-triggered entry must:

1. Register a `dxl_slave` bootloader-entry callback.
2. On instruction `0xA0`, let `dxl_slave` send OK first.
3. Write the retained RAM request with `bl_entry_request_write(...)`.
4. Delay briefly for TX completion.
5. Reset with `NVIC_SystemReset()`.

## Host Tests

Run:

```sh
make -C libs/bootloader test
```

This covers packet handling, update flow, retained boot-entry request helpers,
and VCP transport behavior.

## Recovery address and identity

Version 1 accepts only unicast ID 1. The saved application ID still selects
the running application for entry and for readback after RUN_APP.
INFO appends the 12-byte MCU UID after the baud metadata and optional
challenge echo, in increasing memory address order. BEGIN must append
the same UID after the size, CRC32, version and optional challenge.
The loader rejects a missing or mismatched UID before metadata changes
or erase. The UID identifies the MCU and does not authenticate the sender.

## Baud negotiation

Wire protocol v1 appends a little-endian 16-bit
supported CT baud-index mask and one active index after the INFO board name.
All five board profiles advertise `0x01ff` (indices 0–8). The initial
index is 2 (115200 bps). See [speed table](../../docs/updating.md).
HAT C5 and IMU H5 change the UART speed. HAT H5 checks the configured
USB CDC line coding on the challenge and before negotiated BEGIN.
USB bus speed is unchanged.

1. At the entry speed, read INFO and validate the target, layout and capability.
2. Send unicast SET_BAUD with one index byte. Its status echoes the index at
   the old speed. Only after UART transmission complete does the device retune.
3. Change the host link. With H5 VCP mask 32, changing the open data CDC
   port's line coding requests the physical UART7 change. Send unicast INFO
   with four fresh challenge bytes. Following the mask and active index, its
   response echoes those four bytes. Check ID, target, layout, rate and challenge.
4. Negotiated BEGIN takes the existing 12 bytes followed by the four challenge
   bytes. A wrong token, ordinary BEGIN at high speed, or negotiated BEGIN at
   entry speed is rejected before app metadata or erase. BEGIN requires the UID
   suffix at both speeds (24 or 28 bytes total).

A failed speed probe does not start a transfer. Each target restores its entry
index after 3 seconds without valid packet traffic before a transfer. A pure
probe explicitly requests index 2 and reads INFO again. After BEGIN, reset is
the recovery path if the connection is lost. An interrupted application
transfer can require reinstalling the application.

First installation of this bootloader requires a board-specific factory or
SWD procedure. This update protocol writes the application slot.
