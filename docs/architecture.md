# Source layout

Start in `products/<product>`. Each product owns its application startup,
interrupts, linker scripts and bootloader port. `boards/` selects PCB
configuration at build time. The [Makefile](../Makefile) lists supported targets.

| Directory | Responsibility |
| --- | --- |
| `libs/bootloader` | Packet framing, transaction state, flash bounds, metadata and verification |
| `libs/dxl_slave` | DYNAMIXEL parser, control-table access, status packets and group requests |
| `libs/cyclo_firmware_framework` | Shared scheduling, baud table, DMA ring, persistence and snapshot helpers |
| `libs/imu_*` and `libs/icm426xx_imu` | Sensor, calibration, estimator, sample pipeline and host tests |
| `platform/stm32h5` | Common H5 startup, system initialization, [newlib heap](../platform/stm32h5/Core/Src/sysmem.c) and DMA channel access |
| `third_party` | STM32 device packages, CMSIS and HAL selections |
| `tools` and `tests` | IMU manifest generator, host SDK, cross-product checks |

The [DYNAMIXEL slave](../libs/dxl_slave/README.md) owns the frame after
the transport releases RX storage. Board callbacks provide the table view
and apply product policy. The [H5 DMA adapter](../platform/stm32h5/Core/Inc/stm32h5_dma_channel.h)
provides channel register access. Each driver manages its own buffers.

## DYNAMIXEL Hub on HAT H5

The two H5 applications differ in the retained application identifier. The
two boot images are identical. The USB stack and runtime support live in
`common/`. The app and bootloader supply their own CDC callbacks.

The [bridge engine](../products/k1_hat_h5/app/Ethernet/bridge_engine.c)
services six UARTs in rotating order. Channels 1–5 use external RS-485
transceivers. Channel 6 uses UART7 directly. All six use the same DMA,
socket state machines and fault reporting.
The W5300 owns Ethernet sockets. Each channel tracks its own RX progress,
TX buffer lifetime and outstanding SEND. A datagram boundary need not be a
DYNAMIXEL packet boundary. Do not reuse DMA-owned data until completion.
The [USB bridge](../products/k1_hat_h5/app/Core/Src/cdc_dxl_bridge.c)
builds a list of selected UARTs when the channel mask changes. A line-coding change
waits for the queued TX boundary before applying the new UART speed.
The dedicated service port is 5008. The application can request a reboot to
the loader over Ethernet. The H5 v1 loader supports native USB and [UDP port 5008](flashing.md#h5-ethernet-maintenance) by default.

The H5 app and UDP loader derive the same locally administered MAC address
from the MCU UID. Update any DHCP reservations when migrating from a fixed
MAC. Give each board a distinct static IP before sharing a network.
USB and Ethernet share the same H5 control table and reset handlers.
The common persistence service commits ID, bus baud rate and return delay
together. Network settings use one hub record. A write that changes both
groups stages the previous and next network images in that record, then
commits the common settings to select the new image. Separate requests
commit independently.

With the network ready and Ethernet in control, a pass through
[net_app_run](../products/k1_hat_h5/app/Ethernet/net_app.c) handles
management before and after one pass over the six channels.
USB maintenance owns the UARTs while
active. A USB route switch requires a closed data port, no outstanding
transfers and an idle line on both sides. The current route must drain
its received data. Bytes that arrived on the unselected route have no
consumer and are discarded when its DMA ring is reset on acquisition.
They cannot become the first response of the next session.

The [main loop](../products/k1_hat_h5/app/Core/Src/main.c) reports
completion of USB mode selection, network work, CDC forwarding, local DXL
and fault logging to the watchdog. The binary VCP carries no text logs.

[Control table](../products/k1_hat_h5/app/Core/Inc/hub_settings.h) ·
[Bridge tests](../products/k1_hat_h5/tests/)

## HAT fault history

H5 and C5 share a [persistent fault log](../libs/persistent_fault_log).
Each keeps a 12-byte index per flash page in RAM. Boot validation builds
the index. Completed writes advance it, and erase completion marks a page
available. Publishing the latest record normally reads one 64-byte slot.
The reader validates the sequence, commit marker and CRC through the
ECC guard. If the slot is empty or damaged, the reader searches the log.

## HAT C5

REV05 uses the PB12/PB13 modification and REV07 uses PB5/PB6 on J22.
The [profiles](../products/k1_hat_c5/boards/) select the GPIO setup and
application identifier. Both revisions start Remote2 on UART5 at boot and
ignore the old EEPROM enable flag. CT 1856 is read-only and always 1.
CT 1857 reports the applied policy and CT 1858 reports the actual driver
state (0 starting, 1 ready, 2 unavailable). The legacy save state, saved
enable and reboot flag at CT 1859–1861 read 0, 1 and 0. The configuration
bit (0x10) at CT 1602 is clear.

CT 1858 reports 2 while passthrough owns UART5 or the driver is recovering.
It returns to 1 when CRSF reception resumes. This indicates driver readiness,
not a radio link. Check the frame age and flags before using channel values.
Remote2 supplies monitoring data. Only the physical E-stop and Remote1
can request a stop through this service.

Both C5 images drive PB15 (RC_ESTOP) low before CMSIS SystemInit.
The bootloader resets USART2 separately to keep GPIOB driven during
handoff. Only the application enables the output after checking both
stop sources. The pin level during hardware reset depends on the board.

Remote1 channel 12 at or above 1800 latches STOP. A valid Remote1 frame
at or below 1200 clears that latch. The C5 restores the latch from
`TAMP_BKP4R` after a reset if the backup domain retained its contents.
With a cleared backup domain and both physical switches released, the
C5 allows actuator power even when no remote is connected. Do not rely
on the remote latch across loss of backup power.

Both boards use exactly the same C5 loader and retain distinct applications.
The shared loader board name does not identify a PCB revision.

The [C5 DXL service](../products/k1_hat_c5/app/App/Src/services/c5_dxl_boot_service.c)
tracks addressed requests and publishes packet and error counts.
[USART2 RX block tracking](../libs/dxl_stm32_uart_lpdma/README.md#full-duplex-block-tracking)
detects a full unread lap even when the producer and consumer positions
match. CT 96 counts confirmed discarded windows. CT 380 counts discarded
bytes modulo 2³². CT 384 and 386 report the last unread and discarded
lengths, clipped to 65,535. CT 388 and 390 report the head and tail.
CT 88 includes USART line errors, DMA transfer faults and unresolved reloads.
Link health counts each loss once. The detailed profile takes its UART snapshot
during status publication.

Ordinary, Fast and Optimized reads share the C5 table view. Only the
requested Indirect Data slots are resolved. A slot can refer to addresses
1–511 or 1472–1863. Zero leaves it unmapped. This lets a mapped read
include upper registers without permitting recursive mappings.

### Chest LEDs

In automatic mode the [C5 LED service](../products/k1_hat_c5/app/App/Src/services/led_service.c)
shows the first applicable row. STOP overrides every display mode. The
[status policy](../products/k1_hat_c5/app/App/Src/services/k1_status_policy.c)
keeps the one-second display delay for battery overcurrent. Only Remote 1
(personal) contributes to the radio indications.

| State | Color | Pattern |
| --- | --- | --- |
| Physical or Remote 1 STOP | Red | 2 Hz, bright / dim |
| Battery fault reported by the BMS | Yellow | 2 Hz, bright / dim |
| Local C5 DYNAMIXEL transport fault | Purple | 2 Hz, bright / dim |
| Remote 1 signal lost after connection | Magenta | 2 Hz, bright / dim |
| BMS communication lost | Yellow | 0.5 Hz, on / off |
| Bootloader entry pending or passthrough pending or active | Blue | 1.4 s breathing cycle |
| Waiting for the first Remote 1 signal | Magenta | 0.5 Hz, on / off |
| Waiting for the controller or connection timed out | White | One-way sweep |
| Normal operation | Cyan | Two pulses every 2 s |

Fast alerts keep the color visible for the entire cycle. All active LEDs
alternate between 255 and 48 on an 8-bit scale every 250 ms, before the
brightness setting is applied. Slow alerts turn on for 1 s and off for 1 s.

[Control table](../products/k1_hat_c5/app/App/Inc/dxl/k1_dxl_ct.h) ·
[Board tests](../products/k1_hat_c5/app/test/)

## Cyclo IMU H5

[REV07](../products/cyclo_imu_h5/boards/rev07/PINMAP.md) supplies a 32 kHz
sensor clock. SPI DMA feeds the sample pipeline. The foreground scheduler
coordinates acquisition, estimation, calibration, control-table publication
and DYNAMIXEL work. The FIFO gap recorder owns its counters and publishes
through the caller's bounded control-table writer. The IMU
[platform](../products/cyclo_imu_h5/platform/) is shared by both images.

Follow the sample through the [sensor clock](../products/cyclo_imu_h5/app/App/Src/services/icm_sensor_clock.c),
[validity checks](../products/cyclo_imu_h5/app/App/Src/services/icm_sample_evidence.c),
[coordinate frames](../products/cyclo_imu_h5/app/App/Src/services/icm_sample_frame.c)
and [calibration transitions](../products/cyclo_imu_h5/app/App/Src/services/icm_sample_calibration.c).
The [VQF library](../libs/imu_vqf/README.md) owns filter state and coefficients.

To trace a sample in [main.c](../products/cyclo_imu_h5/app/Core/Src/main.c),
start at `imu_sample_job_advance` for freshness checks and processing stages.
`imu_sample_job_commit` accepts the result. `realtime_snapshot_publish`
calls [icm_realtime_pack](../products/cyclo_imu_h5/app/App/Src/control_table/icm_realtime_pack.c)
to encode the sample for the control table.

[Control table](../products/cyclo_imu_h5/app/App/Inc/control_table/icm_dxl_ct.h) ·
[Timeline tests](../products/cyclo_imu_h5/app/test/integration/README.md)

## Reading the application control tables

[First read from a Cyclo board](first-read.md) lists the application models,
link settings, byte offsets and sensor units. It includes unicast packets
for all three products and a serial IMU example using the host SDK.
The [XML and model files](../README.md#control-tables) cover the public
registers. See the product links above for the full layouts.

See [USB channel selection](first-read.md#select-h5-usb-channels) for the H5 mask and migration procedure.

C5 accepts only index 8 (6 Mbps) at address 8 in the application.
The IMU accepts writes to the gyro LPF cutoff at 182 but always
reads back zero in the production VQF build. Its indirect address slots
accept targets below 384, subject to the protected register checks.

[Bootloader negotiation](updating.md#entry-and-speed) uses the same speed
indices without rewriting application settings.

## Adding a target

Add a profile for wiring or defaults within an existing product. For a
different application or memory map, add a product with explicit app and
bootloader build targets. Extend the root board list, image checks, host
identity checks and documentation. Link implementation files directly.
Keep mutable state owned by one module and use a callback or an explicit
parameter at the boundary.

## H5 bridge registers

Channel numbers start at 1. Bit 0 in each mask corresponds to channel 1.

| Address | Meaning |
| --- | --- |
| 34–39, 40–51, 54–59 | Saved protocol, port and baud index per channel |
| 60–65 | Applied baud index, or 255 for a non-table USB rate |
| 66, 67 | Baud change pending mask and USB ownership flag |
| 68–69 | Requested and applied VCP channel masks (1–63, default 31) |
| 70–71 | Selection state and last error |
| 72–79 | Successful change and rejection counts (two u32 values) |
| 80–599 | Profile v1 header and six 84-byte records |
| 620–639 | Control CDC diagnostics |
| 768–771 | Status version 1, busy mask, applied UDP mask and pending socket configuration mask |
| 772–795 | Six 32-bit counters for rejected UDP source changes |

The updater checks the profile header and status version before writing any channel settings.
Install the matching H5 application before using the managed route.

Read the 16-byte header at 80 first. Check the four ASCII bytes `BPRF`,
version 1 (u16 at 84), channel count 6 (88) and record size 84 (89).
The first record starts at the u16 address at 90. The XML exposes each
record as a read-only byte array. Offsets below are relative to
`96 + 84 × (channel − 1)`. Multi-byte values are little-endian.

| Offset | Type | Field |
| --- | --- | --- |
| 0 | u32 | Timing sample count |
| 4–31 | 7 pairs of u16 | Average and peak µs for total, Ethernet to TX, TX wire, reply wait, RX to Ethernet, receive and send |
| 32, 36, 40, 44 | u32 | TX busy skips, RX overflow, UART errors, RX DMA rearms |
| 48, 52 | u32 | Bytes submitted to UART TX and bytes forwarded from UART RX |
| 56, 60 | u32 | Receive and send failures |
| 64, 68, 72 | u32 | TX DMA errors, TX timeouts, ambiguous network sends |
| 76 | u32 | UART rate in bps |
| 80, 81, 82 | u8, u8, u16 | Protocol (0 TCP, 1 UDP), TX DMA state, port |

Timing fields can be zero with detailed profiling disabled. A read at
94–95 returns the saturated USB TX error count. A separate one-byte
nonzero write to 94 resets bridge and service socket statistics.
