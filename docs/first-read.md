# First read from a Cyclo board

Use the running application and a DYNAMIXEL Protocol 2.0 client. The examples
only send Ping and Read. Stop other traffic on the selected bus and use one
known unicast ID. If two devices have the same ID, isolate the target first.

## Choose the endpoint

| Application | Model number | Where to send a request | First status read (address, byte count) |
| --- | ---: | --- | --- |
| [K1 HAT H5](../products/k1_hat_h5/app/Core/Inc/hub_settings.h) | 210 | Hub management, UDP 5008 | `54, 6` for all six channel baud indices |
| [K1 HAT C5](../products/k1_hat_c5/app/App/Inc/dxl/k1_dxl_ct.h) | 213 | H5 channel 6, UDP 5006 by default | `70, 14` for hardware errors, uptime and packet counters |
| [Cyclo IMU H5 REV07](../products/cyclo_imu_h5/app/App/Inc/control_table/icm_dxl_ct.h) | 6040 | RS-485 adapter or the external HAT port wired to the IMU | `70, 238` for hardware errors, sample, timing and validity in one reply |

The H5 defaults to `192.168.200.200`. Channels 1–6 default to UDP
5001–5006. Check the deployed IP, channel and port settings first. For
Ethernet tests, leave the HAT USB maintenance connection disconnected.
Send one request per datagram. On bridged channels a response may span
multiple datagrams. Assemble the packet and check its length and CRC.

The three apps default to ID 1 and baud index 8 (6 Mbps). Saved values can
differ. Each UART must match the attached device. See the
[baud index table](updating.md#entry-and-speed) for other rates.
The [H5 management socket](../products/k1_hat_h5/app/Ethernet/service_sock.h)
is independent of the six UART rates.

## Confirm the application

1. Ping the selected ID. Check the model number before using product-specific
   addresses. A HAT model number alone cannot distinguish REV05 from REV07.
2. Read 10 bytes starting at address 0. Model number is at 0–1, firmware
   version at 6, ID at 7, baud index at 8 and return delay at 9 (2 µs per
   count). Numeric fields are little-endian. H5 IPv4 fields at 20, 24 and
   28 use network octet order. All five builds start at FW1.
3. Use the first status read in the table. For C5, the flags at 70 indicate
   BMS (bit 0) and DYNAMIXEL transport (bit 1) faults. Uptime in ms, RX
   packets and TX packets are unsigned 32-bit values at 72, 76 and 80.

These complete requests are for **ID 1 only**. If the ID changes, let the
client regenerate the CRC.

| Request | Bytes in transmission order |
| --- | --- |
| Ping | `FF FF FD 00 01 03 00 01 19 4E` |
| Read identity | `FF FF FD 00 01 07 00 02 00 00 0A 00 22 E1` |
| HAT H5 link speeds | `FF FF FD 00 01 07 00 02 36 00 06 00 28 71` |
| HAT C5 status | `FF FF FD 00 01 07 00 02 46 00 0E 00 3C 81` |
| IMU status and sample | `FF FF FD 00 01 07 00 02 46 00 EE 00 30 C1` |

## Select H5 USB channels

The H5 app exposes two CDC ports. Use interface 00 for H5 control and
interface 02 for the selected UARTs. USB takes ownership of the bridge
while connected. Disconnect USB to return to Ethernet.

1. Close the data port. On the control port, verify model 210, USB ownership
   (67 = 1) and **Bridge Status Version** (768 = 1). Verify the
   [profile header](architecture.md#h5-bridge-registers) at 80 before writing.
2. Write one byte at 68 using DYNAMIXEL Write on the control port. Use the
   mask below. The SDK CLI restricts named writes, so use a Protocol 2.0
   client for this operation.
3. Read 68–71. Both masks must match the request, with state and error
   zero. A rejected change keeps the previous selection. Check the error
   at 71 and drain pending traffic before retrying.
4. Open the data port at the desired speed. The line rate applies to all
   selected UARTs. Use a single channel for updates or duplicate device IDs.
   USB disconnect restores the saved UART rates and the default mask.

| Channel | UART | Default UDP port | Mask (decimal) |
| --- | --- | ---: | ---: |
| 1 | UART9 | 5001 | 1 |
| 2 | USART3 | 5002 | 2 |
| 3 | UART4 | 5003 | 4 |
| 4 | UART5 | 5004 | 8 |
| 5 | USART6 | 5005 | 16 |
| 6 | UART7 | 5006 | 32 |

Combine bits to select multiple channels. For example, 5 selects channels
1 and 3, 31 selects the five external ports (default), and 63 selects all
six. Mask 1 selects only channel 1. Zero and values above 63 are rejected.
See [H5 bridge registers](architecture.md#h5-bridge-registers) for diagnostics.

## Decode the REV07 IMU

FW1 uses control-table schema 1. The schema identifies the layout
in the build manifest. Address 6 reports the application version.
The addresses below are absolute. Subtract 70 to index the returned data
of the example read, after removing packet framing and stuffing.

| Address | Type | Meaning |
| --- | --- | --- |
| 70 | u8 | Hardware error flags |
| 80 | u32 | Low 32 bits of the integration end time in µs |
| 84, 88, 92 | i32 × 3 | Angular velocity XYZ in rad/s, divide by 2²⁰ |
| 96, 100, 104 | i32 × 3 | Specific force XYZ in m/s², divide by 2²⁰ |
| 108, 112, 116, 120 | i32 × 4 | Quaternion WXYZ, divide by 2³⁰ |
| 124 | u32 | Sensor sample count |
| 260, 264, 272 | u32, u64, u32 | Output sequence, integration end time in µs, interval in ns |
| 300, 304 | u32, u32 | Current validity flags and latched faults |

Check the hardware error byte and validity flags before using the values.
Bit 7 marks valid angular increments, bit 8 velocity increments and bit 3
valid attitude. Both rates need a nonzero interval. An invalid rate can read
as zero. Bit 6 marks relative yaw. Use the output sequence to detect repeats.

The [sample publisher](../products/cyclo_imu_h5/app/App/Src/control_table/icm_realtime_pack.c)
reports the angular increment divided by the interval in seconds, minus the
online gyro bias estimate used for that VQF propagation step. The delta angle
at 276–287 retains the original increment. Do not subtract the bias again
from the angular velocity at 84–95. Specific force includes the effect of
gravity at rest.

Both vectors use body axes (X forward, Y left, Z up) with the active mounting
correction applied. The scalar-first Hamilton quaternion rotates those body
vectors into the [world frame](../libs/imu_core/include/imu_core_frame.h)
(X east, Y north, Z up). Relative yaw does not establish a compass heading.

## Read one IMU sample over a serial adapter

From the repository root, run `npm --prefix tools/sdk ci` and
`npm --prefix tools/sdk run build`. Substitute the adapter path and the
IMU's saved ID and baud rate. This example uses a direct RS-485 connection.

```sh
node --input-type=module - /dev/ttyUSB0 1 6000000 <<'JS'
import { DynamixelClient, NodeSerialTransport, PacketSession } from './tools/sdk/dist/index.js';

const [path, id, baud] = process.argv.slice(2);
const session = new PacketSession(new NodeSerialTransport({ path, baudRate: Number(baud) }));
const imu = new DynamixelClient(session, Number(id));
await session.open();
try {
  const info = await imu.ping();
  console.log(info);
  if (info.modelNumber !== 6040 || info.firmwareVersion !== 1) {
    throw new Error('This example expects Cyclo IMU H5 FW1');
  }
  const data = Buffer.from(await imu.read(70, 238));
  const flags = data.readUInt32LE(300 - 70);
  const dtNs = data.readUInt32LE(272 - 70);
  const vector = (addr, n, bits) => Array.from({ length: n },
    (_, i) => data.readInt32LE(addr - 70 + 4 * i) / 2 ** bits);
  console.log({ hardwareError: data[0], flags, faults: data.readUInt32LE(304 - 70),
    sequence: data.readUInt32LE(260 - 70), dtNs });
  if (data[0]) throw new Error('Inspect hardware error flags before using this sample');
  if (dtNs && (flags & (1 << 7))) console.log('rad/s', vector(84, 3, 20));
  if (dtNs && (flags & (1 << 8))) console.log('m/s²', vector(96, 3, 20));
  if (flags & (1 << 3)) console.log('WXYZ', vector(108, 4, 30));
} finally {
  await session.close();
}
JS
```

If Ping fails, check the route, saved ID and UART speed. If Ping succeeds
but Read times out, check the Status Return Level at the device using a
known working configuration. Keep the saved settings and calibration intact
while diagnosing the connection.
