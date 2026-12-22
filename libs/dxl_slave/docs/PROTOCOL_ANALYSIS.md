# DYNAMIXEL Protocol 2.0 in the Cyclo slave

These notes describe the [Cyclo implementation](../README.md). Use the
[board guide](../../../docs/first-read.md) for application addresses and
test packets. Product extensions and callback behavior are specific to Cyclo.

The RS-485 bus, internal UART and H5 management port use the same packet
format. See the [instruction table](#summary-table), [reply policy](#status-return-level)
and [timing rules](#timing-considerations).

## Physical Layer

### Serial Configuration
| Parameter | Value |
|-----------|-------|
| Data Bits | 8 |
| Stop Bits | 1 |
| Parity | None |
| Flow Control | None |
| Duplex | Half-duplex request and reply, including HAT channel 6 on direct UART |

### Supported Baud Rates

The UART speeds depend on the product and transport. The
[Cyclo table](../../cyclo_firmware_framework/src/cyclo_dxl_baud.c)
defines indices 0–8, including 4, 4.5 and 6 Mbps at indices 6, 7 and 8.
See the [index table and loader rules](../../../docs/updating.md#entry-and-speed).
A bridge and a device must agree on the rate for their shared UART.

### Device Addressing
| Address Range | Description |
|---------------|-------------|
| 0x00 - 0xFC | Valid device IDs (0-252) |
| 0xFD | Reserved (used in byte stuffing) |
| 0xFE | Broadcast ID (254) |
| 0xFF | Reserved (used in header) |

The slave matches its own ID and the broadcast ID. Configure unique IDs
on each multidrop bus.

### Half-Duplex Considerations

On RS-485, release the bus after the last stop bit and switch to receive
before the addressed device replies. Only one transmitter may drive the bus.

## Packet Structure

Fields appear in wire order. ID is the destination for instructions and
the responding device for ordinary status packets. Length and CRC are
little-endian. Length counts bytes from the instruction through the CRC,
including any [stuffing](#byte-stuffing). Add seven for the total wire size.

```text
Instruction   FF FF FD 00  ID  LEN_L LEN_H  INST     PARAMS...  CRC_L CRC_H
Status        FF FF FD 00  ID  LEN_L LEN_H  55 ERR   PARAMS...  CRC_L CRC_H
```

| Packet | Length for N parameter bytes after stuffing | Minimum wire size |
| --- | --- | --- |
| Instruction | N + 3 | 10 bytes |
| Ordinary status | N + 4 | 11 bytes |

## CRC-16 Algorithm

The [software calculation](../src/dxl_crc_sw.c) uses polynomial `0x8005`,
initial value zero, no input or output reflection, and no final XOR.
The accumulator shifts left. The low byte goes on the wire first.

For an ordinary packet, apply stuffing and update Length before computing
the CRC over all bytes from the first header byte through the last body
byte. On reception verify the transmitted bytes before removing stuffing.

The [software test](../test/test_crc.c) and
[STM32 provider](../hal/dxl_crc_stm32.c) use the same ID 1 Ping vector.

```text
Input      FF FF FD 00 01 03 00 01
CRC        0x4E19
Wire       FF FF FD 00 01 03 00 01 19 4E
```

---

## Byte Stuffing

For instructions and ordinary status packets, scan the body from the
instruction byte up to, but excluding, the CRC. Insert one `FD` after each
`FF FF FD` marker. The extra bytes count toward Length. The header,
reserved byte, ID, length and CRC bytes are outside the scan.

```text
Before stuffing   03 40 00 FF FF FD FD
After stuffing    03 40 00 FF FF FD FD FD
```

The receiver removes exactly one inserted byte per marker. An original
trailing `FD` survives. See the [packet helpers](../src/dxl_protocol.c).
Fast and Optimized combined status packets have fixed slots and omit
stuffing. Their instruction packets still use ordinary framing.

---

## Instruction Set

### Summary Table

| Opcode | Name | Broadcast Response | Parameters |
|--------|------|-------------------|------------|
| 0x01 | Ping | Yes (all respond) | None |
| 0x02 | Read | No | Address(2), Length(2) |
| 0x03 | Write | No | Address(2), Data(N) |
| 0x04 | Reg Write | No | Address(2), Data(N) |
| 0x05 | Action | No | None |
| 0x06 | Factory Reset | No | Option(1) |
| 0x08 | Reboot | No | None |
| 0x10 | Clear | No | Acknowledgement only |
| 0x70 | Optimized Sync / Bulk | Depends on subcommand | [Configuration and execution](../README.md#optimized-bulk-configuration) |
| 0x82 | Sync Read | Yes (ordered) | Address(2), Length(2), ID1, ID2, ... |
| 0x83 | Sync Write | No | Address(2), Length(2), [ID, Data...]... |
| 0x8A | Fast Sync Read | Yes (combined) | Address(2), Length(2), ID1, ID2, ... |
| 0x92 | Bulk Read | Yes (ordered) | [ID, Address(2), Length(2)]... |
| 0x93 | Bulk Write | No | [ID, Address(2), Length(2), Data...]... |
| 0x9A | Fast Bulk Read | Yes (combined) | [ID, Address(2), Length(2)]... |
| 0xA0 | Bootloader entry | No | Unicast only, no parameters |

### Ordinary commands

Use a unicast ID for maintenance. A broadcast reset can affect every
device without a reply. The [status return level](#status-return-level)
controls ordinary replies. Lengths below exclude stuffing.

| Command | Effect or reply | Request length | Status length on success |
| --- | --- | ---: | ---: |
| Ping | Returns model number (2 bytes) and firmware version (1 byte) | 3 | 7 |
| Read | Returns N bytes starting at the requested address | 7 | N + 4 |
| Write | Applies N bytes immediately | N + 5 | 4 |
| Reg Write | Stages N bytes until Action | N + 5 | 4 |
| Action | Applies pending writes | 3 | No reply |
| Factory Reset | Restores defaults according to the option below | 4 | 4 |
| Reboot | Restarts the device | 3 | 4 |

Factory Reset options are `0xFF` (reset all), `0x01` (retain ID) and
`0x02` (retain ID and baud rate).

#### 0x10 - Clear

The [generic handler](../src/dxl_commands.c) acknowledges Clear according
to the reply policy. It does not clear a position accumulator or hardware
faults. A control-table backup opcode is defined for other models, but
Cyclo has no generic backup handler. Use the product's calibration procedure.

#### 0x70 - Optimized Sync and Bulk

The Cyclo extension stores a group layout before executing shorter requests.
[Setup and execution](../README.md#optimized-bulk-configuration) describe
the parameter format. For timing, see [Return Delay Time](#return-delay-time).

#### 0xA0 - Bootloader entry

The [application handler](../src/dxl_commands.c) ignores broadcasts.
Address one device with no parameters. The board must supply an entry
callback. See [updating and recovery](../../../docs/updating.md).

### Sync and Bulk commands

Send group requests to the broadcast ID. Sync uses a shared address and
data length D. Bulk specifies an address and length Dᵢ for each device.
For N devices, the request Length field before stuffing is:

| Request | Length |
| --- | --- |
| Sync Read / Fast Sync Read | 7 + N |
| Sync Write | 7 + N × (1 + D) |
| Bulk Read / Fast Bulk Read | 3 + 5 × N |
| Bulk Write | 3 + 5 × N + sum of Dᵢ |

Only listed devices reply to reads, in **request order**. Each waits for
its predecessors. Ordinary reads return one status packet per device.
Group writes return no status packet.

### Fast Sync Read and Fast Bulk Read

The first reader sends the header with ID `0xFE`. Each reader appends
one slot. The combined status packet omits stuffing.

```text
Prefix    FF FF FD 00 FE LEN_L LEN_H 55
Slot i    ERR_i ID_i DATA_i... CRC_L CRC_H
```

Each CRC covers the packet from the first header byte through that slot's
data, including all preceding CRCs. The last CRC covers the whole response.
Length is 1 + 4 × N + the sum of all data lengths (N × D for Fast Sync Read).

## Error Handling

### Error Byte Structure

The alert bit is independent of the seven-bit error code. Code zero means no instruction error.

| Bit | Value | Name | Description |
|-----|-------|------|-------------|
| 7 | 0x80 | Alert | Hardware error present (check Hardware Error Status) |
| 6-0 | 0x00-0x7F | Error Number | Specific error code |

### Error Codes

| Code | Name | Description |
|------|------|-------------|
| 0x01 | Result Fail | Failed to process the instruction |
| 0x02 | Instruction Error | Undefined or unsupported instruction |
| 0x03 | CRC Error | CRC mismatch |
| 0x04 | Data Range Error | Data value outside valid range |
| 0x05 | Data Length Error | Data length mismatch |
| 0x06 | Data Limit Error | Data exceeds limit value |
| 0x07 | Access Error | Read/Write not permitted for address |

### Error Response Behavior

A complete addressed packet with a bad CRC can receive a CRC error status.
Broadcast CRC errors receive no reply. The DMA receiver also discards
a rejected span before attempting a reply or executing the command.
See the [streaming and DMA paths](../src/dxl_slave.c).

---

## Broadcast Behavior

See the [instruction table](#summary-table) for replies. An absent reply
does not prove that a broadcast had no effect.

### Status Return Level

The [ordinary response policy](../src/dxl_internal.h) uses these levels.

| Level | Description |
|-------|-------------|
| 0 | No Status Packet returned (except Ping) |
| 1 | Ping and Read |
| 2 | All ordinary unicast requests except Action |

Addressed bootloader entry requires a reply regardless of the level.
Group reads have their own ordering and response rules.

---

## Timing Considerations

### Return Delay Time

Cyclo stores the ordinary return delay at control-table address 9 in units
of 2 µs. A value of 250 requests 500 µs. The
[dispatcher](../src/dxl_slave.c) treats group requests separately.

| Request | Delay source |
| --- | --- |
| Ordinary unicast Read | Control-table return delay |
| Fast Sync Read / Fast Bulk Read | No control-table delay |
| Optimized setup acknowledgements | Control-table delay can apply |
| Optimized Read | No control-table delay or per-request delay field |
| Optimized Read After Write | Two little-endian bytes after the write payload, in µs |

Read After Write measures the requested delay from the receive timestamp.
If processing passes the deadline, the device can proceed immediately.
A follower must still wait for its predecessors. The requested delay
does not guarantee a particular first-byte time on the wire.

### Timeouts

The [default parser settings](../include/dxl_slave.h) distinguish a stale
partial packet (2 ms), an inactive ordered status wait (2 ms) and a gap
while consuming Fast response residue (500 µs). These are inactivity
limits. They do not cap the requested Read After Write delay.

For an 8N1 UART, one byte takes ten bit times. A host deadline also needs
to cover turnaround, processing, any requested delay and all response
fragments. Use the actual stuffed wire length for ordinary packets.

---

## Implementation and buffer sizes

Both receive paths dispatch validated frames. The [request lifetime
rules](../README.md#request-lifetime) cover borrowed DMA views, parser
ownership and deferred work. [Status sizing](../README.md#sizing-a-status-packet)
explains buffer limits, including worst-case stuffing. Use the product
build's link map for flash and RAM usage.

## Control Table Structure

Addresses are byte offsets. The [first read guide](../../../docs/first-read.md)
lists the shared identity registers and links each board to its own table.
Address permissions, indirect mappings and persistence belong to the
product. Check the model before interpreting any product-specific bytes.

---

## References

- ROBOTIS e-Manual: https://emanual.robotis.com/docs/en/dxl/protocol2/
- Dynamixel SDK: https://github.com/ROBOTIS-GIT/DynamixelSDK
- Protocol 2.0 Packet Structure: https://emanual.robotis.com/docs/en/dxl/protocol2/#instruction-packet
