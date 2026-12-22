# Dynamixel Protocol 2.0 Slave Library

An embedded C library for implementing Dynamixel Protocol 2.0 slave devices.

The core stores protocol state in caller-owned structures. Buffer sizes and
optional extensions depend on the board build. The Linux example uses its
own HAL for local development.

## Directory Structure

- `include/` contains the public API and `src/` the protocol implementation.
- `hal/` contains transport adapters.
- `examples/`, `test/` and `docs/` contain examples, host tests and notes.

[sources.txt](sources.txt) lists the core translation units for both Make and
CMake. Select the platform CRC provider separately. Keep transport state,
receive parsing and combined replies in `dxl_slave.c`, ordinary status jobs in
`dxl_status.c`, instruction handling in `dxl_commands.c` and device setup in
`dxl_device.c`. Headers under `src/` are private to this library.

## Request lifetime

The DMA and streaming parsers both hand verified, unstuffed frames to
`dxl_slave_dispatch_owned`. The DMA path copies a borrowed view before
`rx_consume` because the transport can reuse it immediately. A split frame
already in `rx_packet.data` does not need another copy. Streaming reads
stop at the length field and frame end, respecting the caller's byte
budget. This keeps a following response in the transport until dispatch
has selected its owner. Background dispatch owns its queued bytes and
preserves the original receive timestamp.

RX backends with a borrowed view or peek callback must implement
`bool rx_consume(dxl_hal_t *, uint16_t)`. Return true only after committing
the entire inspected span. Return false if the span expired, and withhold
any discontinuous stream until the board has reset its parser. A rejected
command cannot trigger a write or a CRC reply. A rejected predecessor span
cancels the pending combined response. The ordinary `read` path likewise
returns zero if its copy could not be committed.

Optimized commands use the validated parameter span for the duration of
the call. Use `request_cb` to count addressed instructions (including
broadcasts) without forcing full packet dispatch. A queued replay does not
notify it twice. The event callback receives a borrowed packet, valid
only until it returns. Do not retain it or re-enter the parser.

Use `dxl_slave_get_rx_packet()` to access the received packet.

Only an explicit fallback permits generic dispatch. A failed status send
after an applied write must never repeat that write.

An Optimized follower can reuse its predecessor IDs and lengths. A Fast
chain, a setup acknowledgement using that storage or a new read setup
invalidates the layout. Each response gets fresh data and CRC state.
For unstuffed combined replies, the sender checks ownership before
capturing mutable data into the payload at byte offset 10 (first) or 2
(follower). A provider that fails midway yields a zero-filled slot with
an error. Timer-based capture still uses its own deadline snapshot.
A control-table callback writes directly to reserved packet storage. If that
storage is busy, packet handlers return `DXL_ERR_RESULT_FAIL` before calling
the reader. Normal replies use the other buffer for byte stuffing.
See [dispatch tests](test/test_opt_dispatch.c) and
[group tests](test/test_fast_sync_opt.c).

### Sizing a status packet

A normal status with `n` parameters needs 11 framing bytes and up to
`floor((n + 1) / 3)` additional bytes for stuffing. A marker can start at
the error byte. A 1,013-byte read can therefore exceed 1,024 bytes on the
wire even though the request and the unescaped reply fit.

The product builds set `DXL_TX_BUFFER_SIZE=DXL_MAX_STUFFED_STATUS_SIZE` for
both status slots and size the transport accordingly. Use the same defines
in every translation unit that sees `dxl_slave_t`. A standalone build keeps
the compact default. To fit a smaller TX buffer, choose a parameter limit
whose `DXL_STATUS_WIRE_BOUND(n)` fits that buffer. Receivers also need
space for the escaped packet. RX capacity, parameter limits, and the Fast
and Optimized slot limits remain independent of the stuffing allowance.

## Building

Run from `libs/dxl_slave`. The Make tests and the CMake tests use separate
output directories.

```sh
make test
cmake -S . -B build/cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build/cmake -j4
ctest --test-dir build/cmake --output-on-failure
```

## Usage

[The Linux example](examples/simple_servo.c) shows how to attach a transport,
register callbacks and provide storage for the control table. See the public
headers for [device](include/dxl_slave.h) and [table](include/dxl_control_table.h)
APIs. With no argument, `build/simple_servo` uses an idle mock transport.
The [example test](test/test_simple_servo.py) runs the same executable on a
private pseudo-terminal and checks Ping, Read, Write, Reboot and Factory Reset.
Run it from this library directory with `make test` and Python 3.

### Indirect data

To cache address mappings, allocate one entry per indirect data byte.

```c
static dxl_ct_indirect_map_entry_t indirect_map[INDIRECT_DATA_COUNT];

dxl_ct_configure_indirect(&ct,
                          INDIRECT_ADDRESS_BASE,
                          INDIRECT_ADDRESS_COUNT,
                          INDIRECT_DATA_BASE,
                          INDIRECT_DATA_COUNT);
dxl_ct_configure_indirect_map_cache(&ct, indirect_map, INDIRECT_DATA_COUNT);
```

Writing indirect address registers repairs affected cache entries and any
preceding run lengths that change. Write through
`dxl_ct_write()`. Fast `WRITE` also routes indirect address/data ranges through
the common control-table API, so target writes and cache updates stay consistent.
If firmware writes indirect address bytes directly with raw memory helpers,
call `dxl_ct_rebuild_indirect_map()` afterward. If you edit the permission map
in place, call `dxl_ct_refresh_access_cache()` to refresh direct access flags
and indirect target permissions together.

A write that includes indirect data checks the requested range and any
proposed mappings before the first write. It resolves each byte in order
and calls the board writer on the direct target. A successful write with
notifications enabled reports the outer range after the per-target updates.
A board callback can still reject a value after earlier callbacks succeeded.
The library cannot roll back external side effects. See the
[indirect transaction tests](test/test_indirect_transactions.c).

Boards with memory-backed control tables should use `dxl_ct_prepare_read_view()`
in fast-read callbacks. It performs bounds/access checks, refreshes the
indirect shadow when needed, and returns a contiguous pointer suitable for the
DXL fast response builder:

```c
const uint8_t *data_ptr;
if (dxl_ct_prepare_read_view(&ct, address, length, &data_ptr)) {
    /* data_ptr points at ct.data[address] */
}
```

## Instructions

See the [instruction table](docs/PROTOCOL_ANALYSIS.md#summary-table) for
opcodes, parameters and broadcast replies. For the Cyclo extensions, see
[Optimized bulk configuration](#optimized-bulk-configuration).

## Porting to New Platforms

To port this library to a new platform:

1. Create a new HAL implementation (e.g., `dxl_hal_stm32.c`)
2. Implement all functions in the `dxl_hal_t` structure:
   - `init`, `deinit`: Initialization/cleanup
   - `set_baudrate`, `get_baudrate`: Baud rate control
   - `set_direction`: TX/RX direction for half-duplex
   - `read`, `write`: UART data transfer
   - `available`: Check bytes available
   - `flush_rx`, `flush_tx`: Buffer management
   - `get_time_us`, `delay_us`: Timing functions

Example for STM32:

```c
static void stm32_set_direction(dxl_hal_t *hal, dxl_dir_t dir) {
    if (dir == DXL_DIR_TX) {
        HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, GPIO_PIN_RESET);
    }
}
```

## Optimized bulk configuration

With `DXL_ENABLE_FAST_SYNC_OPT`, instruction `0x70` accepts subcommands
`0x92` (configure readers) and `0x93` (configure writers). Each configuration
contains one or more five-byte entries: ID, little-endian 16-bit address,
little-endian 16-bit length. Each group uses its own ID order. Configuration
ACKs contain zero data bytes per member.

Execution subcommands: `0x02` reads, `0x03` writes, and
`0x32` writes then reads. Pack write data in writer order with no padding.
For `0x32`, append the two-byte little-endian return delay in microseconds.
The combined response uses reader order and each reader's configured length.

For Sync and Bulk setup, each participating device checks its own address and
length against its attached control table. A range extending past the last
byte returns access error 7 in that device's setup ACK and disables its requested
read or write slot. A rejected write setup can still supply the packet layout to
an independently configured reader. Protected and unmapped bytes inside the
table remain valid for setup.

Read configuration checks the local TX capacity including the slot framing
(12 bytes on the first reader, 4 on a follower). Each reader caches the
wire byte counts before and after its slot. Followers validate predecessor IDs
and CRCs at execution time.

A new Sync Read configuration clears both groups. Bulk Read replaces only the
readers. A Sync Write configuration must match the current Sync reader order
on participating writers. Other devices remember the payload size so they can
later join a Bulk Read group and locate the packet-local delay in a combined
request.

A combined request with the wrong payload length is ignored. On a correctly
sized request, READ_AFTER_WRITE skips protected and unmapped bytes and applies
writable spans at their original payload offsets. Skips alone yield a normal read
response, even when the whole write range is protected. A board callback failure
on a writable span is reported by a participating reader in its configured read
slot with an access error at the usual time. The slot contains the captured
data if readable, or zeros on read failure. A write-only member has no response
slot. Use readback if the master needs confirmation from that member.
