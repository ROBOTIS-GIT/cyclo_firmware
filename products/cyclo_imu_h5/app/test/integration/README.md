# DYNAMIXEL and IMU integration tests

The [host harness](dxl_imu_harness.c) runs the DYNAMIXEL slave and the IMU
pipeline on one deterministic clock. It needs no board or serial port.
Run these commands from the repository root.

```sh
suite=products/cyclo_imu_h5/app/test
make -C "$suite" test-dxl-imu
make -C "$suite" test-dxl-imu-sanitize
make -C "$suite" test-dxl-imu-negative-controls
```

The first command also runs as part of `make -C "$suite" test`. Use
`make -C "$suite" sanitize` to check the complete host suite with
AddressSanitizer and UndefinedBehaviorSanitizer.

## Trace one scenario

After the first build, run the binary with a scenario name. The default
`--scenario all` runs the entire suite. A failed check exits with status 1
and prints up to 256 recent events to standard error.

```sh
suite=products/cyclo_imu_h5/app/test
"$suite/build/BSS10_A01_E001_REV07-clkin32k1/dxl_imu_harness" \
  --scenario sample-recovery --trace "$suite/build/sample-recovery.jsonl"
```

Each JSON line contains `scenario`, virtual time `us`, `event` and two
event-specific values. Rerun the same scenario to reproduce the event
order. The trace is output only.

| Event | `a` | `b` |
| --- | --- | --- |
| `rx` | Byte | Recipient mask, with bit 0 for ID 1 |
| `schedule` | First arrival time in µs | Byte count |
| `tx-start`, `tx-complete` | Transmitter ID | Byte count |
| `publication` | Output sequence | Active fault bits |
| `stale-drop` | Input sequence | 0 |
| `fifo-resync` | Input sequence | Resync count |

## What runs on the host

- Sixteen instances of the production slave share a virtual 2 Mbps 8N1
  bus. ID 1 represents the IMU. IDs 2–16 supply peer responses. Each node
  has a 512-byte RX ring and must keep its borrowed TX buffer unchanged
  until completion. Bytes normally arrive 5 µs apart.
- The production packet builder handles stuffing and CRC. Each slave
  builds its own response, including ordered and combined responses.
- The IMU coordinator, service policy, pipeline and VQF process generated
  1 kHz samples. The adapter supplies decoded data and interrupts. During
  recovery, three samples share one interrupt timestamp.
- The snapshot bank and indirect reader gather a 52-byte test payload.
  A repeated sequence number exposes mixed publications. Tests also check
  snapshot release after success and failure. See the
  [control table test](../test_icm_diagnostic_snapshot.c) for board fields.

## Scenarios

| Name | Check |
| --- | --- |
| `imu-identity` | Ping reports model 6040 and FW1. Reading two bytes at address 0 gives the same model. |
| `minimal`, `next-partial`, `during-call` | A Write following Fast Bulk Read executes once, even if only its first byte has arrived or more bytes arrive during parsing. |
| `fast-first`, `fast-middle`, `fast-last` | Fast Bulk Read with the IMU at index 0, 7 or 15. |
| `bulk-first`, `bulk-middle`, `bulk-last` | Bulk Read at the same positions. |
| `preloaded-fast`, `preloaded-bulk` | The entire request is ready before the parser runs. |
| `sliced-bulk`, `snapshot-tx-failure` | Snapshot release after incremental response assembly or a failed TX start. The next request can still succeed. |
| `corrupt-requests`, `ring-overflow`, `tx-faults` | Reject invalid writes, recover after dropping new bytes on overflow and preserve queued RX data without repeating writes. |
| `fast-delayed`, `fast-missing`, `fast-corrupt`, `fast-truncated` | Recover on the next Fast Bulk Read after a peer response fault. |
| `bulk-delayed`, `bulk-missing`, `bulk-corrupt`, `bulk-truncated` | Recover from the same faults during Bulk Read. |
| `sample-recovery`, `queue-recovery` | Stall IMU foreground work for 12 or 45 ms while traffic and sensor interrupts continue. Discard stale data and resynchronize after the gap or queue overflow. |
| `terminal-health` | A self-test failure keeps health at FAILED and validity at zero even after FIFO recovery. |

The multi-node tests configure indirect addresses on the 15 peers before
the IMU. Over 25 frames at 50 Hz, each frame must add one IMU response.
The latest publication must be less than 4 ms old at each frame boundary.
Recovery must preserve the mount quaternion, calibration meaning and
generation 7. The active FIFO fault must clear while its history stays latched.

## Limits

A foreground slave call may make at most 4,096 HAL calls. A loop limit
and a 30-second host timeout guard against hangs. Publications must advance
and stay less than 20 ms apart after the startup or recovery grace period.
The [negative controls](check_negative_controls.py) inject excessive polling,
consumption of the next request and missing FIFO recovery into temporary
copies. Each must trip its expected check. Two unchanged cases must pass.

These limits apply to the model. HAL calls take zero virtual time except in
`during-call`, which assigns 1 µs per call to simulate arrivals. Measure
execution time, interrupt latency, DMA and cache behavior on the MCU.
The harness does not reproduce actuator firmware, the full board scheduler,
SPI decoding or calibration persistence.
