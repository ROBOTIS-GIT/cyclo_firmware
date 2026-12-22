# imu_core

`imu_core` converts time-stamped sensor samples into IMU increments.
It uses C99 and requires no heap or hardware drivers.

The compile-time acquisition default is 2 kHz. Set
`IMU_CORE_ACQUISITION_HZ` to exactly 1000, 2000, 4000, or 8000 for a target
build; all profiles publish nominal 1 kHz windows.

The public umbrella header is `include/imu_core.h`. The component APIs provide:

- typed SI-unit samples and increments;
- scalar-first Hamilton quaternion helpers with an explicit
  `q_enu_from_flu` convention;
- a slew-bounded, hysteretic acceleration/gravity correction confidence gate;
- 32-bit modular tick unwrapping;
- a bounded affine sensor-clock to MCU-clock servo;
- a strict, fault-latching FIFO batch lifecycle tracker;
- coning-corrected delta angle and trapezoidal specific-force integration;
- independent channel validity and explicit gap poisoning;
- a deterministic health/latched-fault state machine; and
- fixed 1/2/4/8 kHz acquisition profiles with a 1 kHz output cadence and a
  machine-readable build manifest.

## Build and test

```sh
make -C libs/imu_core test
make -C libs/imu_core sanitize
make -C libs/imu_core profile-matrix
make -C libs/imu_core coverage
```

## Integration

- All vectors supplied to one preintegrator must be calibrated into the same
  right-handed frame.
- `sensor_time_ticks` must already be unwrapped. Configure its exact seconds
  per tick; do not derive integration `dt` from FIFO service time.
- Clock anchors must be genuinely paired sensor/MCU observations. FIFO
  read-completion time by itself contains variable transport latency.
- FIFO batches require a declared count of 1–32, an exact zero-based index
  sequence, shared IRQ/DMA timestamps, and consecutive uint32 batch sequence
  numbers. A protocol error requires explicit cold reset or sequence-anchored
  resynchronization before more data can be accepted.
- A zero IRQ or DMA timestamp remains the transport's unavailable sentinel.
  The batch tracker checks nonzero IRQ-to-DMA pair order and exact within-batch
  identity; pass each batch anchor through the tick unwrapper for inter-batch
  monotonicity and profile-specific gap classification.
- The affine clock servo uses `double`. On a single-precision Cortex-M33,
  update it at the anchor cadence and measure WCET before choosing to call it
  per sample.
- A `WINDOW_FULL` push is not consumed: take the pending increment and retry
  that same sample.
- Delta velocity is only the componentwise trapezoidal sum of instantaneous
  input-axis specific force. It has no common-epoch rotation, sculling,
  navigation-frame rotation, gravity, or lever-arm compensation.
- A returned increment is usable only when the corresponding `valid` bits are
  set. Values in a poisoned channel are diagnostics, not degraded estimates.
- Validate the acquisition rate, sensor filters, FIFO watermark, clock bounds,
  confidence limits and health thresholds on the target hardware.
- The build manifest is an ordinary archive object. Final firmware must
  reference it or retain its section explicitly so link-time garbage
  collection cannot discard it.

The host suite also contains a deterministic fake backend that injects
duplicate ticks, FIFO gaps, sensor resets, invalid timestamps, register
corruption, DMA failure, and FIFO overflow through the same time,
preintegration, and health APIs.
