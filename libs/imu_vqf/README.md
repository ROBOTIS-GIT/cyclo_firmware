# imu_vqf

`imu_vqf` is a fixed-allocation, pure-C implementation of the six-axis
(gyroscope + accelerometer) path of VQF. It includes the full motion/rest
gyroscope-bias estimator; only magnetometer-dependent code is removed.

The algorithm is ported from official VQF `v2.1.2`, pinned to commit
`86ba56bdd3158b9b05f9f9fe5596866ba326438c`. See [NOTICE.md](NOTICE.md) and
[LICENSE](LICENSE).

In the default reference backend, for finite gyroscope samples and finite, nonzero accelerometer samples at the
configured nominal periods, the native update APIs preserve the arithmetic and
state evolution of official `VQF_SINGLE_PRECISION`. With
`-fno-fast-math -ffp-contract=off`, the committed differential trace is
bit-exact for both equal-rate and split-rate operation. Input validation,
readiness, status, counters, and numeric-recovery handling wrap that path
without rewriting an accepted nominal sample.

## Cortex-M33 numerical backend

The REV07 H5 app selects the Cortex-M33 backend by default. Its image directory
includes `-vqf-fast-m33`. Use `make -C products/cyclo_imu_h5/app IMU_VQF_FAST_M33=0`
to compare the reference backend on that board. The standalone library defaults
to the reference backend.
The option changes the low-pass filter realization and bias-update arithmetic.
It keeps both bias estimators and the original sensor update rates. Warm-up
continues to accumulate in double precision. At ordinary bandwidths the
steady-state filter uses a trapezoidal Butterworth realization and carries the
roundoff of the level integrator to the next sample. Passthrough and very
narrow bandwidths use the reference delay line. Reinitialize filter state
when switching backends.

Initialization derives the three sets of integrator coefficients from the
same double-precision filter designs as the reference backend. Both backends
reserve 24 extra bytes per instance so they agree on the caller-owned state
layout. Rebuild users of this header together. The coefficients remain valid
on reset and bias rebase. Only the per-sample average depends on the current
window length.

Use `make -C libs/imu_vqf fast-m33-test` for a same-input comparison of
attitude, gyro bias, update status, and rest transitions. The accelerated
backend has a numerical accuracy contract. The default backend retains the
official internal-state hash tests.

## Coordinate and unit contract

- Gyroscope: FLU body-frame angular velocity, right-hand positive, rad/s.
- Accelerometer: FLU body-frame specific force, m/s². A stationary upright IMU
  reports approximately `[0, 0, +9.80665]`.
- Quaternion: scalar-first Hamilton `[w, x, y, z]`, `q_WB`, actively rotating
  body vectors into a gravity-aligned world frame.
- World convention: ENU/FLU handedness. Because this is a six-axis filter, its
  horizontal axes have only a relative startup yaw; they are not geographically
  east/north unless an external heading alignment establishes that relationship.

## Usage

```c
#include "imu_vqf.h"

imu_vqf_t filter;
const float dt = 0.001f;

if ((imu_vqf_init(&filter, NULL, dt, dt) &
     IMU_VQF_STATUS_FAULT_MASK) != 0u) {
    /* configuration error */
}

/* Called in timestamp order at the sensor rate. */
imu_vqf_status_t status =
    imu_vqf_update(&filter, gyro_rad_s, accel_m_s2, measured_dt_s);

float q_wb[4];
if (imu_vqf_get_quaternion(&filter, q_wb)) {
    /* q_wb is valid; yaw remains relative/unobservable */
}
```

The embedded production pipeline uses
`imu_vqf_init_default_1khz_fixed()` because every supported acquisition
profile reduces to the same 1 kHz estimator interval. This initializer embeds
the exact coefficients and derived values produced by the pinned official VQF
on Arm GNU 14.3.Rel1/newlib 4.5.0 for the official default parameters. It
fails closed if either period is not exactly 1 ms or any parameter differs
from the official defaults. The generic initializer remains available for
host/reference comparisons and genuinely custom configurations.

This specialization changes only how initialization constants are obtained:
the update equations and runtime state evolution are shared. It avoids linking
the target's double-precision `tan()` implementation. The target audit and a
9,000-sample cumulative differential trace are bit-exact after canonicalizing
the generic path to the audited target coefficient bits; this is not a claim
that every host libm produces identical low bits.

Use `imu_vqf_update_gyro()` and `imu_vqf_update_accel()` for different sensor
rates. The combined update follows official ordering: gyro first, then accel.
When one vector in a combined update is invalid, the other valid sensor update
still runs; the returned status states exactly which update was accepted.
An invalid combined `dt` rejects both updates.

If a higher-level IMU pipeline has an independent gravity-confidence model, use
`imu_vqf_update_accel_reliable()` and continue to pass the measured physical
specific force. Its finite `[0, 1]` reliability scales the inclination
correction and the information in the motion-bias update; it does not blend or
replace the acceleration sample. Therefore the internal acceleration and rest
filters continue to observe reality during an impact, freefall, or other
zero-confidence interval. At reliability zero, inclination is unchanged and a
motion-bias measurement cannot contract covariance. For fractional weights the
tilt angle uses both the horizontal norm and vertical component via `atan2`,
with a small-angle expansion near level to avoid phase quantization.
This retains small corrections even if the normalized vertical component rounds
to one. The native full-weight path retains its original arithmetic. The separate
`rest_eligible` input must be independently established by the caller and only
permits a rest-bias update when VQF's internal rest detector also agrees.
Because that rest measurement is gyro-derived, an independently eligible rest
update may still contract bias covariance when correction reliability is zero.
`imu_vqf_update_accel()` remains the reference-compatible shorthand for
reliability one with rest eligibility enabled. Reliability values other than
one, or disabling rest eligibility, are intentional firmware extensions and
are outside the upstream parity boundary.

## Rejected observations and the parity boundary

The production pipeline keeps gyroscope propagation continuous, but does not
call an accelerometer update for a hard-invalid observation such as clipping,
freefall, a data gap, or non-finite data. Rejected elapsed time is not combined
with the next observation: the next accepted accelerometer update owns only
its measured adjacent interval. If elapsed time is unknown, the pipeline
starts a fresh accelerometer epoch before resuming updates.

`imu_vqf_invalidate_rest_evidence()` marks that discontinuity by clearing only
the current rest dwell and `rest_detected` decision. It preserves orientation,
all low-pass filter state, gyro bias and covariance, accepted-update counters,
and the latest accepted accelerometer diagnostics. Consequently, rest-bias
learning requires a complete new `rest_min_time_s` dwell without imposing a
filter reinitialization transient.

Skipping invalid observations and explicitly invalidating rest evidence are
production integration policies outside the upstream differential comparator.
Accepted native nominal-rate calls still follow the pinned official VQF path;
these policies do not change VQF coefficients, equations, or dynamic
Butterworth-filter state evolution.

## External gyro-calibration transitions

When the caller changes a body-frame gyro bias that it subtracts before VQF,
transfer that correction atomically with
`imu_vqf_rebase_external_gyro_bias()`:

```c
status = imu_vqf_rebase_external_gyro_bias(
    &filter, old_external_bias_rad_s, new_external_bias_rad_s);
```

Both arguments are FLU body-frame biases in rad/s. The function applies

```text
residual_new = residual_old + old_external - new_external
```

per axis, preserving the total external-plus-residual correction. It does not
rotate either bias or consume a sensor sample. Both internal quaternions and
the accelerometer low-pass/alignment state remain bit-identical.

A successful transition reports
`IMU_VQF_STATUS_GYRO_BIAS_REBASED`, restores the bias covariance to its
conservative initialization value, restarts the motion-bias and rest-gyro
filters, and clears all accumulated rest-detection evidence, including the
last accelerometer rest-deviation diagnostic. The accelerometer rest
low-pass filter itself is preserved. This prevents a calibration step from
being interpreted as physical motion or established rest.

After a successful transition, rest detection and rest-bias learning remain
gated until a fresh accepted gyroscope observation passes VQF's gyro-rest
checks. This matters for split-rate callers that may deliver an accelerometer
sample before the next gyroscope sample. The gate is exposed as
`rest_gyro_reprime_pending` in diagnostics.

The operation validates all three axes before changing estimator state. A
null, non-finite, corrupt, or out-of-clip transition is never partially
applied or silently clipped; it reports and latches
`IMU_VQF_STATUS_BIAS_REBASE_REJECTED`. Except for current/sticky status and
the saturating rejected-transition counter, estimator state is unchanged on
rejection. Keep the old external calibration active whenever this fault is
returned.

The instance is caller-owned, uses no heap, has no mutable global state, and is
safe to use for independent filters concurrently. Access to one instance must
still be serialized between interrupt and task contexts.

For the tested bit-exact profile, compile this module with
`-fno-fast-math -ffp-contract=off`. Do not use `-ffast-math`,
`-ffinite-math-only`, or an equivalent mode: initialization of the
upstream-compatible IIR state and the safety checks rely on IEEE NaN/finite
semantics. Changing floating-point contraction can change low bits even when
both implementations remain mathematically equivalent.

## Sample-period policy

Nominal gyro and accelerometer periods are fixed at initialization and determine
the Butterworth coefficients, matching official online VQF. Each call also
accepts a measured elapsed time:

- non-finite/non-positive values and values outside 0.25–4 times nominal are
  rejected;
- deviations above 5% are accepted and reported;
- measured `dt` drives gyro integration, rest duration, correction-rate
  diagnostics, and bias random-walk scaling;
- IIR coefficients remain tied to nominal `dt`.

This policy tolerates sensor-clock drift and occasional bounded gaps without
silently retuning a high-order filter every sample. Persistent rate changes
require reinitialization with the new nominal period. Passing a measured
interval different from the configured nominal interval is an intentional
extension: it changes gyro integration, rest timing, correction-rate
diagnostics, and bias process-noise scaling, so strict upstream parity applies
only when each accepted interval equals its nominal interval.

## Diagnostics

Every update returns current state and event bits. Fault/warning bits are also
latched in `sticky_status`, and counters saturate at `UINT32_MAX`. Use
`imu_vqf_get_diagnostics()` to retrieve:

- accepted and rejected sample counts;
- invalid timing and numerical recovery counts;
- accepted and rejected external gyro-bias rebase counts;
- rest state, post-rebase gyro-reprime state, and normalized rest deviations;
- latest sample intervals, acceleration norm, and inclination correction rate;
- gyro-bias estimate and conservative uncertainty.

`IMU_VQF_STATUS_ORIENTATION_VALID` is set only after an accelerometer sample
with nonzero correction reliability. `IMU_VQF_STATUS_YAW_RELATIVE` is always
set.

## Verification

```sh
make -C libs/imu_vqf test
make -C libs/imu_vqf sanitize
make -C libs/imu_vqf coverage
```

The coverage target fails unless production source coverage is at least 90%
for lines and 85% for branches. Override `COVERAGE_MIN_LINES` or
`COVERAGE_MIN_BRANCHES` only when deliberately testing the gate itself.

The normal test includes conventional output checkpoints plus a 9,000-sample
cumulative golden hash over all mapped float and double algorithm state. The
trace crosses the 0.5 s and 3 s Butterworth initialization boundaries, motion
and rest bias updates, rest entry, rest exit, and resumed motion.

Upstream obtains Butterworth coefficients through the platform `tan`
implementation. The committed exact trace therefore has separately identified
Apple-libSystem and pinned Debian-glibc profiles; they differ by two low bits
in one double coefficient. A profile mismatch fails visibly. The
`official-parity` target below remains authoritative because it compares local
and upstream state after every update under the same compiler and libm.

To regenerate those values and run an every-update differential comparison
against an exact upstream checkout:

```sh
make -C libs/imu_vqf official-golden \
  VQF_REF_DIR=/path/to/dlaidig-vqf-at-pinned-commit
make -C libs/imu_vqf official-parity \
  VQF_REF_DIR=/path/to/dlaidig-vqf-at-pinned-commit
```

Both targets refuse a checkout whose `HEAD` is not the pinned commit. The
differential target compares every mapped coefficient, internal float/double
state value, native public quaternion, bias, uncertainty, and rest state after
every equal-rate, split-rate, custom-parameter, and bias-feature-toggle
nominal update.

### H5 numerical regression

~~~sh
make -C libs/imu_vqf official-m33 VQF_REF_DIR=/path/to/dlaidig-vqf-at-pinned-commit
~~~

CI runs the exact comparison first. The H5 check then uses the same upstream
float object and the production filter options with a host CORDIC model.
It repeats the 9,000-sample trace 100 times without resetting and replays
the trace once on its side. The latter checks that at least one CORDIC
transaction occurs after the peripheral model's self-test. Small rotations
and near-vertical corrections can use the series expansions exclusively.

At each sample the rest flag must agree. The regression limits for these
inputs are 0.02 degrees for attitude, 0.002 degrees for gravity direction
and 0.001 degrees per second per axis for estimated gyro bias. They bound
deviation from the reference on these synthetic traces. They do not
describe absolute sensor accuracy or target execution time.

## Known limitations

- Six-axis yaw and vertical-axis gyro bias are unobservable during motion.
  Absolute heading requires an external trusted heading source.
- Sustained linear acceleration is physically indistinguishable from tilt.
  VQF's inertial-frame Butterworth filter reduces, but cannot eliminate, this
  error. The golden moving-acceleration test deliberately captures this lag.
- The filter does not replace sensor calibration, temperature compensation,
  saturation handling, timestamp reconstruction, or vibration/alias filtering.
- Butterworth coefficients and state remain `double`, as in official
  single-precision VQF, to avoid precision loss for long time constants at high
  sample rates. Benchmark software-double cost on the target MCU.
- Exact differential and golden tests establish implementation parity for the
  native nominal-period synthetic trajectories. They do not establish estimator
  accuracy on the intended robot; rate-table, vibration, thermal, impact, and
  long-duration hardware validation remain required.
