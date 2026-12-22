# VQF provenance

This library is a fixed-allocation, single-precision C adaptation of the
six-axis path of Daniel Laidig's official VQF implementation:

- Upstream: <https://github.com/dlaidig/vqf>
- Release: `v2.1.2`
- Pinned commit: `86ba56bdd3158b9b05f9f9fe5596866ba326438c`
- Adapted files:
  [`vqf/cpp/vqf.hpp`](https://github.com/dlaidig/vqf/blob/86ba56bdd3158b9b05f9f9fe5596866ba326438c/vqf/cpp/vqf.hpp)
  and
  [`vqf/cpp/vqf.cpp`](https://github.com/dlaidig/vqf/blob/86ba56bdd3158b9b05f9f9fe5596866ba326438c/vqf/cpp/vqf.cpp)
- Upstream license: MIT

The quaternion propagation, inclination correction, second-order Butterworth
filters, rest detection, motion/rest gyro-bias Kalman update, defaults, and
initial filter-state behavior follow the pinned implementation. Magnetometer
handling, batch/offline APIs, runtime parameter mutation, and generic public
math helpers are intentionally omitted.

For finite gyroscope samples and finite, nonzero accelerometer samples
processed through the native APIs at their configured nominal periods, the
implementation preserves official `VQF_SINGLE_PRECISION` arithmetic,
including the raw public six-axis quaternion product. The tested bit-exact
build profile is `-fno-fast-math -ffp-contract=off`.

Upstream coefficient initialization depends on the platform math library.
Exact committed traces identify their host-libm profile; the pinned dynamic
comparison establishes local/upstream parity on each supported host.

Safety and integration wrappers add input/configuration validation, readiness
gating, status/counter diagnostics, saturating counters, numeric recovery,
explicit ENU/FLU frame documentation, and a relative-yaw getter. These wrappers
do not rewrite accepted native nominal samples.

Intentional extensions outside the strict upstream parity boundary are:

- bounded measured-period acceptance and measured-period scaling of gyro
  integration, rest timing, correction-rate diagnostics, and bias process
  noise;
- reliability-weighted accelerometer correction and caller-controlled rest
  eligibility through `imu_vqf_update_accel_reliable()` when used with values
  other than the native reliability-one/rest-enabled settings; and
- atomic external gyro-bias rebasing, including conservative covariance and
  rest-detector reinitialization;
- explicit external rest-evidence invalidation and the production policy of
  skipping hard-invalid accelerometer observations without carrying their
  elapsed time into the next observation. This invalidation clears only rest
  dwell/detection; low-pass filters, orientation, bias, and covariance remain
  intact.

Algorithm reference:

> D. Laidig and T. Seel, "VQF: Highly Accurate IMU Orientation Estimation
> with Bias Estimation and Magnetic Disturbance Rejection," Information
> Fusion, vol. 91, pp. 187-204, 2023.
> <https://doi.org/10.1016/j.inffus.2022.10.014>
