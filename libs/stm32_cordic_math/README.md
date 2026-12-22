# STM32 CORDIC math backend

This library is the explicit hardware-trigonometry backend for the
ICM-42688-P STM32H5 firmware. It is not a process-wide `libm` replacement.
Audited IMU call sites route through `imu_math_route.h`; ordinary host builds
retain `libm` as an independent oracle.

The implementation follows the STM32 CORDIC programming contract described by
ST application note AN5325:

- Q1.31 inputs and outputs;
- six-cycle precision;
- two arguments and two results for both COS/SIN and PHASE/MODULUS;
- a complete CSR write for every transaction;
- the documented positive-one modulus argument for every COS/SIN request.

The last rule is important because the peripheral retains the second argument.
The startup self-test deliberately executes asymmetric PHASE vectors followed
immediately by COS/SIN so an argument-order error or stale modulus cannot pass
silently.

## Safety contract

- `stm32_cordic_math_init()` enables and resets the peripheral, then runs
  known-vector startup tests.
- The API is single-context and non-thread-safe. The production firmware has
  exactly one owner: its cooperative main-loop estimator path. No ISR, RTOS
  task, or other preempting context may call it.
- Calls are allowed only after successful initialization. An unsupported ISR
  call is rejected and latched as misuse when detected, but the ISR and busy
  checks are diagnostics, not synchronization or a concurrency guarantee.
- Every result-ready wait is bounded to 128 polls.
- The first initialization, domain, timeout, ISR, reentrancy, or result fault
  is latched permanently until MCU reset.
- Callers receive `false`; production estimator and pipeline code invalidate
  the affected update and latch estimator/internal faults.
- There is no runtime fallback to software trigonometry.
- No heap, interrupt handler, DMA, lock, or global `libm` symbol interposition
  is used.

`sincos` accepts finite angles in `[-pi, +pi]`. `acos` and `asin` accept the
closed unit interval. `atan2` preserves ISO C signed-zero axis behavior,
including all four `(±0, ±0)` combinations.

Small angles use bounded polynomial branches because the peripheral's fixed
absolute phase residual is inappropriate for tiny 1 kHz integration angles.
All other supported operations use the hardware transaction path.

## HIL image isolation

`STM32C5_CORDIC_HIL=1` builds a dedicated SWD mailbox service, not robot
firmware. Its immutable build role is
`NONCANONICAL_CORDIC_HIL_IMG`, its JSON manifest is `flashable: false`, and
its binary manifest must contain `LAB_ONLY`,
`ANALYSIS_ONLY_NOT_FLASHABLE`, and `STM32C5_CORDIC_HIL` while omitting
`DEPLOYABLE_CHARACTERIZATION`.

The ordinary SDK updater, qualified flash wrapper, and production provisioning
path all reject that role before bootloader `BEGIN` or erase. Only the
dedicated HIL procedure may place and directly start it over SWD. The HIL
runner itself never flashes or resets the target, and the board must be
restored with an ordinary source-qualified production image before robot use.

## Qualification

The host peripheral model truncates Q1.31 results to a conservative 19-bit
residual. The checked offline gates include:

- dense boundary and signed-zero vectors;
- CSR, argument-count, result-count, timeout, reentrancy, and retained-argument
  fault injection;
- GCC and Clang strict-warning builds;
- ASan and UBSan;
- VQF small-angle and 1/2 kHz segmentation checks;
- full production-pipeline replay against a `libm` build, requiring every
  non-quaternion field to match exactly.

Actual STM32C5 HIL acceptance limits are `2.5e-6` absolute error for sine and
cosine, and `8e-6 rad` for phase and inverse functions. Until the startup
self-test and those vectors run on the exact board/MCU, the feature remains a
qualified candidate rather than the canonical production default.

References:

- ST AN5325, *Getting started with the CORDIC accelerator using STM32Cube*
- STM32C5 reference manual and device headers for CORDIC and RCC register
  definitions
