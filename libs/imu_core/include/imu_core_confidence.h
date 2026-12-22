/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Acceleration/gravity correction confidence gate.
 */

#ifndef IMU_CORE_CONFIDENCE_H
#define IMU_CORE_CONFIDENCE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t imu_accel_reject_flags_t;

/* Conditions supplied by the acquisition/pipeline layer. */
#define IMU_ACCEL_REJECT_CLIPPED       (UINT32_C(1) << 0)
#define IMU_ACCEL_REJECT_GAP           (UINT32_C(1) << 1)
#define IMU_ACCEL_REJECT_FREEFALL      (UINT32_C(1) << 2)

/* Conditions derived by this gate or an upstream bounded validator. */
#define IMU_ACCEL_REJECT_NORM          (UINT32_C(1) << 3)
#define IMU_ACCEL_REJECT_INNOVATION    (UINT32_C(1) << 4)
/* Reserved for a future rate- and frame-aware transient metric. */
#define IMU_ACCEL_REJECT_JERK          (UINT32_C(1) << 5)
#define IMU_ACCEL_REJECT_INPUT_INVALID (UINT32_C(1) << 6)
#define IMU_ACCEL_REJECT_RECOVERY      (UINT32_C(1) << 7)
#define IMU_ACCEL_REJECT_BOOTSTRAP_MOTION (UINT32_C(1) << 8)
#define IMU_ACCEL_REJECT_BOOTSTRAP_DWELL  (UINT32_C(1) << 9)

#define IMU_ACCEL_REJECT_BOOTSTRAP_MASK \
    (IMU_ACCEL_REJECT_BOOTSTRAP_MOTION | \
     IMU_ACCEL_REJECT_BOOTSTRAP_DWELL)

#define IMU_ACCEL_REJECT_HARD_MASK \
    (IMU_ACCEL_REJECT_CLIPPED | \
     IMU_ACCEL_REJECT_GAP | \
     IMU_ACCEL_REJECT_FREEFALL | \
     IMU_ACCEL_REJECT_INPUT_INVALID)

typedef struct {
    float gravity_m_s2;
    float freefall_threshold_m_s2;
    float norm_full_trust_error_m_s2;
    float norm_zero_trust_error_m_s2;
    float innovation_full_trust_rad;
    float innovation_zero_trust_rad;
    float moving_rise_rate_per_s;
    float stationary_rise_rate_per_s;
    float fall_rate_per_s;
    float enable_threshold;
    float disable_threshold;
    float max_dt_s;
} imu_accel_confidence_config_t;

typedef struct {
    float accel_norm_m_s2;
    float gravity_innovation_rad;
    float dt_s;
    imu_accel_reject_flags_t reject_flags;
    bool stationary;
    /*
     * Explicit estimator-startup state. While active, correction is
     * suppressed until the caller's bounded stationary dwell is complete.
     * The gate only bypasses innovation when both stationary and dwell
     * complete are asserted; all input, norm, and hard-reject checks
     * remain.
     */
    bool stationary_bootstrap_active;
    bool stationary_bootstrap_dwell_complete;
} imu_accel_confidence_input_t;

typedef struct {
    imu_accel_confidence_config_t config;
    float confidence;
    float target_confidence;
    imu_accel_reject_flags_t active_reject_flags;
    uint32_t update_count;
    uint32_t rejected_update_count;
    bool correction_enabled;
    bool hard_reject_recovery;
    bool initialized;
} imu_accel_confidence_t;

/*
 * Confidence and target are always in [0, 1]. Soft evidence is the minimum
 * of piecewise-linear norm and predicted-gravity innovation scores.
 * Confidence moves toward that target at the configured bounded slew rate.
 *
 * Hard reject flags disable correction immediately even though the numeric
 * confidence still slews down.  After a hard reject clears, the target remains
 * zero until confidence reaches disable_threshold; it must then rebuild to
 * enable_threshold.  This prevents a one-sample clip/gap from immediately
 * re-enabling correction while preserving bounded confidence slew.
 * "stationary" selects the explicitly configured stationary recovery rate.
 * Innovation is bypassed only when the caller also asserts the explicit
 * stationary_bootstrap_active state and a completed external stationary
 * dwell. Bootstrap motion or an incomplete dwell suppresses correction
 * immediately; norm, finite-input, and hard-reject checks still apply.
 */
bool imu_accel_confidence_init(
    imu_accel_confidence_t *gate,
    const imu_accel_confidence_config_t *config);
void imu_accel_confidence_reset(imu_accel_confidence_t *gate);
/* Return value is the gate decision, not an operation-success indication. */
bool imu_accel_confidence_update(
    imu_accel_confidence_t *gate,
    const imu_accel_confidence_input_t *input);
/*
 * Reject an interval for an explicit hard reason without inventing elapsed
 * time. dt_s may be zero for an out-of-band fault event and must otherwise be
 * finite and no greater than max_dt_s. The numeric confidence slews down by
 * exactly dt_s while correction is disabled immediately. Unknown/empty
 * reasons or an invalid dt are recorded as INPUT_INVALID and use zero elapsed
 * time. The return value is always the disabled correction decision.
 */
bool imu_accel_confidence_reject(
    imu_accel_confidence_t *gate,
    float dt_s,
    imu_accel_reject_flags_t reason);
bool imu_accel_confidence_correction_enabled(
    const imu_accel_confidence_t *gate);

#ifdef __cplusplus
}
#endif

#endif
