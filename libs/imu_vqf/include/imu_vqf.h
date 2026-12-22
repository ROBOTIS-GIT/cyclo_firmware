/*
 * SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
 *
 * SPDX-License-Identifier: MIT
 *
 * Fixed-allocation C port of the six-axis path of VQF v2.1.2.
 * Upstream revision: 86ba56bdd3158b9b05f9f9fe5596866ba326438c
 */

#ifndef IMU_VQF_H
#define IMU_VQF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_VQF_REFERENCE_VERSION "2.1.2"
#define IMU_VQF_REFERENCE_COMMIT "86ba56bdd3158b9b05f9f9fe5596866ba326438c"
#define IMU_VQF_GRAVITY_M_S2 9.80665f

/*
 * A sample interval outside [0.25, 4.0] times its configured nominal
 * interval is rejected. Accepted intervals that differ by more than 5%
 * are processed but reported through IMU_VQF_STATUS_DT_DEVIATION.
 */
#define IMU_VQF_DT_MIN_FACTOR 0.25f
#define IMU_VQF_DT_MAX_FACTOR 4.0f
#define IMU_VQF_DT_WARNING_FRACTION 0.05f

typedef uint32_t imu_vqf_status_t;

enum {
    IMU_VQF_STATUS_CONFIGURED = (1u << 0),
    IMU_VQF_STATUS_ORIENTATION_VALID = (1u << 1),
    IMU_VQF_STATUS_REST_DETECTED = (1u << 2),
    IMU_VQF_STATUS_YAW_RELATIVE = (1u << 3),
    IMU_VQF_STATUS_GYRO_UPDATED = (1u << 4),
    IMU_VQF_STATUS_ACCEL_UPDATED = (1u << 5),
    IMU_VQF_STATUS_GYRO_BIAS_REBASED = (1u << 6),
    IMU_VQF_STATUS_DT_DEVIATION = (1u << 8),
    IMU_VQF_STATUS_ACCEL_ZERO = (1u << 9),
    IMU_VQF_STATUS_NULL_ARGUMENT = (1u << 16),
    IMU_VQF_STATUS_CONFIG_INVALID = (1u << 17),
    IMU_VQF_STATUS_DT_INVALID = (1u << 18),
    IMU_VQF_STATUS_GYRO_NONFINITE = (1u << 19),
    IMU_VQF_STATUS_ACCEL_NONFINITE = (1u << 20),
    IMU_VQF_STATUS_NUMERIC_RECOVERY = (1u << 21),
    IMU_VQF_STATUS_COVARIANCE_SINGULAR = (1u << 22),
    IMU_VQF_STATUS_NOT_INITIALIZED = (1u << 23),
    IMU_VQF_STATUS_RELIABILITY_INVALID = (1u << 24),
    IMU_VQF_STATUS_BIAS_REBASE_REJECTED = (1u << 25),
    IMU_VQF_STATUS_MATH_BACKEND_FAILED = (1u << 26),
};

#define IMU_VQF_STATUS_FAULT_MASK                                                \
    (IMU_VQF_STATUS_NULL_ARGUMENT | IMU_VQF_STATUS_CONFIG_INVALID |             \
     IMU_VQF_STATUS_DT_INVALID | IMU_VQF_STATUS_GYRO_NONFINITE |                \
     IMU_VQF_STATUS_ACCEL_NONFINITE | IMU_VQF_STATUS_NUMERIC_RECOVERY |         \
     IMU_VQF_STATUS_COVARIANCE_SINGULAR | IMU_VQF_STATUS_NOT_INITIALIZED |       \
     IMU_VQF_STATUS_RELIABILITY_INVALID |                                        \
     IMU_VQF_STATUS_BIAS_REBASE_REJECTED |                                       \
     IMU_VQF_STATUS_MATH_BACKEND_FAILED)

typedef struct {
    /* VQF inclination time constant. Official default: 3 s. */
    float tau_acc_s;

    bool motion_bias_enabled;
    bool rest_bias_enabled;

    float bias_sigma_init_deg_s;
    float bias_forgetting_time_s;
    float bias_clip_deg_s;
    float bias_sigma_motion_deg_s;
    float bias_vertical_forgetting_factor;
    float bias_sigma_rest_deg_s;

    float rest_min_time_s;
    float rest_filter_tau_s;
    float rest_gyro_threshold_deg_s;
    float rest_accel_threshold_m_s2;
} imu_vqf_params_t;

/*
 * Public diagnostic snapshot. Counters saturate at UINT32_MAX instead of
 * wrapping. sticky_status contains all fault/warning flags observed since
 * init/reset or the most recent imu_vqf_clear_sticky_status() call.
 */
typedef struct {
    imu_vqf_status_t status;
    imu_vqf_status_t sticky_status;
    uint32_t gyro_update_count;
    uint32_t accel_update_count;
    uint32_t rejected_gyro_count;
    uint32_t rejected_accel_count;
    uint32_t invalid_dt_count;
    uint32_t numeric_recovery_count;
    uint32_t covariance_singular_count;
    uint32_t gyro_bias_rebase_count;
    uint32_t rejected_gyro_bias_rebase_count;
    float last_gyro_dt_s;
    float last_accel_dt_s;
    float last_accel_norm_m_s2;
    float last_accel_correction_rate_rad_s;
    float rest_time_s;
    float relative_rest_gyro_deviation;
    float relative_rest_accel_deviation;
    float gyro_bias_rad_s[3];
    float gyro_bias_sigma_rad_s;
    bool rest_gyro_reprime_pending;
} imu_vqf_diagnostics_t;

/* Compiled alongside the reference coefficients so the state layout is
 * independent of the selected backend. A zero feed uses the direct form. */
typedef struct {
    float cross;
    float feed;
} imu_vqf_integrator_t;

/*
 * The state is intentionally caller-owned and fixed-size. Do not modify its
 * members directly; they are public only so the type can be allocated without
 * a heap or opaque storage-size negotiation.
 */
typedef struct {
    imu_vqf_params_t params;

    float nominal_gyro_dt_s;
    float nominal_accel_dt_s;
    double accel_lp_b[3];
    double accel_lp_a[2];
    float bias_p0;
    float bias_v;
    float bias_motion_w;
    float bias_vertical_w;
    float bias_rest_w;
    double rest_gyro_lp_b[3];
    double rest_gyro_lp_a[2];
    double rest_accel_lp_b[3];
    double rest_accel_lp_a[2];
    imu_vqf_integrator_t accel_integrator;
    imu_vqf_integrator_t rest_gyro_integrator;
    imu_vqf_integrator_t rest_accel_integrator;

    float gyro_quat[4];
    float accel_quat[4];
    float last_accel_lp[3];
    double accel_lp_state[3 * 2];
    float last_accel_correction_rate_rad_s;

    float gyro_bias_rad_s[3];
    float bias_covariance[9];
    double motion_bias_rotation_lp_state[9 * 2];
    double motion_bias_lp_state[2 * 2];

    float rest_last_squared_deviation[2];
    float rest_time_s;
    float rest_last_gyro_lp[3];
    double rest_gyro_lp_state[3 * 2];
    float rest_last_accel_lp[3];
    double rest_accel_lp_state[3 * 2];

    imu_vqf_status_t status;
    imu_vqf_status_t sticky_status;
    uint32_t gyro_update_count;
    uint32_t accel_update_count;
    uint32_t rejected_gyro_count;
    uint32_t rejected_accel_count;
    uint32_t invalid_dt_count;
    uint32_t numeric_recovery_count;
    uint32_t covariance_singular_count;
    uint32_t gyro_bias_rebase_count;
    uint32_t rejected_gyro_bias_rebase_count;
    float last_gyro_dt_s;
    float last_accel_dt_s;
    float last_accel_norm_m_s2;
    uint32_t magic;
    bool rest_gyro_reprime_pending;
    bool rest_detected;
    bool have_accel;
} imu_vqf_t;

void imu_vqf_default_params(imu_vqf_params_t *params);

/*
 * Initializes an instance for fixed nominal sample intervals. acc_dt_s may be
 * different from gyro_dt_s for split-rate operation. Passing NULL parameters
 * selects the official defaults.
 */
imu_vqf_status_t imu_vqf_init(imu_vqf_t *vqf,
                              const imu_vqf_params_t *params,
                              float gyro_dt_s,
                              float accel_dt_s);
/*
 * Deterministic embedded profile for the official default parameters at
 * exactly 1 kHz. Unlike imu_vqf_init(), this path does not evaluate
 * platform-libm-dependent filter coefficients at runtime. It fails closed
 * with CONFIG_INVALID for any non-default parameter or non-1 ms period.
 */
imu_vqf_status_t imu_vqf_init_default_1khz_fixed(
    imu_vqf_t *vqf,
    const imu_vqf_params_t *params,
    float gyro_dt_s,
    float accel_dt_s);

/* Resets orientation, bias, filter state, status, and counters; keeps config. */
imu_vqf_status_t imu_vqf_reset(imu_vqf_t *vqf);

/*
 * Gyroscope is body-frame angular velocity in rad/s. Accelerometer is
 * body-frame specific force in m/s^2. Each dt is elapsed time since the
 * previous sample of that sensor.
 */
imu_vqf_status_t imu_vqf_update_gyro(imu_vqf_t *vqf,
                                     const float gyro_rad_s[3],
                                     float dt_s);
imu_vqf_status_t imu_vqf_update_accel(imu_vqf_t *vqf,
                                      const float accel_m_s2[3],
                                      float dt_s);

/*
 * Invalidates only the continuity evidence used by VQF's internal rest
 * detector. Use this when an accelerometer observation is missing, clipped,
 * or otherwise rejected outside VQF while gyro propagation remains valid.
 *
 * Orientation, all low-pass filter states, gyro bias, covariance, update
 * counters, and the most recent accepted accel diagnostics are preserved.
 * A subsequent rest-bias update requires the configured rest_min_time_s dwell
 * to be accumulated again from accepted observations.
 */
imu_vqf_status_t imu_vqf_invalidate_rest_evidence(imu_vqf_t *vqf);

/*
 * Reliability-aware accelerometer update for systems that qualify gravity
 * observations outside VQF.
 *
 * accel_m_s2 must always be the measured physical specific force; do not pass
 * a synthetic blend with predicted gravity. correction_reliability must be
 * finite and in [0, 1]. It scales inclination correction and the information
 * supplied to the motion-bias measurement, while the real-acceleration
 * filters and internal rest observations advance on every accepted sample.
 * At zero reliability no inclination correction is applied and the
 * motion-bias measurement cannot contract covariance. A separately eligible
 * rest-bias measurement may still do so because it is gyro-derived.
 *
 * A rest-bias measurement is permitted only when both VQF's internal rest
 * detector and the caller's independently established rest_eligible input
 * are true. Rest eligibility does not bypass VQF's own gyro/accel checks.
 *
 * Invalid reliability is rejected before any filter, orientation, or bias
 * state advances. The rejected-accelerometer counter increments and
 * IMU_VQF_STATUS_RELIABILITY_INVALID is returned and latched.
 */
imu_vqf_status_t imu_vqf_update_accel_reliable(
    imu_vqf_t *vqf,
    const float accel_m_s2[3],
    float dt_s,
    float correction_reliability,
    bool rest_eligible);

/*
 * Convenience update for equal-rate gyro and accelerometer data. The gyro
 * prediction is performed first, matching the official VQF update order.
 */
imu_vqf_status_t imu_vqf_update(imu_vqf_t *vqf,
                                const float gyro_rad_s[3],
                                const float accel_m_s2[3],
                                float dt_s);

/*
 * Atomically transfers a body-frame gyro-bias correction between an external
 * calibration layer and VQF's residual estimator. Both inputs are biases in
 * rad/s that the caller subtracts from the raw FLU body-frame gyroscope before
 * passing samples to VQF. On success:
 *
 *   residual_new = residual_old + old_external - new_external
 *
 * so the total correction remains continuous. Both orientation quaternions
 * and the accelerometer low-pass/alignment state are preserved exactly.
 * Bias covariance is reset to the conservative initialization covariance;
 * motion-bias and gyro-rest filters are restarted, and all accumulated rest
 * evidence is cleared. Rest cannot be detected or update bias again until one
 * fresh accepted gyro observation passes the gyro-rest checks.
 *
 * The operation rejects atomically if either input, the current residual, or
 * the computed residual is non-finite, or if any computed component is outside
 * the configured bias clip. Rejection never clips or partially applies the
 * transition; only status/sticky diagnostics and the rejected counter change.
 */
imu_vqf_status_t imu_vqf_rebase_external_gyro_bias(
    imu_vqf_t *vqf,
    const float old_external_bias_rad_s[3],
    const float new_external_bias_rad_s[3]);

/*
 * q_WB is scalar-first Hamilton [w, x, y, z] and actively rotates a vector
 * from an FLU body frame into an ENU world frame. With no magnetometer, yaw is
 * relative to reset/startup and will drift with unobservable vertical bias.
 */
bool imu_vqf_get_quaternion(const imu_vqf_t *vqf, float q_wb[4]);
/*
 * Available before the first trusted accelerometer correction. This is the
 * gyro-propagated relative attitude used while the pipeline reports ALIGNING;
 * it must not be presented as gravity-aligned.
 */
bool imu_vqf_get_gyro_propagated_quaternion(const imu_vqf_t *vqf,
                                            float q_wb[4]);
bool imu_vqf_get_relative_yaw(const imu_vqf_t *vqf, float *yaw_rad);
bool imu_vqf_get_gyro_bias(const imu_vqf_t *vqf,
                           float bias_rad_s[3],
                           float *sigma_rad_s);
/* Constant-time status access; does not evaluate derived diagnostics. */
imu_vqf_status_t imu_vqf_get_status(const imu_vqf_t *vqf);
bool imu_vqf_get_diagnostics(const imu_vqf_t *vqf,
                             imu_vqf_diagnostics_t *diagnostics);
bool imu_vqf_is_ready(const imu_vqf_t *vqf);
void imu_vqf_clear_sticky_status(imu_vqf_t *vqf);

#ifdef __cplusplus
}
#endif

#endif
