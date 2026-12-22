/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Small stationary gyro bias estimator for embedded IMU firmware.
 */

#ifndef IMU_GYRO_CALIBRATION_H
#define IMU_GYRO_CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_GYRO_CAL_STATUS_VALID       (1u << 0)
#define IMU_GYRO_CAL_STATUS_CALIBRATING (1u << 1)
#define IMU_GYRO_CAL_STATUS_MOTION      (1u << 2)
/* Also reports an unusable sample clock; no separate clock-fault bit exists. */
#define IMU_GYRO_CAL_STATUS_TIMEOUT     (1u << 3)
#define IMU_GYRO_CAL_STATUS_SATURATED   (1u << 4)
#define IMU_GYRO_CAL_STATUS_IMU_OFFLINE (1u << 5)

/*
 * A restored bias must be physically reachable by this calibrator's
 * stationary-sample gate. The bound is on the three-axis vector norm, not on
 * each component independently.
 */
#define IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S 0.0872664626f

/*
 * The current persistence interface stores each component in signed Q20.
 * Component-wise round-to-nearest can increase a three-axis norm by at most
 * sqrt(3) / (2 * 2^20). The slightly rounded-up constant below is only an
 * input allowance for restoring that representation; accepted values are
 * normalized back inside IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S before use.
 */
#define IMU_GYRO_CAL_Q20_RESTORE_NORM_TOLERANCE_RAD_S \
    (0.866026f / 1048576.0f)

/*
 * Structural continuity fence for the calibration window. A duplicate sample
 * time or an interval above 10 ms discards the current stationary evidence.
 * This is an integrity bound, not a hardware-qualified tuning parameter.
 */
#define IMU_GYRO_CAL_MAX_SAMPLE_INTERVAL_US UINT32_C(10000)

typedef struct {
    float bias_x_rad_s;
    float bias_y_rad_s;
    float bias_z_rad_s;
    float sum_x_rad_s;
    float sum_y_rad_s;
    float sum_z_rad_s;
    uint32_t stable_time_us;
    uint32_t elapsed_time_us;
    uint32_t last_timestamp_us;
    uint32_t stable_last_timestamp_us;
    uint32_t attempt_count;
    uint16_t sample_count;
    uint8_t status;

    /*
     * Appended implementation state preserves the offsets of all legacy
     * members. Callers must treat the complete structure as opaque state.
     */
    float sum_x_compensation_rad_s;
    float sum_y_compensation_rad_s;
    float sum_z_compensation_rad_s;
    bool timestamp_initialized;
    bool stable_timestamp_initialized;
} imu_gyro_calibration_t;

void imu_gyro_calibration_init(imu_gyro_calibration_t *cal);
void imu_gyro_calibration_start(imu_gyro_calibration_t *cal);
void imu_gyro_calibration_clear_bias(imu_gyro_calibration_t *cal);
/*
 * Discards only the active stationary-evidence window after an upstream
 * transport, FIFO, timestamp, or clipping rejection. A completed/restored bias
 * is unchanged. The next accepted sample begins a new contiguous window.
 */
void imu_gyro_calibration_reset_evidence(imu_gyro_calibration_t *cal);

/*
 * Restores an externally persisted sensor-frame bias. Rejection is atomic:
 * non-finite values or a vector norm above the physical bound plus the Q20
 * restoration allowance leave the instance byte-for-byte unchanged. A value
 * in that allowance is normalized to the physical bound before use.
 */
bool imu_gyro_calibration_set_bias(imu_gyro_calibration_t *cal,
                                   float bias_x_rad_s,
                                   float bias_y_rad_s,
                                   float bias_z_rad_s);
uint8_t imu_gyro_calibration_update(imu_gyro_calibration_t *cal,
                                    float gyro_x_rad_s,
                                    float gyro_y_rad_s,
                                    float gyro_z_rad_s,
                                    float accel_x_g,
                                    float accel_y_g,
                                    float accel_z_g,
                                    bool input_saturated,
                                    uint32_t timestamp_us);
void imu_gyro_calibration_get_bias(const imu_gyro_calibration_t *cal,
                                   float *bias_x_rad_s,
                                   float *bias_y_rad_s,
                                   float *bias_z_rad_s);
bool imu_gyro_calibration_bias_valid(const imu_gyro_calibration_t *cal);
uint8_t imu_gyro_calibration_get_status(const imu_gyro_calibration_t *cal);
uint16_t imu_gyro_calibration_get_sample_count(const imu_gyro_calibration_t *cal);

#ifdef __cplusplus
}
#endif

#endif
