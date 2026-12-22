/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host-guided six-position accelerometer calibration for embedded IMU firmware.
 *
 * Pose identifiers always describe the coordinate frame of the samples passed
 * to imu_accel_calibration_update(). The calibration core is intentionally
 * unaware of board mounting. ICM-42688 firmware supplies sensor-native samples
 * here so its diagonal bias/scale solution and persisted coefficients remain
 * sensor-native; the application translates public body-frame pose metadata at
 * the sensor/body boundary without rotating a sample a second time.
 */

#ifndef IMU_ACCEL_CALIBRATION_H
#define IMU_ACCEL_CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_ACCEL_CAL_POSE_NONE        0u
#define IMU_ACCEL_CAL_POSE_POS_X       1u
#define IMU_ACCEL_CAL_POSE_NEG_X       2u
#define IMU_ACCEL_CAL_POSE_POS_Y       3u
#define IMU_ACCEL_CAL_POSE_NEG_Y       4u
#define IMU_ACCEL_CAL_POSE_POS_Z       5u
#define IMU_ACCEL_CAL_POSE_NEG_Z       6u

#define IMU_ACCEL_CAL_POSE_MASK_ALL    0x7eu

/*
 * Semantic safety bound for accepted calibration data, in g per axis.
 *
 * This deliberately loose limit rejects corrupt or nonsensical persisted
 * values; it is not a sensor-accuracy specification or a hardware-qualified
 * calibration threshold. Hardware characterization may justify tightening it.
 */
#define IMU_ACCEL_CAL_MAX_ABS_BIAS_G    2.0f

#define IMU_ACCEL_CAL_STATUS_VALID       (1u << 0)
#define IMU_ACCEL_CAL_STATUS_COLLECTING  (1u << 1)
#define IMU_ACCEL_CAL_STATUS_MOTION      (1u << 2)
#define IMU_ACCEL_CAL_STATUS_TIMEOUT     (1u << 3)
#define IMU_ACCEL_CAL_STATUS_SATURATED   (1u << 4)
#define IMU_ACCEL_CAL_STATUS_IMU_OFFLINE (1u << 5)
#define IMU_ACCEL_CAL_STATUS_SOLVE_ERROR (1u << 6)
#define IMU_ACCEL_CAL_STATUS_EEP_SAVED   (1u << 7)

typedef struct {
    float bias_g[3];
    float scale[3];
    float pose_avg_g[6][3];
    float sum_g[3];
    uint32_t stable_time_us;
    uint32_t elapsed_time_us;
    uint32_t last_timestamp_us;
    uint32_t stable_last_timestamp_us;
    uint32_t attempt_count;
    uint16_t sample_count;
    uint8_t current_pose;
    uint8_t captured_pose_mask;
    uint8_t status;
    bool auto_detect_pose;
    bool last_timestamp_initialized;
} imu_accel_calibration_t;

void imu_accel_calibration_init(imu_accel_calibration_t *cal);
void imu_accel_calibration_clear(imu_accel_calibration_t *cal);
bool imu_accel_calibration_start_pose(imu_accel_calibration_t *cal, uint8_t pose);
/*
 * Discards only the active pose averaging window after an upstream integrity
 * rejection. Previously captured faces remain available to the caller, which
 * must track whether the complete six-face transaction is still saveable.
 */
void imu_accel_calibration_reset_evidence(imu_accel_calibration_t *cal);
/*
 * Records a transport/admission rejection in authoritative calibration state
 * without admitting the sample into a pose window.
 */
uint8_t imu_accel_calibration_reject_sample(
    imu_accel_calibration_t *cal,
    bool input_saturated,
    bool imu_online);
uint8_t imu_accel_calibration_update(imu_accel_calibration_t *cal,
                                     float accel_x_g,
                                     float accel_y_g,
                                     float accel_z_g,
                                     float gyro_x_rad_s,
                                     float gyro_y_rad_s,
                                     float gyro_z_rad_s,
                                     bool input_saturated,
                                     bool imu_online,
                                     uint32_t timestamp_us);
bool imu_accel_calibration_solve(imu_accel_calibration_t *cal);
bool imu_accel_calibration_set(imu_accel_calibration_t *cal,
                               const float bias_g[3],
                               const float scale[3],
                               uint8_t captured_pose_mask);
void imu_accel_calibration_correct(const imu_accel_calibration_t *cal,
                                   float accel_x_g,
                                   float accel_y_g,
                                   float accel_z_g,
                                   float *out_x_g,
                                   float *out_y_g,
                                   float *out_z_g);
bool imu_accel_calibration_valid(const imu_accel_calibration_t *cal);
uint8_t imu_accel_calibration_get_status(const imu_accel_calibration_t *cal);
uint16_t imu_accel_calibration_get_sample_count(const imu_accel_calibration_t *cal);
uint8_t imu_accel_calibration_get_current_pose(const imu_accel_calibration_t *cal);
uint8_t imu_accel_calibration_get_captured_pose_mask(const imu_accel_calibration_t *cal);
void imu_accel_calibration_get_bias(const imu_accel_calibration_t *cal,
                                    float *bias_x_g,
                                    float *bias_y_g,
                                    float *bias_z_g);
void imu_accel_calibration_get_scale(const imu_accel_calibration_t *cal,
                                     float *scale_x,
                                     float *scale_y,
                                     float *scale_z);

#ifdef __cplusplus
}
#endif

#endif
