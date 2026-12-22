/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * HAL-independent ICM-42688 raw-to-calibrated-body-frame frontend.
 */

#ifndef IMU_FRONTEND_H
#define IMU_FRONTEND_H

#include <stdbool.h>
#include <stdint.h>

#include "icm42688_fifo_codec.h"
#include "imu_accel_calibration.h"
#include "imu_core_frame.h"
#include "imu_gyro_calibration.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_FRONTEND_STANDARD_GRAVITY_M_S2 9.80665f

typedef struct {
    /*
     * Proper signed-permutation rotation, rows = body FLU axes and columns =
     * sensor axes. Production firmware must populate this from its immutable
     * board/build manifest; there is no universal C5 mounting rotation.
     *
     * The legacy/default test configuration is the REV03 mapping:
     *   body_x = -sensor_z, body_y = sensor_y, body_z = sensor_x.
     */
    int8_t sensor_to_body[3][3];
} imu_frontend_config_t;

typedef struct {
    imu_vec3f_t raw_accel_sensor_g;
    imu_vec3f_t raw_gyro_sensor_rad_s;
    imu_vec3f_t calibrated_accel_sensor_g;
    imu_vec3f_t calibrated_gyro_sensor_rad_s;
    imu_vec3f_t specific_force_body_m_s2;
    imu_vec3f_t gyro_body_rad_s;
    imu_vec3f_t gyro_bias_body_rad_s;
    int16_t temperature_cdeg;
    uint16_t sensor_timestamp_raw;
    uint8_t clip_flags;
    bool temperature_valid;
    bool gyro_calibrated;
    bool accel_calibrated;
} imu_frontend_output_t;

/*
 * Legacy REV03 test/replay default. Board firmware must not use this as a
 * mounting-profile selector.
 */
void imu_frontend_default_config(imu_frontend_config_t *config);
bool imu_frontend_config_valid(const imu_frontend_config_t *config);

/*
 * Apply the declared proper sensor-to-body rotation without calibration or
 * unit conversion. This keeps calibration-transition provenance in exactly
 * the same body frame as the sample path.
 */
bool imu_frontend_rotate_sensor_to_body(
    const imu_frontend_config_t *config,
    imu_vec3f_t sensor,
    imu_vec3f_t *body);

/*
 * Translate six-position accelerometer-calibration pose metadata across the
 * same signed-permutation mount transform used for samples. These functions
 * do not rotate sample data or calibration coefficients.
 *
 * The calibration engine and persistence remain sensor-native. Public
 * commands/status use body FLU, so the application converts a requested body
 * pose to a sensor pose before collection and converts current/captured
 * sensor poses back to body poses for publication. Pose NONE (auto-detect)
 * maps to itself. Outputs are cleared to NONE/zero on every failure.
 */
bool imu_frontend_accel_pose_sensor_to_body(
    const imu_frontend_config_t *config,
    uint8_t sensor_pose,
    uint8_t *body_pose);
bool imu_frontend_accel_pose_body_to_sensor(
    const imu_frontend_config_t *config,
    uint8_t body_pose,
    uint8_t *sensor_pose);
bool imu_frontend_accel_pose_mask_sensor_to_body(
    const imu_frontend_config_t *config,
    uint8_t sensor_pose_mask,
    uint8_t *body_pose_mask);

/*
 * Apply the exact production calibration and sensor-to-body transform to
 * physical sensor-frame samples. NULL or non-VALID calibration is passed
 * through but reported explicitly in the output. A calibration that claims
 * VALID but fails its semantic checks is rejected as corrupt. When output is
 * non-NULL, every failure clears it so stale or partially converted data
 * cannot be consumed.
 */
bool imu_frontend_process_physical(
    const imu_frontend_config_t *config,
    const icm42688_fifo_physical_t *physical,
    const imu_gyro_calibration_t *gyro_calibration,
    const imu_accel_calibration_t *accel_calibration,
    imu_frontend_output_t *output);

/*
 * Replay entry point: packet decode, scale conversion, calibration and frame
 * transform are identical to the target firmware path. When output is
 * non-NULL, every non-OK result clears it.
 */
icm42688_fifo_codec_status_t imu_frontend_decode_packet(
    const imu_frontend_config_t *config,
    const uint8_t *packet,
    size_t packet_length,
    const imu_gyro_calibration_t *gyro_calibration,
    const imu_accel_calibration_t *accel_calibration,
    imu_frontend_output_t *output);

#ifdef __cplusplus
}
#endif

#endif
