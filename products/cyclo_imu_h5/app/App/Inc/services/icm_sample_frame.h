/* SPDX-License-Identifier: Apache-2.0 */
#ifndef ICM_SAMPLE_FRAME_H
#define ICM_SAMPLE_FRAME_H

#include "icm42670p.h"
#include "imu_frontend.h"
#include "imu_mount_alignment_policy.h"
#include "imu_pipeline_coordinator.h"

/* The driver and both boot-selected transforms must outlive a sample job. */
typedef struct {
  const imu_frontend_config_t *sensor_to_board;
  const imu_mount_alignment_runtime_rotation_t *board_to_robot;
} icm_sample_transforms_t;

typedef struct {
  imu_frontend_output_t board;
  imu_vec3f_t gyro_robot_rad_s;
  imu_vec3f_t specific_force_robot_m_s2;
  imu_vec3f_t gyro_bias_robot_rad_s;
  bool board_valid;
  bool robot_valid;
  bool internal_error;
} icm_sample_frame_t;

/* Keep the board frame available for level capture. Only valid robot-frame
 * vectors may enter the estimator. */
void icm_sample_frame_prepare(
    icm_sample_frame_t *frame, const icm_sample_transforms_t *transforms,
    const icm42670p_sample_t *sample, const imu_gyro_calibration_t *gyro,
    const imu_accel_calibration_t *accel, bool mount_blocked);

/* With a NULL frame, seed the initial calibration domain at boot. Otherwise
 * use the same calibration objects as prepare. The return value describes
 * sensor calibration before applying the robot transform. */
imu_pipeline_input_flags_t icm_sample_calibration_snapshot(
    imu_pipeline_calibration_meaning_t *meaning,
    const icm_sample_transforms_t *transforms, const icm_sample_frame_t *frame,
    const imu_gyro_calibration_t *gyro, const imu_accel_calibration_t *accel);

#endif
