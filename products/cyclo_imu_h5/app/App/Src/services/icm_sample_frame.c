/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_sample_frame.h"

#include <string.h>

#ifndef ICM_MOUNT_ALIGNMENT_AB_BYPASS
#error "ICM_MOUNT_ALIGNMENT_AB_BYPASS must be provided by the target build"
#endif

static bool board_to_robot(const icm_sample_transforms_t *transforms,
                           const imu_vec3f_t *board, imu_vec3f_t *robot)
{
#if ICM_MOUNT_ALIGNMENT_AB_BYPASS
  (void)transforms;
  *robot = *board;
  return true;
#else
  return imu_mount_alignment_runtime_rotation_apply(
      transforms->board_to_robot, board, robot);
#endif
}

void icm_sample_frame_prepare(
    icm_sample_frame_t *frame, const icm_sample_transforms_t *transforms,
    const icm42670p_sample_t *sample, const imu_gyro_calibration_t *gyro,
    const imu_accel_calibration_t *accel, bool mount_blocked)
{
  icm42688_fifo_physical_t physical;
  for (unsigned int axis = 0u; axis < 3u; ++axis) {
    physical.accel_g[axis] = sample->accel_g[axis];
    physical.gyro_rad_s[axis] = sample->gyro_rad_s[axis];
  }
  physical.temperature_cdeg = sample->temperature_cdeg;
  physical.timestamp_raw = sample->fifo_sensor_timestamp_raw;
  physical.clip_flags = sample->clip_flags;
  physical.temperature_valid = (sample->status & ICM42670P_STATUS_ONLINE) != 0u;

  frame->board_valid = imu_frontend_process_physical(
      transforms->sensor_to_board, &physical, gyro, accel, &frame->board);
  /* The frontend already validated the immutable matrix on success. */
  frame->internal_error = !frame->board_valid &&
      !imu_frontend_config_valid(transforms->sensor_to_board);
#if ICM_MOUNT_ALIGNMENT_AB_BYPASS
  mount_blocked = false;
#else
  frame->internal_error |= !transforms->board_to_robot->valid;
#endif
  frame->robot_valid = false;
  if (!frame->board_valid || mount_blocked || frame->internal_error) {
    return;
  }
  frame->robot_valid =
      board_to_robot(transforms, &frame->board.gyro_body_rad_s,
                     &frame->gyro_robot_rad_s) &&
      board_to_robot(transforms, &frame->board.specific_force_body_m_s2,
                     &frame->specific_force_robot_m_s2) &&
      board_to_robot(transforms, &frame->board.gyro_bias_body_rad_s,
                     &frame->gyro_bias_robot_rad_s);
  frame->internal_error = !frame->robot_valid;
}

static bool calibrated_robot_bias(
    const icm_sample_transforms_t *transforms, const icm_sample_frame_t *frame,
    const imu_gyro_calibration_t *gyro, imu_vec3f_t *bias)
{
  if (frame != NULL && frame->robot_valid) {
    *bias = frame->gyro_bias_robot_rad_s;
    return true;
  }
  if (frame != NULL && frame->board_valid) {
    return board_to_robot(transforms, &frame->board.gyro_bias_body_rad_s, bias);
  }

  /* Boot and rejected samples have no usable frame. Preserve the existing
   * calibration domain by rotating the bias itself, never the invalid data. */
  imu_vec3f_t sensor;
  imu_vec3f_t board;
  imu_gyro_calibration_get_bias(gyro, &sensor.x, &sensor.y, &sensor.z);
  return imu_frontend_rotate_sensor_to_body(transforms->sensor_to_board,
                                            sensor, &board) &&
         board_to_robot(transforms, &board, bias);
}

imu_pipeline_input_flags_t icm_sample_calibration_snapshot(
    imu_pipeline_calibration_meaning_t *meaning,
    const icm_sample_transforms_t *transforms, const icm_sample_frame_t *frame,
    const imu_gyro_calibration_t *gyro, const imu_accel_calibration_t *accel)
{
  const bool has_board = frame != NULL && frame->board_valid;
  const bool gyro_valid = has_board ? frame->board.gyro_calibrated :
                                      imu_gyro_calibration_bias_valid(gyro);
  const bool accel_valid = has_board ? frame->board.accel_calibrated :
                                       imu_accel_calibration_valid(accel);
  imu_pipeline_input_flags_t flags = 0u;
  memset(meaning, 0, sizeof(*meaning));
  if (gyro_valid) {
    imu_vec3f_t bias;
    flags |= IMU_PIPELINE_INPUT_GYRO_CALIBRATED;
    if (calibrated_robot_bias(transforms, frame, gyro, &bias)) {
      meaning->gyro_valid = true;
      meaning->gyro_bias_body_rad_s[0] = bias.x;
      meaning->gyro_bias_body_rad_s[1] = bias.y;
      meaning->gyro_bias_body_rad_s[2] = bias.z;
    }
  }
  if (accel_valid) {
    flags |= IMU_PIPELINE_INPUT_ACCEL_CALIBRATED;
    meaning->accel_valid = true;
    imu_accel_calibration_get_bias(accel, &meaning->accel_bias_g[0],
                                  &meaning->accel_bias_g[1], &meaning->accel_bias_g[2]);
    imu_accel_calibration_get_scale(accel, &meaning->accel_scale[0],
                                   &meaning->accel_scale[1], &meaning->accel_scale[2]);
  } else {
    for (unsigned int axis = 0; axis < 3u; ++axis) {
      meaning->accel_scale[axis] = 1.0f;
    }
  }
  return flags;
}
