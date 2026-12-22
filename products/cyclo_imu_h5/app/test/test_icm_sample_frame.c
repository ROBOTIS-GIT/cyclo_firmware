/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_sample_frame.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
  imu_frontend_config_t sensor = {
    .sensor_to_body = {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}},
  };
  imu_mount_alignment_runtime_rotation_t mount = {
    .matrix = {{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}}, .valid = true,
  };
  const icm_sample_transforms_t transforms = {&sensor, &mount};
  icm42670p_sample_t sample = {
    .status = ICM42670P_STATUS_ONLINE, .accel_g = {0.0f, 0.0f, 1.0f},
    .gyro_rad_s = {0.1f, 0.2f, 0.3f},
  };
  icm_sample_frame_t frame;
  imu_gyro_calibration_t gyro;
  imu_accel_calibration_t accel;
  imu_pipeline_calibration_meaning_t initial;
  imu_pipeline_calibration_meaning_t current;
  imu_gyro_calibration_init(&gyro);
  imu_accel_calibration_init(&accel);
  assert(imu_gyro_calibration_set_bias(&gyro, 0.01f, 0.02f, 0.03f));
  assert(icm_sample_calibration_snapshot(&initial, &transforms, NULL, &gyro, &accel) ==
         IMU_PIPELINE_INPUT_GYRO_CALIBRATED);
  assert(initial.gyro_valid && !initial.accel_valid && initial.accel_scale[2] == 1.0f);

  icm_sample_frame_prepare(&frame, &transforms, &sample, &gyro, &accel, false);
  assert(frame.robot_valid && frame.board_valid && !frame.internal_error);
  assert(frame.board.gyro_bias_body_rad_s.x == -0.02f);
  assert(frame.gyro_bias_robot_rad_s.x ==
         (ICM_MOUNT_ALIGNMENT_AB_BYPASS ? -0.02f : 0.03f));
  assert(icm_sample_calibration_snapshot(&current, &transforms, &frame, &gyro, &accel) ==
         IMU_PIPELINE_INPUT_GYRO_CALIBRATED);
  assert(memcmp(&initial, &current, sizeof(initial)) == 0);

  /* A blocked mount is distinct from invalid sensor data. Neither may
   * introduce a false change of calibration generation. */
  icm_sample_frame_prepare(&frame, &transforms, &sample, &gyro, &accel, true);
  assert(frame.board_valid && !frame.internal_error);
  assert(frame.robot_valid == (ICM_MOUNT_ALIGNMENT_AB_BYPASS != 0));
  (void)icm_sample_calibration_snapshot(&current, &transforms, &frame, &gyro, &accel);
  assert(memcmp(&initial, &current, sizeof(initial)) == 0);

  sample.accel_g[0] = NAN;
  icm_sample_frame_prepare(&frame, &transforms, &sample, &gyro, &accel, false);
  assert(!frame.board_valid && !frame.robot_valid && !frame.internal_error);
  (void)icm_sample_calibration_snapshot(&current, &transforms, &frame, &gyro, &accel);
  assert(memcmp(&initial, &current, sizeof(initial)) == 0);

  sample.accel_g[0] = 0.0f;
  mount.valid = false;
  icm_sample_frame_prepare(&frame, &transforms, &sample, &gyro, &accel, false);
  assert(frame.board_valid && frame.internal_error == (ICM_MOUNT_ALIGNMENT_AB_BYPASS == 0));
  assert(icm_sample_calibration_snapshot(&current, &transforms, &frame, &gyro, &accel) ==
         IMU_PIPELINE_INPUT_GYRO_CALIBRATED);
  assert(current.gyro_valid == (ICM_MOUNT_ALIGNMENT_AB_BYPASS != 0));

  sensor.sensor_to_body[0][1] = 0;
  icm_sample_frame_prepare(&frame, &transforms, &sample, &gyro, &accel, false);
  assert(!frame.board_valid && !frame.robot_valid && frame.internal_error);
  puts("ICM sample frame tests passed");
  return 0;
}
