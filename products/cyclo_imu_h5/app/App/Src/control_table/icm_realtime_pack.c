/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_realtime_pack.h"
#include "icm_imu_public_contract.h"
#include "icm_raw_snapshot.h"
#include "imu_profile.h"
#include <math.h>

#if ICM_IMU_PROFILE_DETAIL
#include "cyclo_stm32_timebase.h"
static inline void mark(uint32_t *start, uint32_t phase)
{
  imu_profile_detail_observe(phase, cyclo_stm32_timebase_cycles_now() - *start);
  *start = cyclo_stm32_timebase_cycles_now();
}
#else
#define mark(start, phase) ((void)0)
#endif

/* The REV07 map is fixed. Check every constant address at compile time.
 * Small constant-size copies permit unaligned fields without aliasing casts. */
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
#define WRITE_LE(dst, src) memcpy((dst), &(src), sizeof(src))
#else
/* Portable fallback for host-side tooling. */
static void write_le(uint8_t *data, uint64_t value, size_t width)
{
  for (size_t i = 0; i < width; ++i) {
    data[i] = (uint8_t)(value >> (8u * i));
  }
}
#define WRITE_LE(dst, src) write_le((dst), (uint64_t)(src), sizeof(src))
#endif
#define STORE(member, base, field, type, value) do {                         \
    _Static_assert((field) >= (base) &&                                      \
                   (field) - (base) + sizeof(type) <= sizeof(snapshot->member), \
                   #field " is outside " #member);                            \
    const type encoded = (type)(value);                                      \
    WRITE_LE(snapshot->member + ((field) - (base)), encoded);                \
  } while (0)

#define PRIMARY(field, type, value) STORE(primary_imu, CT_PRIMARY_IMU_ADDR, field, type, value)
#define SENSOR(field, type, value)  STORE(sensor_diag, CT_SENSOR_DIAG_ADDR, field, type, value)
#define GYRO(field, type, value)    STORE(gyro_cal, CT_GYRO_CAL_ADDR, field, type, value)
#define OUTPUT(field, type, value)  STORE(production_imu, CT_PRODUCTION_IMU_ADDR, field, type, value)

/* Quaternion rounding uses binary32. The signed delta-angle conversion has
 * a different range and rounding contract. */
static int32_t quaternion_q30(float q)
{
  if (q > 1.0f) q = 1.0f;
  if (q < -1.0f) q = -1.0f;
  const float scaled = q * 1073741824.0f;
  return (int32_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

void icm_realtime_pack(icm_realtime_snapshot_t *snapshot,
                       const icm42670p_sample_t *sample,
                       const imu_pipeline_output_t *output,
                       const icm_snapshot_calibration_t *calibration)
{
#if ICM_IMU_PROFILE_DETAIL
  uint32_t start = cyclo_stm32_timebase_cycles_now();
#endif
  icm_raw_snapshot_pack(snapshot->raw_native, sample);
  const uint32_t valid = icm_imu_public_validity_flags(output->validity);
  const uint32_t faults = icm_imu_public_fault_flags(output->latched_faults);
  const float dt = (float)output->integration_dt_ns * 0.000000001f;
  const bool has_rate = dt > 0.0f && (valid & ICM_IMU_VALIDITY_DELTA_ANGLE);
  const bool has_accel = dt > 0.0f && (valid & ICM_IMU_VALIDITY_DELTA_VELOCITY);
  const float gx = has_rate ? output->delta_angle_flu_rad.x / dt - output->gyro_residual_flu_rad_s.x : 0.0f;
  const float gy = has_rate ? output->delta_angle_flu_rad.y / dt - output->gyro_residual_flu_rad_s.y : 0.0f;
  const float gz = has_rate ? output->delta_angle_flu_rad.z / dt - output->gyro_residual_flu_rad_s.z : 0.0f;
  const float ax = has_accel ? output->delta_velocity_flu_m_s.x / dt : 0.0f;
  const float ay = has_accel ? output->delta_velocity_flu_m_s.y / dt : 0.0f;
  const float az = has_accel ? output->delta_velocity_flu_m_s.z / dt : 0.0f;
  const bool finite_q = isfinite(output->q_wb.w) && isfinite(output->q_wb.x) &&
                        isfinite(output->q_wb.y) && isfinite(output->q_wb.z);
  mark(&start, ICM_IMU_PROFILE_SNAPSHOT_PREPARE);

  PRIMARY(ICM_CT_IMU_TIMESTAMP, uint32_t, output->interval_end_time_us);
  PRIMARY(ICM_CT_GYRO_X_Q20, int32_t, icm_imu_public_float_to_q20(gx));
  PRIMARY(ICM_CT_GYRO_Y_Q20, int32_t, icm_imu_public_float_to_q20(gy));
  PRIMARY(ICM_CT_GYRO_Z_Q20, int32_t, icm_imu_public_float_to_q20(gz));
  PRIMARY(ICM_CT_ACCEL_X_Q20, int32_t, icm_imu_public_float_to_q20(ax));
  PRIMARY(ICM_CT_ACCEL_Y_Q20, int32_t, icm_imu_public_float_to_q20(ay));
  PRIMARY(ICM_CT_ACCEL_Z_Q20, int32_t, icm_imu_public_float_to_q20(az));
  PRIMARY(ICM_CT_QUAT_W_Q30, int32_t, quaternion_q30(finite_q ? output->q_wb.w : 1.0f));
  PRIMARY(ICM_CT_QUAT_X_Q30, int32_t, quaternion_q30(finite_q ? output->q_wb.x : 0.0f));
  PRIMARY(ICM_CT_QUAT_Y_Q30, int32_t, quaternion_q30(finite_q ? output->q_wb.y : 0.0f));
  PRIMARY(ICM_CT_QUAT_Z_Q30, int32_t, quaternion_q30(finite_q ? output->q_wb.z : 0.0f));
  PRIMARY(ICM_CT_SAMPLE_COUNT, uint32_t, sample->sample_count);
  PRIMARY(ICM_CT_ORIENTATION_STATUS, uint8_t, icm_imu_public_orientation_status(output));
  PRIMARY(ICM_CT_ORIENTATION_FRAME, uint8_t, ICM_ORIENTATION_FRAME_ENU);
  PRIMARY(ICM_CT_GYRO_CAL_STATUS, uint8_t, calibration->status);
  PRIMARY(ICM_CT_IMU_STATUS, uint8_t, sample->status);
  mark(&start, ICM_IMU_PROFILE_SNAPSHOT_PRIMARY);

  SENSOR(ICM_CT_IMU_SOURCE_RATE_HZ, uint16_t, sample->source_rate_hz);
  SENSOR(ICM_CT_IMU_SAMPLE_PERIOD_US, uint16_t, sample->sample_period_us);
  SENSOR(ICM_CT_TEMPERATURE, int16_t, sample->temperature_cdeg);
  SENSOR(ICM_CT_CHIP_ID, uint8_t, sample->chip == ICM42670P_CHIP_42688P ?
                                  ICM_CHIP_ID_42688P : ICM_CHIP_ID_UNKNOWN);
  SENSOR(ICM_CT_WHO_AM_I, uint8_t, sample->who_am_i);
  SENSOR(ICM_CT_FIFO_TS_DELTA_US, uint16_t, sample->fifo_timestamp_delta_us);
  SENSOR(ICM_CT_FIFO_TS_DELTA_MIN_US, uint16_t, sample->fifo_timestamp_delta_min_us);
  SENSOR(ICM_CT_FIFO_TS_DELTA_MAX_US, uint16_t, sample->fifo_timestamp_delta_max_us);
  SENSOR(ICM_CT_FIFO_MAX_BACKLOG, uint8_t, sample->fifo_max_backlog_samples);
  SENSOR(ICM_CT_FIFO_TIMING_STATUS, uint8_t, sample->fifo_timing_status);
  SENSOR(ICM_CT_IMU_UPDATE_COUNT, uint32_t, sample->native_update_count);
  SENSOR(ICM_CT_FIFO_INVALID_TS_COUNT, uint32_t, sample->fifo_invalid_timestamp_count);
  SENSOR(ICM_CT_FIFO_BACKLOG_RESET_COUNT, uint32_t, sample->fifo_backlog_reset_count);
  SENSOR(ICM_CT_FIFO_SKIPPED_COUNT, uint32_t, sample->fifo_skipped_sample_count);
  mark(&start, ICM_IMU_PROFILE_SNAPSHOT_SENSOR_DIAG);

  GYRO(ICM_CT_GYRO_BIAS_X_Q20, int32_t, icm_imu_public_float_to_q20(calibration->bias_rad_s[0]));
  GYRO(ICM_CT_GYRO_BIAS_Y_Q20, int32_t, icm_imu_public_float_to_q20(calibration->bias_rad_s[1]));
  GYRO(ICM_CT_GYRO_BIAS_Z_Q20, int32_t, icm_imu_public_float_to_q20(calibration->bias_rad_s[2]));
  GYRO(ICM_CT_ORI_GYRO_SOURCE_CHANGES, uint32_t, calibration->source_changes);
  GYRO(ICM_CT_GYRO_CAL_SAMPLE_COUNT, uint16_t, calibration->sample_count);
  mark(&start, ICM_IMU_PROFILE_SNAPSHOT_GYRO_CAL);

  OUTPUT(ICM_CT_IMU_SEQUENCE, uint32_t, output->sequence);
  OUTPUT(ICM_CT_INTEGRATION_END_TIME_US, uint64_t, output->interval_end_time_us);
  OUTPUT(ICM_CT_INTEGRATION_DT_NS, uint32_t, output->integration_dt_ns);
  OUTPUT(ICM_CT_DELTA_ANGLE_X_Q30, int32_t, icm_imu_public_float_to_q30(output->delta_angle_flu_rad.x));
  OUTPUT(ICM_CT_DELTA_ANGLE_Y_Q30, int32_t, icm_imu_public_float_to_q30(output->delta_angle_flu_rad.y));
  OUTPUT(ICM_CT_DELTA_ANGLE_Z_Q30, int32_t, icm_imu_public_float_to_q30(output->delta_angle_flu_rad.z));
  OUTPUT(ICM_CT_DELTA_VELOCITY_X_Q24, int32_t, icm_imu_public_float_to_q24(output->delta_velocity_flu_m_s.x));
  OUTPUT(ICM_CT_DELTA_VELOCITY_Y_Q24, int32_t, icm_imu_public_float_to_q24(output->delta_velocity_flu_m_s.y));
  OUTPUT(ICM_CT_DELTA_VELOCITY_Z_Q24, int32_t, icm_imu_public_float_to_q24(output->delta_velocity_flu_m_s.z));
  OUTPUT(ICM_CT_IMU_VALIDITY_FLAGS, uint32_t, valid);
  OUTPUT(ICM_CT_IMU_LATCHED_FAULT_FLAGS, uint32_t, faults);
  OUTPUT(ICM_CT_CALIBRATION_GENERATION, uint32_t, output->calibration_generation);
  OUTPUT(ICM_CT_IMU_PROFILE_ID, uint16_t, output->profile_id);
  OUTPUT(ICM_CT_ESTIMATOR_MODE, uint8_t, ICM_ESTIMATOR_MODE_VQF_6D);
  OUTPUT(ICM_CT_GYRO_CAL_RESULT, uint8_t, calibration->result);
  mark(&start, ICM_IMU_PROFILE_SNAPSHOT_PRODUCTION);
#if ICM_CT_DEBUG_DIAGNOSTICS
  /* Legacy host fixtures only. REV07 reserves these registers. */
  memset(snapshot->orientation_diag, 0, sizeof(snapshot->orientation_diag));
#endif
}
