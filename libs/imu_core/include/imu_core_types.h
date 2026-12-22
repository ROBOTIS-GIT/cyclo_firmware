/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Common, allocation-free IMU data types.
 */

#ifndef IMU_CORE_TYPES_H
#define IMU_CORE_TYPES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_CORE_STANDARD_GRAVITY_M_S2 (9.80665f)

typedef struct {
    float x;
    float y;
    float z;
} imu_vec3f_t;

/*
 * Scalar-first Hamilton quaternion.  A quaternion named q_a_from_b rotates a
 * vector expressed in frame b into frame a:
 *
 *     v_a = q_a_from_b (0, v_b) conjugate(q_a_from_b)
 */
typedef struct {
    float w;
    float x;
    float y;
    float z;
} imu_quatf_t;

typedef uint32_t imu_validity_t;

#define IMU_VALID_GYRO             (UINT32_C(1) << 0)
#define IMU_VALID_ACCEL            (UINT32_C(1) << 1)
#define IMU_VALID_TEMPERATURE      (UINT32_C(1) << 2)
#define IMU_VALID_SENSOR_TICK      (UINT32_C(1) << 3)
#define IMU_VALID_SENSOR_TIME      (UINT32_C(1) << 4)
#define IMU_VALID_MCU_TIME         (UINT32_C(1) << 5)
#define IMU_VALID_SEQUENCE         (UINT32_C(1) << 6)
#define IMU_VALID_DELTA_ANGLE      (UINT32_C(1) << 7)
#define IMU_VALID_DELTA_VELOCITY   (UINT32_C(1) << 8)
#define IMU_VALID_INTERVAL         (UINT32_C(1) << 9)

typedef uint32_t imu_sample_flags_t;

#define IMU_SAMPLE_FLAG_GYRO_SATURATED  (UINT32_C(1) << 0)
#define IMU_SAMPLE_FLAG_ACCEL_SATURATED (UINT32_C(1) << 1)
#define IMU_SAMPLE_FLAG_GYRO_CLIPPED    (UINT32_C(1) << 2)
#define IMU_SAMPLE_FLAG_ACCEL_CLIPPED   (UINT32_C(1) << 3)
#define IMU_SAMPLE_FLAG_FIFO_GAP        (UINT32_C(1) << 4)
#define IMU_SAMPLE_FLAG_FIFO_OVERFLOW   (UINT32_C(1) << 5)
#define IMU_SAMPLE_FLAG_INTERPOLATED    (UINT32_C(1) << 6)
#define IMU_SAMPLE_FLAG_CLOCK_ESTIMATED (UINT32_C(1) << 7)
#define IMU_SAMPLE_FLAG_SELF_TEST       (UINT32_C(1) << 8)

/*
 * gyro_rad_s and accel_m_s2 must use the same right-handed coordinate frame.
 * accel_m_s2 is specific force, not gravity with a sign chosen for attitude
 * display.  sensor_time_ticks is the unwrapped native sensor time.
 * FIFO_GAP/FIFO_OVERFLOW describe a discontinuity immediately before the
 * flagged sample; once emitted, that sample may be a clean boundary for the
 * following interval.
 */
typedef struct {
    uint32_t sequence;
    uint32_t sensor_tick;
    uint64_t sensor_time_ticks;
    uint64_t mcu_time_us;
    imu_vec3f_t gyro_rad_s;
    imu_vec3f_t accel_m_s2;
    float temperature_c;
    imu_validity_t valid;
    imu_sample_flags_t flags;
    /*
     * Canonicalizes the object representation across compilers.  This member
     * occupies bytes that would otherwise be indeterminate tail padding on
     * targets where uint64_t has 8-byte alignment.  Producers must write zero;
     * consumers ignore it.
     */
    uint32_t reserved_zero;
} imu_sample_t;

typedef uint32_t imu_increment_flags_t;

#define IMU_INCREMENT_FLAG_GAP                 (UINT32_C(1) << 0)
#define IMU_INCREMENT_FLAG_NON_MONOTONIC_TIME  (UINT32_C(1) << 1)
#define IMU_INCREMENT_FLAG_DT_OUT_OF_RANGE     (UINT32_C(1) << 2)
#define IMU_INCREMENT_FLAG_GYRO_INVALID        (UINT32_C(1) << 3)
#define IMU_INCREMENT_FLAG_ACCEL_INVALID       (UINT32_C(1) << 4)
#define IMU_INCREMENT_FLAG_TIME_INVALID        (UINT32_C(1) << 5)
#define IMU_INCREMENT_FLAG_NONFINITE_INPUT     (UINT32_C(1) << 6)
#define IMU_INCREMENT_FLAG_SOURCE_SATURATED    (UINT32_C(1) << 8)
#define IMU_INCREMENT_FLAG_SOURCE_CLIPPED      (UINT32_C(1) << 9)
#define IMU_INCREMENT_FLAG_FIFO_OVERFLOW       (UINT32_C(1) << 10)
#define IMU_INCREMENT_FLAG_MCU_TIME_INVALID    (UINT32_C(1) << 11)

/*
 * delta_angle_rad uses the input body-axis convention and includes coning
 * correction.  delta_velocity_m_s is the componentwise trapezoidal integral
 * of the instantaneous body-axis specific-force samples.  It is not rotated
 * to a common epoch and intentionally excludes sculling, gravity,
 * navigation-frame, and lever-arm compensation.
 */
typedef struct {
    uint32_t sequence;
    uint64_t start_sensor_time_ticks;
    uint64_t end_sensor_time_ticks;
    uint64_t start_mcu_time_us;
    uint64_t end_mcu_time_us;
    float dt_s;
    imu_vec3f_t delta_angle_rad;
    imu_vec3f_t delta_velocity_m_s;
    uint32_t interval_count;
    imu_validity_t valid;
    imu_increment_flags_t flags;
    imu_sample_flags_t source_flags;
} imu_increment_t;

#ifdef __cplusplus
}
#endif

#endif
