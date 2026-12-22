/*
 * SPDX-License-Identifier: MIT
 *
 * Deterministic, nominal-period trace shared by the local golden test and the
 * pinned-upstream differential test. sample_index is one-based.
 */

#ifndef IMU_VQF_OFFICIAL_NOMINAL_TRACE_H
#define IMU_VQF_OFFICIAL_NOMINAL_TRACE_H

#include <stdint.h>

#define IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT UINT32_C(9000)

static inline void imu_vqf_official_trace_sample(
    uint32_t sample_index,
    float gyro_rad_s[3],
    float accel_m_s2[3])
{
    if (sample_index <= UINT32_C(400)) {
        gyro_rad_s[0] = 0.31f;
        gyro_rad_s[1] = -0.22f;
        gyro_rad_s[2] = 0.17f;
        accel_m_s2[0] = 1.20f;
        accel_m_s2[1] = -0.70f;
        accel_m_s2[2] = 9.30f;
    } else if (sample_index <= UINT32_C(900)) {
        gyro_rad_s[0] = -0.28f;
        gyro_rad_s[1] = 0.19f;
        gyro_rad_s[2] = 0.09f;
        accel_m_s2[0] = -1.60f;
        accel_m_s2[1] = 0.85f;
        accel_m_s2[2] = 9.55f;
    } else if (sample_index <= UINT32_C(1600)) {
        gyro_rad_s[0] = 0.12f;
        gyro_rad_s[1] = 0.27f;
        gyro_rad_s[2] = -0.21f;
        accel_m_s2[0] = 0.40f;
        accel_m_s2[1] = 2.10f;
        accel_m_s2[2] = 9.15f;
    } else if (sample_index <= UINT32_C(2400)) {
        gyro_rad_s[0] = -0.16f;
        gyro_rad_s[1] = -0.13f;
        gyro_rad_s[2] = 0.24f;
        accel_m_s2[0] = 2.30f;
        accel_m_s2[1] = -1.10f;
        accel_m_s2[2] = 9.00f;
    } else if (sample_index <= UINT32_C(3200)) {
        gyro_rad_s[0] = 0.22f;
        gyro_rad_s[1] = -0.18f;
        gyro_rad_s[2] = -0.14f;
        accel_m_s2[0] = -1.30f;
        accel_m_s2[1] = -1.70f;
        accel_m_s2[2] = 9.40f;
    } else if (sample_index <= UINT32_C(6000)) {
        gyro_rad_s[0] = 0.011f;
        gyro_rad_s[1] = -0.006f;
        gyro_rad_s[2] = 0.0035f;
        accel_m_s2[0] = 0.55f;
        accel_m_s2[1] = -0.35f;
        accel_m_s2[2] = 9.785f;
    } else if (sample_index <= UINT32_C(6800)) {
        gyro_rad_s[0] = -0.35f;
        gyro_rad_s[1] = 0.16f;
        gyro_rad_s[2] = 0.29f;
        accel_m_s2[0] = -2.40f;
        accel_m_s2[1] = 1.30f;
        accel_m_s2[2] = 8.80f;
    } else {
        gyro_rad_s[0] = -0.008f;
        gyro_rad_s[1] = 0.004f;
        gyro_rad_s[2] = -0.0025f;
        accel_m_s2[0] = -0.45f;
        accel_m_s2[1] = 0.65f;
        accel_m_s2[2] = 9.77f;
    }
}

#endif
