/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_preintegration.h"

#include <float.h>
#include <math.h>
#include <string.h>

#include "imu_core_frame.h"
#include "test_cases.h"
#include "test_support.h"

static imu_preintegrator_config_t config_1khz(void)
{
    const imu_preintegrator_config_t config = {
        0.001f,
        0.0005f,
        0.002f,
        0.010f,
        8u
    };
    return config;
}

static imu_sample_t sample_at(uint64_t tick,
                              imu_vec3f_t gyro,
                              imu_vec3f_t accel)
{
    imu_sample_t sample;

    (void)memset(&sample, 0, sizeof(sample));
    sample.sequence = (uint32_t)tick;
    sample.sensor_tick = (uint32_t)tick;
    sample.sensor_time_ticks = tick;
    sample.mcu_time_us = 100000u + (tick * 1000u);
    sample.gyro_rad_s = gyro;
    sample.accel_m_s2 = accel;
    sample.temperature_c = 25.0f;
    sample.valid = IMU_VALID_SEQUENCE |
                   IMU_VALID_SENSOR_TICK |
                   IMU_VALID_SENSOR_TIME |
                   IMU_VALID_MCU_TIME |
                   IMU_VALID_GYRO |
                   IMU_VALID_ACCEL |
                   IMU_VALID_TEMPERATURE;
    return sample;
}

static void test_constant_integration_and_boundary(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;
    const imu_vec3f_t gyro = {1.0f, -2.0f, 3.0f};
    const imu_vec3f_t accel = {0.0f, 0.0f, 10.0f};

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PRIMED);
    sample = sample_at(1u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    sample = sample_at(2u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);

    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK(output.sequence == 0u);
    TEST_CHECK((output.valid & IMU_VALID_SEQUENCE) != 0u);
    TEST_CHECK(output.interval_count == 2u);
    TEST_CHECK(output.start_sensor_time_ticks == 0u);
    TEST_CHECK(output.end_sensor_time_ticks == 2u);
    TEST_CHECK(output.start_mcu_time_us == 100000u);
    TEST_CHECK(output.end_mcu_time_us == 102000u);
    TEST_NEAR(output.dt_s, 0.002f, 1.0e-8f);
    TEST_VEC_NEAR(output.delta_angle_rad,
                  imu_vec3f(0.002f, -0.004f, 0.006f),
                  1.0e-7f);
    TEST_VEC_NEAR(output.delta_velocity_m_s,
                  imu_vec3f(0.0f, 0.0f, 0.020f),
                  1.0e-7f);
    TEST_CHECK((output.valid & (IMU_VALID_SENSOR_TIME |
                                IMU_VALID_MCU_TIME |
                                IMU_VALID_INTERVAL |
                                IMU_VALID_DELTA_ANGLE |
                                IMU_VALID_DELTA_VELOCITY)) ==
               (IMU_VALID_SENSOR_TIME |
                IMU_VALID_MCU_TIME |
                IMU_VALID_INTERVAL |
                IMU_VALID_DELTA_ANGLE |
                IMU_VALID_DELTA_VELOCITY));
    TEST_CHECK(output.flags == 0u);
    TEST_CHECK(!imu_preintegrator_take(&integrator, &output));

    sample = sample_at(3u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK(output.sequence == 1u);
    TEST_CHECK(output.start_sensor_time_ticks == 2u);
    TEST_CHECK(output.end_sensor_time_ticks == 3u);
    TEST_NEAR(output.dt_s, 0.001f, 1.0e-8f);
    TEST_VEC_NEAR(output.delta_angle_rad,
                  imu_vec3f(0.001f, -0.002f, 0.003f),
                  1.0e-7f);
}

static void test_rate_scale_changes_apply_only_to_future_intervals(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_t snapshot;
    imu_preintegrator_t uninitialized;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;
    const imu_vec3f_t gyro = {1.0f, 2.0f, 3.0f};
    const imu_vec3f_t accel = {4.0f, 5.0f, 6.0f};

    memset(&uninitialized, 0, sizeof(uninitialized));
    TEST_CHECK(!imu_preintegrator_set_seconds_per_sensor_tick(
        NULL, 0.001f));
    TEST_CHECK(!imu_preintegrator_set_seconds_per_sensor_tick(
        &uninitialized, 0.001f));

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PRIMED);

    TEST_CHECK(imu_preintegrator_set_seconds_per_sensor_tick(
        &integrator, 0.0005f));
    sample = sample_at(1u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);

    TEST_CHECK(imu_preintegrator_set_seconds_per_sensor_tick(
        &integrator, 0.0015f));
    sample = sample_at(2u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_NEAR(output.dt_s, 0.002f, 1.0e-8f);
    TEST_VEC_NEAR(output.delta_angle_rad,
                  imu_vec3f_scale(gyro, 0.002f),
                  1.0e-7f);
    TEST_VEC_NEAR(output.delta_velocity_m_s,
                  imu_vec3f_scale(accel, 0.002f),
                  1.0e-7f);

    snapshot = integrator;
    TEST_CHECK(!imu_preintegrator_set_seconds_per_sensor_tick(
        &integrator, 0.0f));
    TEST_CHECK(memcmp(&integrator, &snapshot, sizeof(integrator)) == 0);
    TEST_CHECK(!imu_preintegrator_set_seconds_per_sensor_tick(
        &integrator, -0.001f));
    TEST_CHECK(memcmp(&integrator, &snapshot, sizeof(integrator)) == 0);
    TEST_CHECK(!imu_preintegrator_set_seconds_per_sensor_tick(
        &integrator, NAN));
    TEST_CHECK(memcmp(&integrator, &snapshot, sizeof(integrator)) == 0);
    TEST_CHECK(!imu_preintegrator_set_seconds_per_sensor_tick(
        &integrator, INFINITY));
    TEST_CHECK(memcmp(&integrator, &snapshot, sizeof(integrator)) == 0);
}

static void test_coning_and_trapezoidal_velocity(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = {
        0.01f,
        0.005f,
        0.02f,
        0.1f,
        8u
    };
    imu_increment_t output;
    imu_sample_t sample;

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u,
                       imu_vec3f(2.0f, 0.0f, 0.0f),
                       imu_vec3f(0.0f, 0.0f, 0.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PRIMED);
    sample = sample_at(1u,
                       imu_vec3f(0.0f, 2.0f, 0.0f),
                       imu_vec3f(2.0f, 0.0f, 0.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    sample = sample_at(2u,
                       imu_vec3f(-2.0f, 0.0f, 0.0f),
                       imu_vec3f(4.0f, 0.0f, 0.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));

    TEST_NEAR(output.delta_angle_rad.x, 0.0f, 1.0e-7f);
    TEST_NEAR(output.delta_angle_rad.y, 0.02f, 1.0e-7f);
    TEST_NEAR(output.delta_angle_rad.z,
              0.0002f / 12.0f,
              1.0e-8f);
    TEST_VEC_NEAR(output.delta_velocity_m_s,
                  imu_vec3f(0.04f, 0.0f, 0.0f),
                  1.0e-7f);

    imu_preintegrator_reset(&integrator);
    sample = sample_at(0u,
                       imu_vec3f(2.0f, 0.0f, 0.0f),
                       imu_vec3f(0.0f, 0.0f, 0.0f));
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(1u,
                       imu_vec3f(0.0f, 2.0f, 0.0f),
                       imu_vec3f(0.0f, 0.0f, 0.0f));
    (void)imu_preintegrator_push(&integrator, &sample);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_VEC_NEAR(output.delta_angle_rad,
                  imu_vec3f(0.01f, 0.01f, 0.0f),
                  1.0e-7f);

    sample = sample_at(2u,
                       imu_vec3f(-2.0f, 0.0f, 0.0f),
                       imu_vec3f(0.0f, 0.0f, 0.0f));
    (void)imu_preintegrator_push(&integrator, &sample);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_NEAR(output.delta_angle_rad.x, -0.01f, 1.0e-7f);
    TEST_NEAR(output.delta_angle_rad.y, 0.01f, 1.0e-7f);
    TEST_NEAR(output.delta_angle_rad.z,
              0.0002f / 12.0f,
              1.0e-8f);
}

static void test_channel_invalidity_is_independent(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u,
                       imu_vec3f(1.0f, 0.0f, 0.0f),
                       imu_vec3f(0.0f, 0.0f, 1.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PRIMED);
    sample = sample_at(1u,
                       imu_vec3f(1.0f, 0.0f, 0.0f),
                       imu_vec3f(0.0f, 0.0f, 1.0f));
    sample.valid &= ~IMU_VALID_GYRO;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.valid & IMU_VALID_DELTA_ANGLE) == 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_VELOCITY) != 0u);
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_GYRO_INVALID) != 0u);
    TEST_VEC_NEAR(output.delta_velocity_m_s,
                  imu_vec3f(0.0f, 0.0f, 0.001f),
                  1.0e-8f);

    imu_preintegrator_reset(&integrator);
    sample = sample_at(0u,
                       imu_vec3f(1.0f, 0.0f, 0.0f),
                       imu_vec3f(0.0f, 0.0f, 1.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PRIMED);
    sample = sample_at(1u,
                       imu_vec3f(1.0f, 0.0f, 0.0f),
                       imu_vec3f(NAN, 0.0f, 1.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.valid & IMU_VALID_DELTA_ANGLE) != 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_VELOCITY) == 0u);
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_ACCEL_INVALID) != 0u);
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_NONFINITE_INPUT) != 0u);
}

static void test_first_invalid_sample_keeps_boundary(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(42u,
                       imu_vec3f(1.0f, 0.0f, 0.0f),
                       imu_vec3f(0.0f, 0.0f, 1.0f));
    sample.valid &= ~IMU_VALID_GYRO;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    sample = sample_at(43u,
                       imu_vec3f(1.0f, 0.0f, 0.0f),
                       imu_vec3f(0.0f, 0.0f, 1.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK(output.start_sensor_time_ticks == 42u);
    TEST_CHECK(output.end_sensor_time_ticks == 43u);
    TEST_CHECK(output.start_mcu_time_us == 142000u);
    TEST_CHECK(output.end_mcu_time_us == 143000u);
    TEST_CHECK((output.valid & IMU_VALID_SENSOR_TIME) != 0u);
    TEST_CHECK((output.valid & IMU_VALID_MCU_TIME) != 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_ANGLE) == 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_VELOCITY) != 0u);
}

static void test_finite_input_arithmetic_overflow_is_rejected(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;
    const imu_vec3f_t extreme = {FLT_MAX, FLT_MAX, FLT_MAX};

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, extreme, extreme);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PRIMED);
    sample = sample_at(1u, extreme, extreme);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.valid & IMU_VALID_DELTA_ANGLE) == 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_VELOCITY) == 0u);
    TEST_CHECK((output.flags &
                IMU_INCREMENT_FLAG_NONFINITE_INPUT) != 0u);
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_GYRO_INVALID) != 0u);
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_ACCEL_INVALID) != 0u);
}

static void test_gap_invalidates_and_reprimes(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;
    const imu_vec3f_t gyro = {1.0f, 0.0f, 0.0f};
    const imu_vec3f_t accel = {0.0f, 0.0f, 1.0f};

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, gyro, accel);
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(1u, gyro, accel);
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(5u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_GAP);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_DT_OUT_OF_RANGE) != 0u);
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_GAP) != 0u);
    TEST_CHECK((output.valid & (IMU_VALID_DELTA_ANGLE |
                                IMU_VALID_DELTA_VELOCITY |
                                IMU_VALID_INTERVAL)) == 0u);

    sample = sample_at(6u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.valid & IMU_VALID_DELTA_ANGLE) != 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_VELOCITY) != 0u);
    TEST_NEAR(output.dt_s, 0.001f, 1.0e-8f);

    imu_preintegrator_reset(&integrator);
    sample = sample_at(10u, gyro, accel);
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(11u, gyro, accel);
    sample.flags |= IMU_SAMPLE_FLAG_FIFO_OVERFLOW;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_GAP);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_FIFO_OVERFLOW) != 0u);
    TEST_CHECK((output.source_flags & IMU_SAMPLE_FLAG_FIFO_OVERFLOW) != 0u);

    sample = sample_at(12u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.valid & IMU_VALID_INTERVAL) != 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_ANGLE) != 0u);
    TEST_CHECK((output.flags & (IMU_INCREMENT_FLAG_GAP |
                                IMU_INCREMENT_FLAG_FIFO_OVERFLOW)) == 0u);
    TEST_CHECK((output.source_flags & (IMU_SAMPLE_FLAG_FIFO_GAP |
                                       IMU_SAMPLE_FLAG_FIFO_OVERFLOW)) == 0u);
}

static void test_non_monotonic_missing_and_saturated(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;
    const imu_vec3f_t gyro = {1.0f, 0.0f, 0.0f};
    const imu_vec3f_t accel = {0.0f, 0.0f, 1.0f};

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(1u, gyro, accel);
    (void)imu_preintegrator_push(&integrator, &sample);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_GAP);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags &
                IMU_INCREMENT_FLAG_NON_MONOTONIC_TIME) != 0u);
    sample = sample_at(2u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.valid & IMU_VALID_DELTA_ANGLE) != 0u);

    imu_preintegrator_reset(&integrator);
    sample = sample_at(3u, gyro, accel);
    sample.valid &= ~IMU_VALID_SENSOR_TIME;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_GAP);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_TIME_INVALID) != 0u);
    sample = sample_at(4u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PRIMED);

    imu_preintegrator_reset(&integrator);
    sample = sample_at(0u, gyro, accel);
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(1u, gyro, accel);
    sample.flags |= IMU_SAMPLE_FLAG_GYRO_SATURATED;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags &
                IMU_INCREMENT_FLAG_SOURCE_SATURATED) != 0u);
    TEST_CHECK((output.source_flags &
                IMU_SAMPLE_FLAG_GYRO_SATURATED) != 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_ANGLE) == 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_VELOCITY) != 0u);
}

static void test_window_backpressure_and_mcu_validity(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;
    const imu_vec3f_t gyro = {1.0f, 0.0f, 0.0f};
    const imu_vec3f_t accel = {0.0f, 0.0f, 1.0f};

    config.max_intervals = 1u;
    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, gyro, accel);
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(1u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    sample = sample_at(2u, gyro, accel);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_WINDOW_FULL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK(output.end_sensor_time_ticks == 1u);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK(output.start_sensor_time_ticks == 1u);
    TEST_CHECK(output.end_sensor_time_ticks == 2u);

    imu_preintegrator_reset(&integrator);
    sample = sample_at(0u, gyro, accel);
    sample.valid &= ~IMU_VALID_MCU_TIME;
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(1u, gyro, accel);
    (void)imu_preintegrator_push(&integrator, &sample);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.valid & IMU_VALID_MCU_TIME) == 0u);
    TEST_CHECK((output.valid & IMU_VALID_SENSOR_TIME) != 0u);

    imu_preintegrator_reset(&integrator);
    sample = sample_at(0u, gyro, accel);
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(1u, gyro, accel);
    sample.mcu_time_us = 99999u;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.valid & IMU_VALID_MCU_TIME) == 0u);
    TEST_CHECK((output.valid & IMU_VALID_SENSOR_TIME) != 0u);
    TEST_CHECK((output.valid & IMU_VALID_INTERVAL) != 0u);
    TEST_CHECK((output.flags &
                IMU_INCREMENT_FLAG_MCU_TIME_INVALID) != 0u);
}

static void test_invalid_configuration(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = config_1khz();

    config.seconds_per_sensor_tick = 0.0f;
    TEST_CHECK(!imu_preintegrator_init(&integrator, &config));
    config = config_1khz();
    config.min_dt_s = NAN;
    TEST_CHECK(!imu_preintegrator_init(&integrator, &config));
    config = config_1khz();
    config.max_dt_s = 0.0001f;
    TEST_CHECK(!imu_preintegrator_init(&integrator, &config));
    config = config_1khz();
    config.max_window_dt_s = 0.001f;
    TEST_CHECK(!imu_preintegrator_init(&integrator, &config));
    config = config_1khz();
    config.max_intervals = 0u;
    TEST_CHECK(!imu_preintegrator_init(&integrator, &config));
    TEST_CHECK(!imu_preintegrator_init(NULL, &config));
}

static void test_preintegration_remaining_fault_paths(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};

    imu_preintegrator_reset(NULL);
    TEST_CHECK(imu_preintegrator_push(NULL, NULL) ==
               IMU_PREINTEGRATOR_INVALID_ARGUMENT);
    TEST_CHECK(!imu_preintegrator_take(NULL, NULL));
    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    TEST_CHECK(imu_preintegrator_push(&integrator, NULL) ==
               IMU_PREINTEGRATOR_INVALID_ARGUMENT);
    TEST_CHECK(!imu_preintegrator_take(&integrator, &output));
    integrator.initialized = false;
    imu_preintegrator_reset(&integrator);
    sample = sample_at(0u, zero, zero);
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INVALID_ARGUMENT);

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, zero, zero);
    sample.flags = IMU_SAMPLE_FLAG_GYRO_CLIPPED |
                   IMU_SAMPLE_FLAG_ACCEL_CLIPPED;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_SOURCE_CLIPPED) != 0u);

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, zero, zero);
    sample.flags = IMU_SAMPLE_FLAG_FIFO_GAP;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_GAP);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_GAP) != 0u);

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, zero, zero);
    sample.valid &= ~IMU_VALID_SENSOR_TIME;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_GAP);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_TIME_INVALID) != 0u);

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, zero, zero);
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(1u, zero, zero);
    sample.gyro_rad_s.x = NAN;
    sample.accel_m_s2.y = NAN;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_NONFINITE_INPUT) != 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_ANGLE) == 0u);
    TEST_CHECK((output.valid & IMU_VALID_DELTA_VELOCITY) == 0u);

    /* Missing validity bits are a different fault path from non-finite data. */
    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, zero, zero);
    sample.valid &= ~IMU_VALID_GYRO;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_GYRO_INVALID) != 0u);

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(0u, zero, zero);
    sample.valid &= ~IMU_VALID_ACCEL;
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PARTIAL);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    TEST_CHECK((output.flags & IMU_INCREMENT_FLAG_ACCEL_INVALID) != 0u);
}

static void test_gyro_boundary_rebase(void)
{
    imu_preintegrator_t integrator;
    imu_preintegrator_t snapshot;
    imu_preintegrator_config_t config = config_1khz();
    imu_increment_t output;
    imu_sample_t sample;
    const imu_vec3f_t offset = {0.25f, -0.5f, 0.75f};

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(
        0u, imu_vec3f(1.0f, 2.0f, 3.0f),
        imu_vec3f(0.0f, 0.0f, 9.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_PRIMED);
    sample = sample_at(
        1u, imu_vec3f(1.0f, 2.0f, 3.0f),
        imu_vec3f(0.0f, 0.0f, 9.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));

    TEST_CHECK(imu_preintegrator_rebase_gyro_boundary(
        &integrator, offset));
    sample = sample_at(
        2u, imu_vec3f_add(
            imu_vec3f(1.0f, 2.0f, 3.0f), offset),
        imu_vec3f(0.0f, 0.0f, 9.0f));
    TEST_CHECK(imu_preintegrator_push(&integrator, &sample) ==
               IMU_PREINTEGRATOR_INTEGRATED);
    TEST_CHECK(imu_preintegrator_take(&integrator, &output));
    {
        const imu_vec3f_t previous_delta =
            imu_vec3f(0.001f, 0.002f, 0.003f);
        const imu_vec3f_t current_delta =
            imu_vec3f_scale(
                imu_vec3f_add(
                    imu_vec3f(1.0f, 2.0f, 3.0f), offset),
                0.001f);
        const imu_vec3f_t cross_boundary_coning =
            imu_vec3f_scale(
                imu_vec3f_cross(previous_delta, current_delta),
                1.0f / 12.0f);

        TEST_VEC_NEAR(
            output.delta_angle_rad,
            imu_vec3f_add(current_delta, cross_boundary_coning),
            1.0e-8f);
    }

    TEST_CHECK(imu_preintegrator_init(&integrator, &config));
    sample = sample_at(
        0u, imu_vec3f(1.0f, 0.0f, 0.0f),
        imu_vec3f(0.0f, 0.0f, 9.0f));
    (void)imu_preintegrator_push(&integrator, &sample);
    sample = sample_at(
        1u, imu_vec3f(1.0f, 0.0f, 0.0f),
        imu_vec3f(0.0f, 0.0f, 9.0f));
    (void)imu_preintegrator_push(&integrator, &sample);
    snapshot = integrator;
    TEST_CHECK(!imu_preintegrator_rebase_gyro_boundary(
        &integrator, offset));
    TEST_CHECK(memcmp(&integrator, &snapshot, sizeof(integrator)) == 0);
    TEST_CHECK(!imu_preintegrator_rebase_gyro_boundary(
        &integrator, imu_vec3f(NAN, 0.0f, 0.0f)));
    TEST_CHECK(memcmp(&integrator, &snapshot, sizeof(integrator)) == 0);
}

void test_preintegration(void)
{
    test_constant_integration_and_boundary();
    test_rate_scale_changes_apply_only_to_future_intervals();
    test_coning_and_trapezoidal_velocity();
    test_channel_invalidity_is_independent();
    test_first_invalid_sample_keeps_boundary();
    test_finite_input_arithmetic_overflow_is_rejected();
    test_gap_invalidates_and_reprimes();
    test_non_monotonic_missing_and_saturated();
    test_window_backpressure_and_mcu_validity();
    test_invalid_configuration();
    test_preintegration_remaining_fault_paths();
    test_gyro_boundary_rebase();
}
