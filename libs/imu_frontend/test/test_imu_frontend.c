/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_frontend.h"

#include <assert.h>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

static void poison_output(imu_frontend_output_t *output)
{
    assert(output != NULL);
    memset(output, 0xa5, sizeof(*output));
}

static bool output_is_zero(const imu_frontend_output_t *output)
{
    const uint8_t *bytes = (const uint8_t *)output;

    assert(output != NULL);
    for (size_t index = 0u; index < sizeof(*output); ++index) {
        if (bytes[index] != 0u) {
            return false;
        }
    }
    return true;
}

static void make_physical(icm42688_fifo_physical_t *physical)
{
    memset(physical, 0, sizeof(*physical));
    physical->accel_g[0] = 1.1f;
    physical->accel_g[1] = 1.8f;
    physical->accel_g[2] = 2.3f;
    physical->gyro_rad_s[0] = 0.11f;
    physical->gyro_rad_s[1] = 0.22f;
    physical->gyro_rad_s[2] = 0.33f;
    physical->temperature_cdeg = 2534;
    physical->temperature_valid = true;
    physical->timestamp_raw = 123u;
}

static const imu_frontend_config_t rev03_config = {
    .sensor_to_body = {
        {0, 0, -1},
        {0, 1, 0},
        {1, 0, 0},
    },
};

static const imu_frontend_config_t rev05_config = {
    .sensor_to_body = {
        {0, 0, -1},
        {-1, 0, 0},
        {0, 1, 0},
    },
};

static void pose_to_unit_sample(uint8_t pose, float sample_g[3])
{
    assert(sample_g != NULL);
    sample_g[0] = 0.0f;
    sample_g[1] = 0.0f;
    sample_g[2] = 0.0f;

    switch (pose) {
    case IMU_ACCEL_CAL_POSE_POS_X:
        sample_g[0] = 1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_NEG_X:
        sample_g[0] = -1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_POS_Y:
        sample_g[1] = 1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_NEG_Y:
        sample_g[1] = -1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_POS_Z:
        sample_g[2] = 1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_NEG_Z:
        sample_g[2] = -1.0f;
        break;
    default:
        assert(false);
    }
}

static void put_axis(uint8_t packet[ICM42688_FIFO_PACKET_SIZE],
                     size_t axis,
                     int32_t accel,
                     int32_t gyro)
{
    const uint32_t accel_bits = (uint32_t)accel & UINT32_C(0xfffff);
    const uint32_t gyro_bits = (uint32_t)gyro & UINT32_C(0xfffff);

    packet[1u + 2u * axis] = (uint8_t)(accel_bits >> 12);
    packet[2u + 2u * axis] = (uint8_t)(accel_bits >> 4);
    packet[7u + 2u * axis] = (uint8_t)(gyro_bits >> 12);
    packet[8u + 2u * axis] = (uint8_t)(gyro_bits >> 4);
    packet[17u + axis] =
        (uint8_t)(((accel_bits & 0x0fu) << 4) |
                  (gyro_bits & 0x0fu));
}

static void make_packet(uint8_t packet[ICM42688_FIFO_PACKET_SIZE])
{
    memset(packet, 0, ICM42688_FIFO_PACKET_SIZE);
    packet[0] = 0x78u;
    put_axis(packet, 0u, 32768, 1500);
    put_axis(packet, 1u, -16384, -2500);
    put_axis(packet, 2u, 8192, 3500);
    packet[13] = 0u;
    packet[14] = 100u;
    packet[15] = 0u;
    packet[16] = 234u;
}

static void test_default_frame_and_calibration(void)
{
    imu_frontend_config_t config;
    imu_frontend_output_t output;
    imu_gyro_calibration_t gyro_calibration;
    imu_accel_calibration_t accel_calibration;
    icm42688_fifo_physical_t physical;
    const float accel_bias[3] = {0.1f, -0.2f, 0.3f};
    const float accel_scale[3] = {1.25f, 0.75f, 1.5f};

    make_physical(&physical);

    imu_frontend_default_config(&config);
    assert(imu_frontend_config_valid(&config));
    imu_gyro_calibration_init(&gyro_calibration);
    assert(imu_gyro_calibration_set_bias(&gyro_calibration,
                                         0.01f, 0.02f, 0.03f));
    imu_accel_calibration_init(&accel_calibration);
    assert(imu_accel_calibration_set(&accel_calibration,
                                     accel_bias, accel_scale,
                                     IMU_ACCEL_CAL_POSE_MASK_ALL));

    assert(imu_frontend_process_physical(
        &config, &physical, &gyro_calibration, &accel_calibration, &output));
    assert(output.gyro_calibrated);
    assert(output.accel_calibrated);
    assert(fabsf(output.gyro_body_rad_s.x + 0.30f) < 1.0e-6f);
    assert(fabsf(output.gyro_body_rad_s.y - 0.20f) < 1.0e-6f);
    assert(fabsf(output.gyro_body_rad_s.z - 0.10f) < 1.0e-6f);
    assert(fabsf(output.specific_force_body_m_s2.x -
                 (-3.0f * IMU_FRONTEND_STANDARD_GRAVITY_M_S2)) < 1.0e-5f);
    assert(fabsf(output.specific_force_body_m_s2.y -
                 (1.5f * IMU_FRONTEND_STANDARD_GRAVITY_M_S2)) < 1.0e-5f);
    assert(fabsf(output.specific_force_body_m_s2.z -
                 (1.25f * IMU_FRONTEND_STANDARD_GRAVITY_M_S2)) < 1.0e-5f);
    assert(output.temperature_cdeg == physical.temperature_cdeg);
    assert(output.sensor_timestamp_raw == physical.timestamp_raw);
    assert(output.temperature_valid);
}

static void test_public_sensor_to_body_rotation(void)
{
    imu_frontend_config_t config;
    imu_vec3f_t sensor = imu_vec3f(1.0f, 2.0f, 3.0f);
    imu_vec3f_t body = imu_vec3f(0.0f, 0.0f, 0.0f);

    imu_frontend_default_config(&config);
    assert(imu_frontend_rotate_sensor_to_body(&config, sensor, &body));
    assert(fabsf(body.x + 3.0f) < 1.0e-6f);
    assert(fabsf(body.y - 2.0f) < 1.0e-6f);
    assert(fabsf(body.z - 1.0f) < 1.0e-6f);

    assert(!imu_frontend_rotate_sensor_to_body(NULL, sensor, &body));
    assert(!imu_frontend_rotate_sensor_to_body(&config, sensor, NULL));
    sensor.x = NAN;
    assert(!imu_frontend_rotate_sensor_to_body(&config, sensor, &body));
    imu_frontend_default_config(&config);
    config.sensor_to_body[0][0] = 2;
    sensor = imu_vec3f(1.0f, 2.0f, 3.0f);
    assert(!imu_frontend_rotate_sensor_to_body(&config, sensor, &body));
}

static void test_explicit_rev05_rotation_is_applied_once(void)
{
    const imu_vec3f_t sensor = imu_vec3f(1.0f, 2.0f, 3.0f);
    imu_vec3f_t body = imu_vec3f(0.0f, 0.0f, 0.0f);

    assert(imu_frontend_config_valid(&rev05_config));
    assert(imu_frontend_rotate_sensor_to_body(&rev05_config, sensor, &body));
    assert(fabsf(body.x + 3.0f) < 1.0e-6f);
    assert(fabsf(body.y + 1.0f) < 1.0e-6f);
    assert(fabsf(body.z - 2.0f) < 1.0e-6f);
}

static void exercise_accel_pose_contract(
    const imu_frontend_config_t *config,
    const uint8_t expected_sensor_pose[7])
{
    uint8_t accumulated_sensor_mask = 0u;
    uint8_t accumulated_body_mask = 0u;
    uint8_t mapped_pose = UINT8_MAX;
    uint8_t mapped_mask = UINT8_MAX;

    assert(config != NULL);
    assert(expected_sensor_pose != NULL);
    assert(imu_frontend_config_valid(config));
    assert(imu_frontend_accel_pose_body_to_sensor(
        config, IMU_ACCEL_CAL_POSE_NONE, &mapped_pose));
    assert(mapped_pose == IMU_ACCEL_CAL_POSE_NONE);
    mapped_pose = UINT8_MAX;
    assert(imu_frontend_accel_pose_sensor_to_body(
        config, IMU_ACCEL_CAL_POSE_NONE, &mapped_pose));
    assert(mapped_pose == IMU_ACCEL_CAL_POSE_NONE);

    for (uint8_t body_pose = IMU_ACCEL_CAL_POSE_POS_X;
         body_pose <= IMU_ACCEL_CAL_POSE_NEG_Z;
         ++body_pose) {
        uint8_t sensor_pose = IMU_ACCEL_CAL_POSE_NONE;
        uint8_t round_trip_body_pose = IMU_ACCEL_CAL_POSE_NONE;

        assert(imu_frontend_accel_pose_body_to_sensor(
            config, body_pose, &sensor_pose));
        assert(sensor_pose == expected_sensor_pose[body_pose]);
        assert(imu_frontend_accel_pose_sensor_to_body(
            config, sensor_pose, &round_trip_body_pose));
        assert(round_trip_body_pose == body_pose);

        accumulated_sensor_mask |= (uint8_t)(1u << sensor_pose);
        accumulated_body_mask |= (uint8_t)(1u << body_pose);
        assert(imu_frontend_accel_pose_mask_sensor_to_body(
            config, accumulated_sensor_mask, &mapped_mask));
        assert(mapped_mask == accumulated_body_mask);
    }
    assert(accumulated_sensor_mask == IMU_ACCEL_CAL_POSE_MASK_ALL);
    assert(accumulated_body_mask == IMU_ACCEL_CAL_POSE_MASK_ALL);

    for (uint8_t subset = 0u; subset < 64u; ++subset) {
        uint8_t sensor_mask = 0u;
        uint8_t expected_body_mask = 0u;

        for (uint8_t sensor_pose = IMU_ACCEL_CAL_POSE_POS_X;
             sensor_pose <= IMU_ACCEL_CAL_POSE_NEG_Z;
             ++sensor_pose) {
            uint8_t body_pose = IMU_ACCEL_CAL_POSE_NONE;
            const uint8_t subset_bit =
                (uint8_t)(1u << (sensor_pose - 1u));

            if ((subset & subset_bit) == 0u) {
                continue;
            }
            sensor_mask |= (uint8_t)(1u << sensor_pose);
            assert(imu_frontend_accel_pose_sensor_to_body(
                config, sensor_pose, &body_pose));
            expected_body_mask |= (uint8_t)(1u << body_pose);
        }
        assert(imu_frontend_accel_pose_mask_sensor_to_body(
            config, sensor_mask, &mapped_mask));
        assert(mapped_mask == expected_body_mask);
    }
}

static void exercise_accel_pose_collection(
    const imu_frontend_config_t *config,
    const uint8_t expected_sensor_pose[7],
    bool auto_detect)
{
    for (uint8_t body_pose = IMU_ACCEL_CAL_POSE_POS_X;
         body_pose <= IMU_ACCEL_CAL_POSE_NEG_Z;
         ++body_pose) {
        imu_accel_calibration_t calibration;
        float sensor_sample_g[3];
        uint8_t reported_body_pose = IMU_ACCEL_CAL_POSE_NONE;
        uint8_t reported_body_mask = 0u;
        const uint8_t sensor_pose = expected_sensor_pose[body_pose];

        imu_accel_calibration_init(&calibration);
        pose_to_unit_sample(sensor_pose, sensor_sample_g);
        assert(imu_accel_calibration_start_pose(
            &calibration,
            auto_detect ? IMU_ACCEL_CAL_POSE_NONE : sensor_pose));

        for (uint32_t sample_index = 0u; sample_index < 1024u;
             ++sample_index) {
            const uint32_t timestamp_us = (sample_index + 1u) * 1000u;

            (void)imu_accel_calibration_update(
                &calibration,
                sensor_sample_g[0], sensor_sample_g[1], sensor_sample_g[2],
                0.0f, 0.0f, 0.0f, false, true, timestamp_us);
            if (sample_index == 0u) {
                assert(imu_frontend_accel_pose_sensor_to_body(
                    config,
                    imu_accel_calibration_get_current_pose(&calibration),
                    &reported_body_pose));
                assert(reported_body_pose == body_pose);
            }
        }

        assert((imu_accel_calibration_get_status(&calibration) &
                IMU_ACCEL_CAL_STATUS_COLLECTING) == 0u);
        assert(imu_frontend_accel_pose_mask_sensor_to_body(
            config,
            imu_accel_calibration_get_captured_pose_mask(&calibration),
            &reported_body_mask));
        assert(reported_body_mask == (uint8_t)(1u << body_pose));
    }
}

static void test_accel_pose_body_contract(void)
{
    static const uint8_t rev03_body_to_sensor[7] = {
        IMU_ACCEL_CAL_POSE_NONE,
        IMU_ACCEL_CAL_POSE_NEG_Z,
        IMU_ACCEL_CAL_POSE_POS_Z,
        IMU_ACCEL_CAL_POSE_POS_Y,
        IMU_ACCEL_CAL_POSE_NEG_Y,
        IMU_ACCEL_CAL_POSE_POS_X,
        IMU_ACCEL_CAL_POSE_NEG_X,
    };
    static const uint8_t rev05_body_to_sensor[7] = {
        IMU_ACCEL_CAL_POSE_NONE,
        IMU_ACCEL_CAL_POSE_NEG_Z,
        IMU_ACCEL_CAL_POSE_POS_Z,
        IMU_ACCEL_CAL_POSE_NEG_X,
        IMU_ACCEL_CAL_POSE_POS_X,
        IMU_ACCEL_CAL_POSE_POS_Y,
        IMU_ACCEL_CAL_POSE_NEG_Y,
    };
    imu_frontend_config_t invalid_config = rev05_config;
    uint8_t output = UINT8_MAX;

    exercise_accel_pose_contract(&rev03_config, rev03_body_to_sensor);
    exercise_accel_pose_contract(&rev05_config, rev05_body_to_sensor);
    exercise_accel_pose_collection(
        &rev03_config, rev03_body_to_sensor, false);
    exercise_accel_pose_collection(
        &rev03_config, rev03_body_to_sensor, true);
    exercise_accel_pose_collection(
        &rev05_config, rev05_body_to_sensor, false);
    exercise_accel_pose_collection(
        &rev05_config, rev05_body_to_sensor, true);

    assert(!imu_frontend_accel_pose_body_to_sensor(
        &rev05_config, 7u, &output));
    assert(output == IMU_ACCEL_CAL_POSE_NONE);
    output = UINT8_MAX;
    assert(!imu_frontend_accel_pose_sensor_to_body(
        &rev05_config, 7u, &output));
    assert(output == IMU_ACCEL_CAL_POSE_NONE);
    assert(!imu_frontend_accel_pose_body_to_sensor(
        &rev05_config, IMU_ACCEL_CAL_POSE_POS_X, NULL));
    assert(!imu_frontend_accel_pose_sensor_to_body(
        &rev05_config, IMU_ACCEL_CAL_POSE_POS_X, NULL));

    invalid_config.sensor_to_body[0][0] = 1;
    output = UINT8_MAX;
    assert(!imu_frontend_accel_pose_body_to_sensor(
        &invalid_config, IMU_ACCEL_CAL_POSE_POS_X, &output));
    assert(output == IMU_ACCEL_CAL_POSE_NONE);
    output = UINT8_MAX;
    assert(!imu_frontend_accel_pose_sensor_to_body(
        &invalid_config, IMU_ACCEL_CAL_POSE_POS_X, &output));
    assert(output == IMU_ACCEL_CAL_POSE_NONE);
    output = UINT8_MAX;
    assert(!imu_frontend_accel_pose_mask_sensor_to_body(
        &invalid_config, IMU_ACCEL_CAL_POSE_MASK_ALL, &output));
    assert(output == 0u);
    output = UINT8_MAX;
    assert(!imu_frontend_accel_pose_body_to_sensor(
        NULL, IMU_ACCEL_CAL_POSE_POS_X, &output));
    assert(output == IMU_ACCEL_CAL_POSE_NONE);

    output = UINT8_MAX;
    assert(!imu_frontend_accel_pose_mask_sensor_to_body(
        &rev05_config, 0x01u, &output));
    assert(output == 0u);
    output = UINT8_MAX;
    assert(!imu_frontend_accel_pose_mask_sensor_to_body(
        &rev05_config, 0x80u, &output));
    assert(output == 0u);
    assert(!imu_frontend_accel_pose_mask_sensor_to_body(
        &rev05_config, IMU_ACCEL_CAL_POSE_MASK_ALL, NULL));
}

static void test_all_signed_permutations(void)
{
    const float input[] = {-2.5f, 0.25f, 17.0f};
    const imu_vec3f_t sensor = {input[0], input[1], input[2]};
    unsigned accepted = 0u;
    /* Pick the first two axes. A right-handed third row is their cross
     * product. Negating it gives each of the 24 reflections. */
    for (unsigned first = 0; first < 3; ++first) {
        for (unsigned second = 0; second < 3; ++second) {
            if (first == second) continue;
            const unsigned third = 3u - first - second;
            const int parity = (first + 1u) % 3u == second ? 1 : -1;
            for (int a = -1; a <= 1; a += 2) {
                for (int b = -1; b <= 1; b += 2) {
                    imu_frontend_config_t config = {0};
                    imu_vec3f_t out;
                    config.sensor_to_body[0][first] = (int8_t)a;
                    config.sensor_to_body[1][second] = (int8_t)b;
                    config.sensor_to_body[2][third] = (int8_t)(parity * a * b);
                    assert(imu_frontend_rotate_sensor_to_body(&config, sensor, &out));
                    assert(out.x == (float)a * input[first]);
                    assert(out.y == (float)b * input[second]);
                    assert(out.z == (float)(parity * a * b) * input[third]);
                    assert(imu_frontend_rotate_sensor_to_body(
                        &config, (imu_vec3f_t){-0.0f, 0.0f, -0.0f}, &out));
                    assert(!signbit(out.x) && !signbit(out.y) && !signbit(out.z));
                    const unsigned axes[] = {first, second, third};
                    const int signs[] = {a, b, parity * a * b};
                    uint8_t expected[7] = {0};
                    for (unsigned axis = 0; axis < 3; ++axis) {
                        const unsigned positive = 1u + 2u * axes[axis];
                        expected[1u + 2u * axis] = (uint8_t)(positive + (signs[axis] < 0));
                        expected[2u + 2u * axis] = (uint8_t)(positive + (signs[axis] > 0));
                    }
                    exercise_accel_pose_contract(&config, expected);
                    ++accepted;
                    config.sensor_to_body[2][third] = (int8_t)(-parity * a * b);
                    assert(!imu_frontend_config_valid(&config));
                }
            }
        }
    }
    assert(accepted == 24u);
}

static void test_invalid_rotation(void)
{
    imu_frontend_config_t config;

    imu_frontend_default_config(NULL);
    assert(!imu_frontend_config_valid(NULL));
    memset(&config, 0, sizeof(config));
    assert(!imu_frontend_config_valid(&config));

    imu_frontend_default_config(&config);
    config.sensor_to_body[0][0] = -2;
    assert(!imu_frontend_config_valid(&config));

    imu_frontend_default_config(&config);
    config.sensor_to_body[0][0] = 2;
    assert(!imu_frontend_config_valid(&config));

    imu_frontend_default_config(&config);
    config.sensor_to_body[0][2] = 1;
    assert(!imu_frontend_config_valid(&config));

    memset(&config, 0, sizeof(config));
    config.sensor_to_body[0][0] = 1;
    config.sensor_to_body[1][1] = 1;
    config.sensor_to_body[2][1] = 1;
    assert(!imu_frontend_config_valid(&config));

    memset(&config, 0, sizeof(config));
    config.sensor_to_body[0][0] = -1;
    config.sensor_to_body[1][1] = 1;
    config.sensor_to_body[2][2] = 1;
    assert(!imu_frontend_config_valid(&config));
}

static void test_physical_argument_and_numeric_rejection(void)
{
    imu_frontend_config_t config;
    imu_frontend_output_t output;
    imu_gyro_calibration_t gyro_calibration;
    imu_accel_calibration_t accel_calibration;
    icm42688_fifo_physical_t physical;

    make_physical(&physical);
    imu_frontend_default_config(&config);
    imu_gyro_calibration_init(&gyro_calibration);
    imu_accel_calibration_init(&accel_calibration);

    poison_output(&output);
    assert(!imu_frontend_process_physical(
        NULL, &physical, &gyro_calibration, &accel_calibration, &output));
    assert(output_is_zero(&output));
    poison_output(&output);
    assert(!imu_frontend_process_physical(
        &config, NULL, &gyro_calibration, &accel_calibration, &output));
    assert(output_is_zero(&output));
    assert(!imu_frontend_process_physical(
        &config, &physical, &gyro_calibration, &accel_calibration, NULL));

    /* A finite input can still overflow at the final unit conversion. */
    physical.accel_g[0] = FLT_MAX;
    poison_output(&output);
    assert(!imu_frontend_process_physical(
        &config, &physical, NULL, NULL, &output));
    assert(output_is_zero(&output));

    physical.accel_g[0] = NAN;
    poison_output(&output);
    assert(!imu_frontend_process_physical(
        &config, &physical, &gyro_calibration, &accel_calibration, &output));
    assert(output_is_zero(&output));
    make_physical(&physical);
    physical.gyro_rad_s[1] = INFINITY;
    poison_output(&output);
    assert(!imu_frontend_process_physical(
        &config, &physical, &gyro_calibration, &accel_calibration, &output));
    assert(output_is_zero(&output));

    make_physical(&physical);
    assert(imu_frontend_process_physical(
        &config, &physical, NULL, NULL, &output));
    assert(!output.gyro_calibrated);
    assert(!output.accel_calibrated);
    assert(imu_vec3f_is_finite(output.gyro_bias_body_rad_s));
    assert(output.gyro_bias_body_rad_s.x == 0.0f);
    assert(output.gyro_bias_body_rad_s.y == 0.0f);
    assert(output.gyro_bias_body_rad_s.z == 0.0f);

    imu_gyro_calibration_init(&gyro_calibration);
    gyro_calibration.status = IMU_GYRO_CAL_STATUS_VALID;
    gyro_calibration.bias_x_rad_s = NAN;
    poison_output(&output);
    assert(!imu_frontend_process_physical(
        &config, &physical, &gyro_calibration, NULL, &output));
    assert(output_is_zero(&output));

    imu_gyro_calibration_init(&gyro_calibration);
    assert(imu_gyro_calibration_set_bias(
        &gyro_calibration, 0.0f, 0.0f, 0.0f));
    imu_accel_calibration_init(&accel_calibration);
    accel_calibration.status = IMU_ACCEL_CAL_STATUS_VALID;
    accel_calibration.scale[0] = NAN;
    poison_output(&output);
    assert(!imu_frontend_process_physical(
        &config, &physical, &gyro_calibration, &accel_calibration, &output));
    assert(output_is_zero(&output));

    /*
     * Numeric garbage in fields that are not active calibration data must
     * not contaminate the explicit uncalibrated pass-through path.
     */
    imu_gyro_calibration_init(&gyro_calibration);
    gyro_calibration.bias_x_rad_s = NAN;
    imu_accel_calibration_init(&accel_calibration);
    accel_calibration.bias_g[0] = NAN;
    accel_calibration.scale[0] = NAN;
    assert(imu_frontend_process_physical(
        &config, &physical, &gyro_calibration, &accel_calibration, &output));
    assert(!output.gyro_calibrated);
    assert(!output.accel_calibrated);
    assert(imu_vec3f_is_finite(output.calibrated_gyro_sensor_rad_s));
    assert(imu_vec3f_is_finite(output.calibrated_accel_sensor_g));
    assert(imu_vec3f_is_finite(output.gyro_bias_body_rad_s));
    assert(memcmp(&output.calibrated_gyro_sensor_rad_s,
                  &output.raw_gyro_sensor_rad_s,
                  sizeof(output.raw_gyro_sensor_rad_s)) == 0);
    assert(memcmp(&output.calibrated_accel_sensor_g,
                  &output.raw_accel_sensor_g,
                  sizeof(output.raw_accel_sensor_g)) == 0);
}

static void test_exact_packet_entry(void)
{
    imu_frontend_config_t config;
    imu_frontend_output_t output;
    imu_gyro_calibration_t gyro_calibration;
    imu_accel_calibration_t accel_calibration;
    uint8_t packet[ICM42688_FIFO_PACKET_SIZE];

    make_packet(packet);
    imu_frontend_default_config(&config);
    imu_gyro_calibration_init(&gyro_calibration);
    imu_accel_calibration_init(&accel_calibration);
    assert(imu_gyro_calibration_set_bias(
        &gyro_calibration, 0.0f, 0.0f, 0.0f));
    {
        const float bias[3] = {0.0f, 0.0f, 0.0f};
        const float scale[3] = {1.0f, 1.0f, 1.0f};
        assert(imu_accel_calibration_set(
            &accel_calibration, bias, scale,
            IMU_ACCEL_CAL_POSE_MASK_ALL));
    }

    assert(imu_frontend_decode_packet(
               &config, packet, sizeof(packet),
               &gyro_calibration, &accel_calibration, &output) ==
           ICM42688_FIFO_CODEC_OK);
    assert(output.sensor_timestamp_raw == 234u);
    assert(fabsf(output.specific_force_body_m_s2.z -
                 IMU_FRONTEND_STANDARD_GRAVITY_M_S2) < 1.0e-6f);

    assert(imu_frontend_decode_packet(
               NULL, packet, sizeof(packet),
               &gyro_calibration, &accel_calibration, &output) ==
           ICM42688_FIFO_CODEC_NULL);
    assert(output_is_zero(&output));
    assert(imu_frontend_decode_packet(
               &config, packet, sizeof(packet),
               &gyro_calibration, &accel_calibration, NULL) ==
           ICM42688_FIFO_CODEC_NULL);
    poison_output(&output);
    assert(imu_frontend_decode_packet(
               &config, NULL, sizeof(packet),
               &gyro_calibration, &accel_calibration, &output) ==
           ICM42688_FIFO_CODEC_NULL);
    assert(output_is_zero(&output));
    poison_output(&output);
    assert(imu_frontend_decode_packet(
               &config, packet, sizeof(packet) - 1u,
               &gyro_calibration, &accel_calibration, &output) ==
           ICM42688_FIFO_CODEC_TRUNCATED);
    assert(output_is_zero(&output));

    packet[0] = 0xf8u;
    poison_output(&output);
    assert(imu_frontend_decode_packet(
               &config, packet, sizeof(packet),
               &gyro_calibration, &accel_calibration, &output) ==
           ICM42688_FIFO_CODEC_BAD_HEADER);
    assert(output_is_zero(&output));
    make_packet(packet);
    put_axis(packet, 0u, ICM42688_FIFO_INVALID_20BIT, 0);
    poison_output(&output);
    assert(imu_frontend_decode_packet(
               &config, packet, sizeof(packet),
               &gyro_calibration, &accel_calibration, &output) ==
           ICM42688_FIFO_CODEC_INVALID_SAMPLE);
    assert(output_is_zero(&output));

    make_packet(packet);
    accel_calibration.scale[1] = NAN;
    poison_output(&output);
    assert(imu_frontend_decode_packet(
               &config, packet, sizeof(packet),
               &gyro_calibration, &accel_calibration, &output) ==
           ICM42688_FIFO_CODEC_INVALID_SAMPLE);
    assert(output_is_zero(&output));
}

int main(void)
{
    test_default_frame_and_calibration();
    test_public_sensor_to_body_rotation();
    test_explicit_rev05_rotation_is_applied_once();
    test_accel_pose_body_contract();
    test_all_signed_permutations();
    test_invalid_rotation();
    test_physical_argument_and_numeric_rejection();
    test_exact_packet_entry();
    return 0;
}
