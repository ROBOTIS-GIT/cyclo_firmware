/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_frontend.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static imu_vec3f_t array_to_vec3(const float values[3])
{
    return imu_vec3f(values[0], values[1], values[2]);
}

/* Every validated row selects exactly one signed axis. Adding +0 keeps the
 * original dot product's zero sign for a stationary sensor. */
static float rotate_axis(const int8_t row[3], imu_vec3f_t sensor)
{
    if (row[0] != 0) return 0.0f + (float)row[0] * sensor.x;
    if (row[1] != 0) return 0.0f + (float)row[1] * sensor.y;
    return 0.0f + (float)row[2] * sensor.z;
}

static imu_vec3f_t rotate_sensor_to_body(
    const imu_frontend_config_t *config,
    imu_vec3f_t sensor)
{
    return imu_vec3f(rotate_axis(config->sensor_to_body[0], sensor),
                     rotate_axis(config->sensor_to_body[1], sensor),
                     rotate_axis(config->sensor_to_body[2], sensor));
}

static bool accel_pose_to_axis_sign(
    uint8_t pose,
    size_t *axis,
    int *sign)
{
    if (axis == NULL || sign == NULL) {
        return false;
    }

    switch (pose) {
    case IMU_ACCEL_CAL_POSE_POS_X:
        *axis = 0u;
        *sign = 1;
        return true;
    case IMU_ACCEL_CAL_POSE_NEG_X:
        *axis = 0u;
        *sign = -1;
        return true;
    case IMU_ACCEL_CAL_POSE_POS_Y:
        *axis = 1u;
        *sign = 1;
        return true;
    case IMU_ACCEL_CAL_POSE_NEG_Y:
        *axis = 1u;
        *sign = -1;
        return true;
    case IMU_ACCEL_CAL_POSE_POS_Z:
        *axis = 2u;
        *sign = 1;
        return true;
    case IMU_ACCEL_CAL_POSE_NEG_Z:
        *axis = 2u;
        *sign = -1;
        return true;
    default:
        return false;
    }
}

static uint8_t accel_pose_from_axis_sign(size_t axis, int sign)
{
    static const uint8_t positive_pose[3] = {
        IMU_ACCEL_CAL_POSE_POS_X,
        IMU_ACCEL_CAL_POSE_POS_Y,
        IMU_ACCEL_CAL_POSE_POS_Z,
    };
    static const uint8_t negative_pose[3] = {
        IMU_ACCEL_CAL_POSE_NEG_X,
        IMU_ACCEL_CAL_POSE_NEG_Y,
        IMU_ACCEL_CAL_POSE_NEG_Z,
    };

    if (axis >= 3u || (sign != -1 && sign != 1)) {
        return IMU_ACCEL_CAL_POSE_NONE;
    }
    return (sign > 0) ? positive_pose[axis] : negative_pose[axis];
}

static bool accel_pose_map_validated(
    const imu_frontend_config_t *config,
    uint8_t source_pose,
    bool sensor_to_body,
    uint8_t *target_pose)
{
    size_t source_axis;
    int source_sign;

    if (source_pose == IMU_ACCEL_CAL_POSE_NONE) {
        return true;
    }
    if (!accel_pose_to_axis_sign(source_pose, &source_axis, &source_sign)) {
        return false;
    }

    if (sensor_to_body) {
        for (size_t body_axis = 0u; body_axis < 3u; ++body_axis) {
            const int rotation =
                config->sensor_to_body[body_axis][source_axis];
            if (rotation != 0) {
                *target_pose = accel_pose_from_axis_sign(
                    body_axis, rotation * source_sign);
                return *target_pose != IMU_ACCEL_CAL_POSE_NONE;
            }
        }
    } else {
        /*
         * R_BS is orthonormal, so body-to-sensor is its transpose. For a
         * signed permutation the one nonzero entry in the source body row
         * directly gives both the sensor axis and sign.
         */
        for (size_t sensor_axis = 0u; sensor_axis < 3u; ++sensor_axis) {
            const int rotation =
                config->sensor_to_body[source_axis][sensor_axis];
            if (rotation != 0) {
                *target_pose = accel_pose_from_axis_sign(
                    sensor_axis, rotation * source_sign);
                return *target_pose != IMU_ACCEL_CAL_POSE_NONE;
            }
        }
    }

    return false;
}

static bool accel_pose_map(
    const imu_frontend_config_t *config,
    uint8_t source_pose,
    bool sensor_to_body,
    uint8_t *target_pose)
{
    if (target_pose == NULL) {
        return false;
    }
    *target_pose = IMU_ACCEL_CAL_POSE_NONE;
    return imu_frontend_config_valid(config) &&
           accel_pose_map_validated(config, source_pose, sensor_to_body, target_pose);
}

void imu_frontend_default_config(imu_frontend_config_t *config)
{
    static const int8_t rev03_legacy_rotation[3][3] = {
        {0, 0, -1},
        {0, 1, 0},
        {1, 0, 0},
    };

    if (config != NULL) {
        memcpy(config->sensor_to_body, rev03_legacy_rotation,
               sizeof(rev03_legacy_rotation));
    }
}

bool imu_frontend_config_valid(const imu_frontend_config_t *config)
{
    int determinant;

    if (config == NULL) {
        return false;
    }
    for (size_t row = 0u; row < 3u; ++row) {
        const int8_t *r = config->sensor_to_body[row];
        const int32_t length_squared =
            (int32_t)r[0] * r[0] + (int32_t)r[1] * r[1] + (int32_t)r[2] * r[2];
        if (length_squared != 1) {
            return false;
        }
    }
    /* An integer unit row contains one +/-1. Two rows choosing the same
     * column would make the determinant zero. Keep only proper rotations. */
    determinant =
        config->sensor_to_body[0][0] *
        (config->sensor_to_body[1][1] *
             config->sensor_to_body[2][2] -
         config->sensor_to_body[1][2] *
             config->sensor_to_body[2][1]) -
        config->sensor_to_body[0][1] *
        (config->sensor_to_body[1][0] *
             config->sensor_to_body[2][2] -
         config->sensor_to_body[1][2] *
             config->sensor_to_body[2][0]) +
        config->sensor_to_body[0][2] *
        (config->sensor_to_body[1][0] *
             config->sensor_to_body[2][1] -
         config->sensor_to_body[1][1] *
             config->sensor_to_body[2][0]);
    return determinant == 1;
}

bool imu_frontend_rotate_sensor_to_body(
    const imu_frontend_config_t *config,
    imu_vec3f_t sensor,
    imu_vec3f_t *body)
{
    if (body == NULL || !imu_frontend_config_valid(config) ||
        !imu_vec3f_is_finite(sensor)) {
        return false;
    }

    *body = rotate_sensor_to_body(config, sensor);
    return imu_vec3f_is_finite(*body);
}

bool imu_frontend_accel_pose_sensor_to_body(
    const imu_frontend_config_t *config,
    uint8_t sensor_pose,
    uint8_t *body_pose)
{
    return accel_pose_map(config, sensor_pose, true, body_pose);
}

bool imu_frontend_accel_pose_body_to_sensor(
    const imu_frontend_config_t *config,
    uint8_t body_pose,
    uint8_t *sensor_pose)
{
    return accel_pose_map(config, body_pose, false, sensor_pose);
}

bool imu_frontend_accel_pose_mask_sensor_to_body(
    const imu_frontend_config_t *config,
    uint8_t sensor_pose_mask,
    uint8_t *body_pose_mask)
{
    uint8_t candidate = 0u;

    if (body_pose_mask == NULL) {
        return false;
    }
    *body_pose_mask = 0u;
    if (!imu_frontend_config_valid(config) ||
        (sensor_pose_mask & (uint8_t)~IMU_ACCEL_CAL_POSE_MASK_ALL) != 0u) {
        return false;
    }

    /* A signed permutation cannot change the empty or complete set. */
    if (sensor_pose_mask == 0u || sensor_pose_mask == IMU_ACCEL_CAL_POSE_MASK_ALL) {
        *body_pose_mask = sensor_pose_mask;
        return true;
    }
    for (uint8_t sensor_pose = IMU_ACCEL_CAL_POSE_POS_X;
         sensor_pose <= IMU_ACCEL_CAL_POSE_NEG_Z;
         ++sensor_pose) {
        uint8_t body_pose;

        if ((sensor_pose_mask & (uint8_t)(1u << sensor_pose)) == 0u) {
            continue;
        }
        if (!accel_pose_map_validated(config, sensor_pose, true, &body_pose)) {
            return false;
        }
        candidate |= (uint8_t)(1u << body_pose);
    }

    *body_pose_mask = candidate;
    return true;
}

bool imu_frontend_process_physical(
    const imu_frontend_config_t *config,
    const icm42688_fifo_physical_t *physical,
    const imu_gyro_calibration_t *gyro_calibration,
    const imu_accel_calibration_t *accel_calibration,
    imu_frontend_output_t *output)
{
    float gyro_bias[3] = {0.0f, 0.0f, 0.0f};
    float corrected_accel[3];
    imu_vec3f_t gyro_bias_sensor;
    bool gyro_calibrated;
    bool accel_calibrated;

    if (output == NULL) {
        return false;
    }
    if (!imu_frontend_config_valid(config) || physical == NULL) {
        goto invalid;
    }
    for (size_t axis = 0u; axis < 3u; ++axis) {
        if (!isfinite(physical->accel_g[axis]) ||
            !isfinite(physical->gyro_rad_s[axis])) {
            goto invalid;
        }
    }

    gyro_calibrated =
        imu_gyro_calibration_bias_valid(gyro_calibration);
    accel_calibrated =
        imu_accel_calibration_valid(accel_calibration);
    /*
     * NULL and non-VALID calibration objects intentionally mean
     * "uncalibrated pass-through".  A calibration that claims VALID but
     * fails its semantic checks is corrupt persisted/runtime state and must
     * fail closed instead of being silently downgraded to uncalibrated.
     */
    if ((gyro_calibration != NULL &&
         (imu_gyro_calibration_get_status(gyro_calibration) &
          IMU_GYRO_CAL_STATUS_VALID) != 0u &&
         !gyro_calibrated) ||
        (accel_calibration != NULL &&
         (imu_accel_calibration_get_status(accel_calibration) &
          IMU_ACCEL_CAL_STATUS_VALID) != 0u &&
         !accel_calibrated)) {
        goto invalid;
    }

    /* The caller owns this unpublished output. Fill every field on success. */
    output->raw_accel_sensor_g = array_to_vec3(physical->accel_g);
    output->raw_gyro_sensor_rad_s = array_to_vec3(physical->gyro_rad_s);
    output->gyro_calibrated = gyro_calibrated;
    output->accel_calibrated = accel_calibrated;

    if (gyro_calibrated) {
        imu_gyro_calibration_get_bias(
            gyro_calibration, &gyro_bias[0], &gyro_bias[1], &gyro_bias[2]);
    }
    gyro_bias_sensor = array_to_vec3(gyro_bias);
    output->calibrated_gyro_sensor_rad_s =
        output->raw_gyro_sensor_rad_s;
    if (output->gyro_calibrated) {
        output->calibrated_gyro_sensor_rad_s =
            imu_vec3f_subtract(output->calibrated_gyro_sensor_rad_s,
                               gyro_bias_sensor);
    }
    imu_accel_calibration_correct(
        accel_calibration,
        physical->accel_g[0],
        physical->accel_g[1],
        physical->accel_g[2],
        &corrected_accel[0],
        &corrected_accel[1],
        &corrected_accel[2]);
    output->calibrated_accel_sensor_g = array_to_vec3(corrected_accel);

    output->gyro_body_rad_s =
        rotate_sensor_to_body(config,
                              output->calibrated_gyro_sensor_rad_s);
    output->gyro_bias_body_rad_s =
        rotate_sensor_to_body(config, gyro_bias_sensor);
    output->specific_force_body_m_s2 =
        imu_vec3f_scale(
            rotate_sensor_to_body(config,
                                  output->calibrated_accel_sensor_g),
            IMU_FRONTEND_STANDARD_GRAVITY_M_S2);
    output->temperature_cdeg = physical->temperature_cdeg;
    output->sensor_timestamp_raw = physical->timestamp_raw;
    output->clip_flags = physical->clip_flags;
    output->temperature_valid = physical->temperature_valid;
    if (!imu_vec3f_is_finite(output->calibrated_gyro_sensor_rad_s) ||
        !imu_vec3f_is_finite(output->calibrated_accel_sensor_g) ||
        !imu_vec3f_is_finite(output->gyro_body_rad_s) ||
        !imu_vec3f_is_finite(output->gyro_bias_body_rad_s) ||
        !imu_vec3f_is_finite(output->specific_force_body_m_s2)) {
        goto invalid;
    }

    return true;

invalid:
    /* Clear even a late failure (e.g. overflow converting g to m/s²). */
    memset(output, 0, sizeof(*output));
    return false;
}

icm42688_fifo_codec_status_t imu_frontend_decode_packet(
    const imu_frontend_config_t *config,
    const uint8_t *packet,
    size_t packet_length,
    const imu_gyro_calibration_t *gyro_calibration,
    const imu_accel_calibration_t *accel_calibration,
    imu_frontend_output_t *output)
{
    icm42688_fifo_packet_t decoded;
    icm42688_fifo_physical_t physical;
    icm42688_fifo_codec_status_t status;

    if (output == NULL) {
        return ICM42688_FIFO_CODEC_NULL;
    }
    status = config == NULL ? ICM42688_FIFO_CODEC_NULL :
             icm42688_fifo_decode_packet(packet, packet_length, &decoded);
    if (status != ICM42688_FIFO_CODEC_OK) {
        memset(output, 0, sizeof(*output));
        return status;
    }
    if (!icm42688_fifo_packet_to_physical(&decoded, &physical)) {
        memset(output, 0, sizeof(*output));
        return ICM42688_FIFO_CODEC_INVALID_SAMPLE;
    }
    if (!imu_frontend_process_physical(config, &physical, gyro_calibration,
                                       accel_calibration, output)) {
        return ICM42688_FIFO_CODEC_INVALID_SAMPLE;
    }
    return ICM42688_FIFO_CODEC_OK;
}
