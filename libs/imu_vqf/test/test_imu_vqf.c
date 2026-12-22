/*
 * SPDX-License-Identifier: MIT
 */

#include "imu_vqf.h"
#include "golden_vectors.h"
#include "official_nominal_trace.h"

#include <float.h>
#include <inttypes.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_DT_S 0.001f
#define TEST_GOLDEN_QUAT_TOLERANCE 5.0e-6f
#define TEST_GOLDEN_BIAS_TOLERANCE 5.0e-7f
#define TEST_GOLDEN_SIGMA_TOLERANCE 5.0e-7f
#define TEST_FNV1A_OFFSET UINT64_C(0xcbf29ce484222325)
#define TEST_FNV1A_PRIME UINT64_C(0x100000001b3)

static void require_true(bool condition, const char *message)
{
    if (!condition) {
        (void)fprintf(stderr, "FAIL: %s\n", message);
        exit(EXIT_FAILURE);
    }
}

static void require_near(float actual,
                         float expected,
                         float tolerance,
                         const char *message)
{
    if (!isfinite(actual) || fabsf(actual - expected) > tolerance) {
        (void)fprintf(stderr,
                      "FAIL: %s actual=%.9g expected=%.9g tolerance=%.9g\n",
                      message,
                      (double)actual,
                      (double)expected,
                      (double)tolerance);
        exit(EXIT_FAILURE);
    }
}

static uint64_t fnv1a_byte(uint64_t hash, uint8_t value)
{
    return (hash ^ (uint64_t)value) * TEST_FNV1A_PRIME;
}

static uint64_t fnv1a_u32_le(uint64_t hash, uint32_t value)
{
    size_t byte_index;

    for (byte_index = 0u; byte_index < 4u; byte_index++) {
        hash = fnv1a_byte(
            hash,
            (uint8_t)(value >> (uint32_t)(byte_index * 8u)));
    }
    return hash;
}

static uint64_t fnv1a_u64_le(uint64_t hash, uint64_t value)
{
    size_t byte_index;

    for (byte_index = 0u; byte_index < 8u; byte_index++) {
        hash = fnv1a_byte(
            hash,
            (uint8_t)(value >> (uint64_t)(byte_index * 8u)));
    }
    return hash;
}

static uint64_t fnv1a_float(uint64_t hash, float value)
{
    uint32_t bits;

    if (isnan(value)) {
        bits = UINT32_C(0x7fc00000);
    } else {
        memcpy(&bits, &value, sizeof(bits));
    }
    return fnv1a_u32_le(hash, bits);
}

static uint64_t fnv1a_double(uint64_t hash, double value)
{
    uint64_t bits;

    if (isnan(value)) {
        bits = UINT64_C(0x7ff8000000000000);
    } else {
        memcpy(&bits, &value, sizeof(bits));
    }
    return fnv1a_u64_le(hash, bits);
}

static uint64_t fnv1a_float_array(uint64_t hash,
                                  const float *values,
                                  size_t length)
{
    size_t index;

    for (index = 0u; index < length; index++) {
        hash = fnv1a_float(hash, values[index]);
    }
    return hash;
}

static uint64_t fnv1a_double_array(uint64_t hash,
                                   const double *values,
                                   size_t length)
{
    size_t index;

    for (index = 0u; index < length; index++) {
        hash = fnv1a_double(hash, values[index]);
    }
    return hash;
}

static uint64_t nominal_trace_state_hash(
    uint64_t hash,
    uint32_t sample_index,
    const float gyro_rad_s[3],
    const float accel_m_s2[3],
    const imu_vqf_t *filter)
{
    hash = fnv1a_u32_le(hash, sample_index);
    hash = fnv1a_float_array(hash, gyro_rad_s, 3u);
    hash = fnv1a_float_array(hash, accel_m_s2, 3u);
    hash = fnv1a_float_array(hash, filter->gyro_quat, 4u);
    hash = fnv1a_float_array(hash, filter->accel_quat, 4u);
    hash = fnv1a_float_array(hash, filter->last_accel_lp, 3u);
    hash = fnv1a_double_array(hash, filter->accel_lp_state, 6u);
    hash = fnv1a_float(
        hash, filter->last_accel_correction_rate_rad_s);
    hash = fnv1a_float_array(hash, filter->gyro_bias_rad_s, 3u);
    hash = fnv1a_float_array(hash, filter->bias_covariance, 9u);
    hash = fnv1a_double_array(
        hash, filter->motion_bias_rotation_lp_state, 18u);
    hash = fnv1a_double_array(
        hash, filter->motion_bias_lp_state, 4u);
    hash = fnv1a_float_array(
        hash, filter->rest_last_squared_deviation, 2u);
    hash = fnv1a_float(hash, filter->rest_time_s);
    hash = fnv1a_float_array(hash, filter->rest_last_gyro_lp, 3u);
    hash = fnv1a_double_array(hash, filter->rest_gyro_lp_state, 6u);
    hash = fnv1a_float_array(hash, filter->rest_last_accel_lp, 3u);
    hash = fnv1a_double_array(hash, filter->rest_accel_lp_state, 6u);
    return fnv1a_byte(
        hash, filter->rest_detected ? (uint8_t)1u : (uint8_t)0u);
}

static void require_trace_hash(
    uint64_t actual,
    const imu_vqf_golden_trace_hash_t *expected)
{
    if (actual != expected->cumulative_hash) {
        (void)fprintf(
            stderr,
            "FAIL: official nominal trace sample %" PRIu32
            " actual=%016" PRIx64 " expected=%016" PRIx64 "\n",
            expected->sample_index,
            actual,
            expected->cumulative_hash);
        exit(EXIT_FAILURE);
    }
}

static void require_native_quaternion_getters(
    const imu_vqf_t *filter,
    const char *message)
{
    const float *first = filter->accel_quat;
    const float *second = filter->gyro_quat;
    const float expected[4] = {
        first[0] * second[0] - first[1] * second[1] -
            first[2] * second[2] - first[3] * second[3],
        first[0] * second[1] + first[1] * second[0] +
            first[2] * second[3] - first[3] * second[2],
        first[0] * second[2] - first[1] * second[3] +
            first[2] * second[0] + first[3] * second[1],
        first[0] * second[3] + first[1] * second[2] -
            first[2] * second[1] + first[3] * second[0],
    };
    float actual[4];

    require_true(imu_vqf_get_quaternion(filter, actual), message);
    require_true(memcmp(actual, expected, sizeof(actual)) == 0,
                 message);
    require_true(
        imu_vqf_get_gyro_propagated_quaternion(filter, actual),
        message);
    require_true(
        memcmp(actual, filter->gyro_quat, sizeof(actual)) == 0,
        message);
}

static void require_quaternion_norm(const imu_vqf_t *filter,
                                    float tolerance,
                                    const char *message)
{
    float quaternion[4];
    float norm_squared;

    require_true(imu_vqf_get_quaternion(filter, quaternion), message);
    norm_squared =
        quaternion[0] * quaternion[0] +
        quaternion[1] * quaternion[1] +
        quaternion[2] * quaternion[2] +
        quaternion[3] * quaternion[3];
    require_near(sqrtf(norm_squared), 1.0f, tolerance, message);
}

static float covariance_trace(const imu_vqf_t *filter)
{
    return filter->bias_covariance[0] +
           filter->bias_covariance[4] +
           filter->bias_covariance[8];
}

static void require_all_nan(const double *values,
                            size_t length,
                            const char *message)
{
    size_t i;

    for (i = 0u; i < length; i++) {
        require_true(isnan(values[i]), message);
    }
}

static void require_rebase_rejection_is_atomic(
    const imu_vqf_t *before,
    const imu_vqf_t *after,
    const char *message)
{
    imu_vqf_t normalized = *after;
    const uint32_t expected_rejected_count =
        before->rejected_gyro_bias_rebase_count == UINT32_MAX
            ? UINT32_MAX
            : before->rejected_gyro_bias_rebase_count + 1u;

    require_true(
        after->rejected_gyro_bias_rebase_count ==
            expected_rejected_count,
        message);
    require_true(
        (after->sticky_status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        message);
    normalized.status = before->status;
    normalized.sticky_status = before->sticky_status;
    normalized.rejected_gyro_bias_rebase_count =
        before->rejected_gyro_bias_rebase_count;
    require_true(memcmp(&normalized, before, sizeof(normalized)) == 0,
                 message);
}

static void require_rebase_success_changes_only_expected_state(
    const imu_vqf_t *before,
    const imu_vqf_t *after,
    const char *message)
{
    imu_vqf_t normalized = *after;

    memcpy(normalized.gyro_bias_rad_s, before->gyro_bias_rad_s,
           sizeof(normalized.gyro_bias_rad_s));
    memcpy(normalized.bias_covariance, before->bias_covariance,
           sizeof(normalized.bias_covariance));
    memcpy(normalized.motion_bias_rotation_lp_state,
           before->motion_bias_rotation_lp_state,
           sizeof(normalized.motion_bias_rotation_lp_state));
    memcpy(normalized.motion_bias_lp_state,
           before->motion_bias_lp_state,
           sizeof(normalized.motion_bias_lp_state));
    memcpy(normalized.rest_last_squared_deviation,
           before->rest_last_squared_deviation,
           sizeof(normalized.rest_last_squared_deviation));
    normalized.rest_time_s = before->rest_time_s;
    memcpy(normalized.rest_last_gyro_lp, before->rest_last_gyro_lp,
           sizeof(normalized.rest_last_gyro_lp));
    memcpy(normalized.rest_gyro_lp_state, before->rest_gyro_lp_state,
           sizeof(normalized.rest_gyro_lp_state));
    normalized.status = before->status;
    normalized.gyro_bias_rebase_count =
        before->gyro_bias_rebase_count;
    normalized.rest_gyro_reprime_pending =
        before->rest_gyro_reprime_pending;
    normalized.rest_detected = before->rest_detected;
    require_true(memcmp(&normalized, before, sizeof(normalized)) == 0,
                 message);
}

static void run_constant(imu_vqf_t *filter,
                         const float gyro[3],
                         const float accel[3],
                         uint32_t sample_count)
{
    uint32_t i;

    for (i = 0u; i < sample_count; i++) {
        const imu_vqf_status_t status =
            imu_vqf_update(filter, gyro, accel, TEST_DT_S);
        require_true((status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
                     "constant sequence update has no fault");
    }
}

static void require_golden(const imu_vqf_t *filter,
                           const imu_vqf_golden_state_t *golden,
                           const char *scenario)
{
    float quaternion[4];
    float bias[3];
    float sigma;
    imu_vqf_diagnostics_t diagnostics;
    size_t i;

    require_true(imu_vqf_get_quaternion(filter, quaternion), scenario);
    require_true(imu_vqf_get_gyro_bias(filter, bias, &sigma), scenario);
    require_true(imu_vqf_get_diagnostics(filter, &diagnostics), scenario);

    for (i = 0u; i < 4u; i++) {
        require_near(quaternion[i], golden->quaternion[i],
                     TEST_GOLDEN_QUAT_TOLERANCE, scenario);
    }
    for (i = 0u; i < 3u; i++) {
        require_near(bias[i], golden->bias_rad_s[i],
                     TEST_GOLDEN_BIAS_TOLERANCE, scenario);
    }
    require_near(sigma, golden->bias_sigma_rad_s,
                 TEST_GOLDEN_SIGMA_TOLERANCE, scenario);
    require_true(
        ((diagnostics.status & IMU_VQF_STATUS_REST_DETECTED) != 0u) ==
            golden->rest_detected,
        scenario);
    require_quaternion_norm(filter, 2.0e-6f, scenario);
}

static void test_configuration_and_reset(void)
{
    imu_vqf_t filter;
    imu_vqf_t zeroed_filter;
    imu_vqf_params_t params;
    imu_vqf_status_t status;
    float quaternion[4];

    memset(&zeroed_filter, 0, sizeof(zeroed_filter));
    require_true(
        imu_vqf_init(NULL, NULL, TEST_DT_S, TEST_DT_S) ==
            IMU_VQF_STATUS_NULL_ARGUMENT,
        "null init rejected");
    require_true(
        (imu_vqf_reset(&zeroed_filter) &
         IMU_VQF_STATUS_NOT_INITIALIZED) != 0u,
        "reset before init rejected");

    status = imu_vqf_init(&filter, NULL, 0.0f, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) != 0u,
                 "zero gyro period rejected");
    status = imu_vqf_init(&filter, NULL, NAN, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) != 0u,
                 "nonfinite gyro period rejected");

    imu_vqf_default_params(&params);
    params.tau_acc_s = NAN;
    status = imu_vqf_init(&filter, &params, TEST_DT_S, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) != 0u,
                 "nonfinite parameter rejected");

    status = imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_CONFIGURED) != 0u,
                 "default init configured");
    require_true((status & IMU_VQF_STATUS_YAW_RELATIVE) != 0u,
                 "six-axis yaw marked relative");
    require_true(!imu_vqf_is_ready(&filter),
                 "not ready before accelerometer sample");
    require_true(!imu_vqf_get_quaternion(&filter, quaternion),
                 "quaternion unavailable before accelerometer");
    require_true(
        imu_vqf_get_gyro_propagated_quaternion(&filter, quaternion) &&
            fabsf(quaternion[0] - 1.0f) < 1.0e-7f,
        "gyro-propagated quaternion available while aligning");
    require_true(sizeof(filter) <= 1024u,
                 "fixed state remains below one KiB");

    filter.params.tau_acc_s = 1.25f;
    status = imu_vqf_init(&filter, &filter.params,
                          TEST_DT_S, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) == 0u &&
                     filter.params.tau_acc_s == 1.25f,
                 "in-place parameter reinitialization");

    status = imu_vqf_reset(&filter);
    require_true(status ==
                     (IMU_VQF_STATUS_CONFIGURED |
                      IMU_VQF_STATUS_YAW_RELATIVE),
                 "reset status");
}

static void require_invalid_params(const imu_vqf_params_t *params,
                                   const char *message)
{
    imu_vqf_t filter;
    const imu_vqf_status_t status =
        imu_vqf_init(&filter, params, TEST_DT_S, TEST_DT_S);

    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) != 0u,
                 message);
}

static void test_configuration_boundaries(void)
{
    imu_vqf_t filter;
    imu_vqf_params_t params;
    imu_vqf_status_t status;

#define CHECK_INVALID_PARAM(member, value)                                 \
    do {                                                                    \
        imu_vqf_default_params(&params);                                    \
        params.member = (value);                                            \
        require_invalid_params(&params, "invalid parameter: " #member);     \
    } while (false)

    CHECK_INVALID_PARAM(tau_acc_s, NAN);
    CHECK_INVALID_PARAM(tau_acc_s, 0.0f);
    CHECK_INVALID_PARAM(bias_sigma_init_deg_s, NAN);
    CHECK_INVALID_PARAM(bias_sigma_init_deg_s, 0.0f);
    CHECK_INVALID_PARAM(bias_forgetting_time_s, NAN);
    CHECK_INVALID_PARAM(bias_forgetting_time_s, 0.0f);
    CHECK_INVALID_PARAM(bias_clip_deg_s, NAN);
    CHECK_INVALID_PARAM(bias_clip_deg_s, 0.0f);
    CHECK_INVALID_PARAM(bias_sigma_motion_deg_s, NAN);
    CHECK_INVALID_PARAM(bias_sigma_motion_deg_s, 0.0f);
    CHECK_INVALID_PARAM(bias_vertical_forgetting_factor, NAN);
    CHECK_INVALID_PARAM(bias_vertical_forgetting_factor, -1.0f);
    CHECK_INVALID_PARAM(bias_sigma_rest_deg_s, NAN);
    CHECK_INVALID_PARAM(bias_sigma_rest_deg_s, 0.0f);
    CHECK_INVALID_PARAM(rest_min_time_s, NAN);
    CHECK_INVALID_PARAM(rest_min_time_s, -1.0f);
    CHECK_INVALID_PARAM(rest_filter_tau_s, NAN);
    CHECK_INVALID_PARAM(rest_filter_tau_s, 0.0f);
    CHECK_INVALID_PARAM(rest_gyro_threshold_deg_s, NAN);
    CHECK_INVALID_PARAM(rest_gyro_threshold_deg_s, 0.0f);
    CHECK_INVALID_PARAM(rest_accel_threshold_m_s2, NAN);
    CHECK_INVALID_PARAM(rest_accel_threshold_m_s2, 0.0f);

#undef CHECK_INVALID_PARAM

    status = imu_vqf_init(&filter, NULL, 1.000001f, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) != 0u,
                 "gyro period above absolute maximum rejected");
    status = imu_vqf_init(&filter, NULL, TEST_DT_S, 1.000001f);
    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) != 0u,
                 "accel period above absolute maximum rejected");
    status = imu_vqf_init(&filter, NULL, TEST_DT_S, 0.5e-6f);
    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) != 0u,
                 "accel period below absolute minimum rejected");

    status = imu_vqf_init(&filter, NULL, 1.0e-6f, 1.0f);
    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) == 0u,
                 "inclusive absolute sample-period boundaries accepted");

    imu_vqf_default_params(&params);
    params.bias_sigma_init_deg_s = 1.0e20f;
    require_invalid_params(&params,
                           "overflowing initial covariance rejected");

    imu_vqf_default_params(&params);
    params.bias_forgetting_time_s = FLT_TRUE_MIN;
    require_invalid_params(&params,
                           "overflowing bias process noise rejected");

    imu_vqf_default_params(&params);
    params.bias_sigma_motion_deg_s = 1.0e6f;
    params.bias_vertical_forgetting_factor = 0.0f;
    require_invalid_params(
        &params, "overflowing vertical bias variance rejected");

    imu_vqf_default_params(&params);
    params.bias_sigma_rest_deg_s = 1.0e10f;
    require_invalid_params(&params,
                           "overflowing rest bias variance rejected");
}

static void require_fixed_default_init_rejected(
    const imu_vqf_params_t *params,
    float gyro_dt_s,
    float accel_dt_s,
    const char *message)
{
    imu_vqf_t filter;
    const imu_vqf_status_t status =
        imu_vqf_init_default_1khz_fixed(
            &filter, params, gyro_dt_s, accel_dt_s);

    require_true(
        status == IMU_VQF_STATUS_CONFIG_INVALID &&
            filter.status == IMU_VQF_STATUS_CONFIG_INVALID &&
            filter.sticky_status == IMU_VQF_STATUS_CONFIG_INVALID &&
            !imu_vqf_is_ready(&filter),
        message);
}

static void test_fixed_default_1khz_init(void)
{
    static const double target_accel_lp_b[3] = {
        0x1.dd0f424723f0ap-25,
        0x1.dd0f424723f0ap-24,
        0x1.dd0f424723f0ap-25,
    };
    static const double target_accel_lp_a[2] = {
        -0x1.ffd44f307077dp+0,
        0x1.ffa8a5d51df8dp-1,
    };
    static const double target_rest_lp_b[3] = {
        0x1.0be645e8a6be8p-19,
        0x1.0be645e8a6be8p-18,
        0x1.0be645e8a6be8p-19,
    };
    static const double target_rest_lp_a[2] = {
        -0x1.fef9db38d680ep+0,
        0x1.fdf4c257f2ea7p-1,
    };
    imu_vqf_t fixed;
    imu_vqf_t generic;
    imu_vqf_t null_params;
    imu_vqf_t dirty_params_fixed;
    imu_vqf_t dirty_params_generic;
    imu_vqf_params_t params;
    imu_vqf_params_t dirty_params;
    imu_vqf_status_t fixed_status;
    imu_vqf_status_t generic_status;
    uint32_t sample_index;

    require_true(
        imu_vqf_init_default_1khz_fixed(
            NULL, NULL, TEST_DT_S, TEST_DT_S) ==
            IMU_VQF_STATUS_NULL_ARGUMENT,
        "fixed 1 kHz init rejects null instance");

    memset(&params, 0, sizeof(params));
    imu_vqf_default_params(&params);
    require_true(
        imu_vqf_init_default_1khz_fixed(
            &fixed, &params, TEST_DT_S, TEST_DT_S) ==
            (IMU_VQF_STATUS_CONFIGURED |
             IMU_VQF_STATUS_YAW_RELATIVE),
        "fixed 1 kHz init accepts exact defaults");
    require_true(
        imu_vqf_init_default_1khz_fixed(
            &null_params, NULL, TEST_DT_S, TEST_DT_S) ==
            (IMU_VQF_STATUS_CONFIGURED |
             IMU_VQF_STATUS_YAW_RELATIVE),
        "fixed 1 kHz init accepts null default parameters");
    require_true(
        memcmp(&fixed, &null_params, sizeof(fixed)) == 0,
        "fixed explicit and null defaults initialize identical state");

    /*
     * Simulate a valid caller struct whose ABI padding contains arbitrary
     * prior stack data. Both initialization paths must canonicalize the full
     * retained state instead of copying those bytes into imu_vqf_t.
     */
    memset(&dirty_params, 0xa5, sizeof(dirty_params));
    dirty_params.tau_acc_s = params.tau_acc_s;
    dirty_params.motion_bias_enabled = params.motion_bias_enabled;
    dirty_params.rest_bias_enabled = params.rest_bias_enabled;
    dirty_params.bias_sigma_init_deg_s =
        params.bias_sigma_init_deg_s;
    dirty_params.bias_forgetting_time_s =
        params.bias_forgetting_time_s;
    dirty_params.bias_clip_deg_s = params.bias_clip_deg_s;
    dirty_params.bias_sigma_motion_deg_s =
        params.bias_sigma_motion_deg_s;
    dirty_params.bias_vertical_forgetting_factor =
        params.bias_vertical_forgetting_factor;
    dirty_params.bias_sigma_rest_deg_s =
        params.bias_sigma_rest_deg_s;
    dirty_params.rest_min_time_s = params.rest_min_time_s;
    dirty_params.rest_filter_tau_s = params.rest_filter_tau_s;
    dirty_params.rest_gyro_threshold_deg_s =
        params.rest_gyro_threshold_deg_s;
    dirty_params.rest_accel_threshold_m_s2 =
        params.rest_accel_threshold_m_s2;
    require_true(
        imu_vqf_init_default_1khz_fixed(
            &dirty_params_fixed, &dirty_params,
            TEST_DT_S, TEST_DT_S) ==
            (IMU_VQF_STATUS_CONFIGURED |
             IMU_VQF_STATUS_YAW_RELATIVE) &&
            memcmp(&dirty_params_fixed, &null_params,
                   sizeof(dirty_params_fixed)) == 0,
        "fixed init canonicalizes caller parameter padding");
    require_true(
        imu_vqf_init(
            &dirty_params_generic, &dirty_params,
            TEST_DT_S, TEST_DT_S) ==
            (IMU_VQF_STATUS_CONFIGURED |
             IMU_VQF_STATUS_YAW_RELATIVE) &&
            memcmp(&dirty_params_generic.params,
                   &null_params.params,
                   sizeof(dirty_params_generic.params)) == 0,
        "generic init canonicalizes caller parameter padding");

    require_true(
        memcmp(fixed.accel_lp_b, target_accel_lp_b,
               sizeof(target_accel_lp_b)) == 0 &&
            memcmp(fixed.accel_lp_a, target_accel_lp_a,
                   sizeof(target_accel_lp_a)) == 0 &&
            memcmp(fixed.rest_gyro_lp_b, target_rest_lp_b,
                   sizeof(target_rest_lp_b)) == 0 &&
            memcmp(fixed.rest_gyro_lp_a, target_rest_lp_a,
                   sizeof(target_rest_lp_a)) == 0 &&
            memcmp(fixed.rest_accel_lp_b, target_rest_lp_b,
                   sizeof(target_rest_lp_b)) == 0 &&
            memcmp(fixed.rest_accel_lp_a, target_rest_lp_a,
                   sizeof(target_rest_lp_a)) == 0,
        "fixed 1 kHz init embeds pinned target coefficient bits");
    require_true(
        fixed.bias_p0 == 0x1.388p+11f &&
            fixed.bias_v == 0x1.0624dep-10f &&
            fixed.bias_motion_w == 0x1.312dc8p+23f &&
            fixed.bias_vertical_w == 0x1.748864p+36f &&
            fixed.bias_rest_w == 0x1.3c71p+16f,
        "fixed 1 kHz init embeds pinned derived float bits");

    require_fixed_default_init_rejected(
        &params, 0.002f, TEST_DT_S,
        "fixed 1 kHz init rejects non-1-kHz gyro period");
    require_fixed_default_init_rejected(
        &params, TEST_DT_S, 0.002f,
        "fixed 1 kHz init rejects non-1-kHz accel period");

#define CHECK_FIXED_NONDEFAULT(member, value)                              \
    do {                                                                    \
        imu_vqf_params_t changed = params;                                  \
        changed.member = (value);                                           \
        require_fixed_default_init_rejected(                                \
            &changed, TEST_DT_S, TEST_DT_S,                                 \
            "fixed 1 kHz init rejects nondefault " #member);                \
    } while (false)

    CHECK_FIXED_NONDEFAULT(tau_acc_s, 2.0f);
    CHECK_FIXED_NONDEFAULT(motion_bias_enabled, false);
    CHECK_FIXED_NONDEFAULT(rest_bias_enabled, false);
    CHECK_FIXED_NONDEFAULT(bias_sigma_init_deg_s, 0.6f);
    CHECK_FIXED_NONDEFAULT(bias_forgetting_time_s, 101.0f);
    CHECK_FIXED_NONDEFAULT(bias_clip_deg_s, 2.1f);
    CHECK_FIXED_NONDEFAULT(bias_sigma_motion_deg_s, 0.2f);
    CHECK_FIXED_NONDEFAULT(bias_vertical_forgetting_factor, 0.0002f);
    CHECK_FIXED_NONDEFAULT(bias_sigma_rest_deg_s, 0.04f);
    CHECK_FIXED_NONDEFAULT(rest_min_time_s, 1.6f);
    CHECK_FIXED_NONDEFAULT(rest_filter_tau_s, 0.6f);
    CHECK_FIXED_NONDEFAULT(rest_gyro_threshold_deg_s, 2.1f);
    CHECK_FIXED_NONDEFAULT(rest_accel_threshold_m_s2, 0.6f);

#undef CHECK_FIXED_NONDEFAULT

    require_true(
        imu_vqf_init_default_1khz_fixed(
            &fixed, &fixed.params, TEST_DT_S, TEST_DT_S) ==
            (IMU_VQF_STATUS_CONFIGURED |
             IMU_VQF_STATUS_YAW_RELATIVE),
        "fixed 1 kHz init is safe with aliased parameters");

    require_true(
        imu_vqf_init(&generic, &params, TEST_DT_S, TEST_DT_S) ==
            (IMU_VQF_STATUS_CONFIGURED |
             IMU_VQF_STATUS_YAW_RELATIVE),
        "generic instance initializes for fixed differential test");
    memcpy(generic.accel_lp_b, fixed.accel_lp_b,
           sizeof(generic.accel_lp_b));
    memcpy(generic.accel_lp_a, fixed.accel_lp_a,
           sizeof(generic.accel_lp_a));
    memcpy(generic.rest_gyro_lp_b, fixed.rest_gyro_lp_b,
           sizeof(generic.rest_gyro_lp_b));
    memcpy(generic.rest_gyro_lp_a, fixed.rest_gyro_lp_a,
           sizeof(generic.rest_gyro_lp_a));
    memcpy(generic.rest_accel_lp_b, fixed.rest_accel_lp_b,
           sizeof(generic.rest_accel_lp_b));
    memcpy(generic.rest_accel_lp_a, fixed.rest_accel_lp_a,
           sizeof(generic.rest_accel_lp_a));
    require_true(
        imu_vqf_reset(&fixed) ==
                (IMU_VQF_STATUS_CONFIGURED |
                 IMU_VQF_STATUS_YAW_RELATIVE) &&
            imu_vqf_reset(&generic) ==
                (IMU_VQF_STATUS_CONFIGURED |
                 IMU_VQF_STATUS_YAW_RELATIVE) &&
            memcmp(&fixed, &generic, sizeof(fixed)) == 0,
        "fixed and coefficient-canonicalized generic initial state matches");

    for (sample_index = 1u;
         sample_index <= IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT;
         sample_index++) {
        float gyro[3];
        float accel[3];

        imu_vqf_official_trace_sample(sample_index, gyro, accel);
        fixed_status =
            imu_vqf_update(&fixed, gyro, accel, TEST_DT_S);
        generic_status =
            imu_vqf_update(&generic, gyro, accel, TEST_DT_S);
        require_true(
            fixed_status == generic_status &&
                memcmp(&fixed, &generic, sizeof(fixed)) == 0,
            "fixed and canonicalized generic trace state matches bit-for-bit");
    }
}

static void test_timing_and_api_boundaries(void)
{
    imu_vqf_t filter;
    imu_vqf_t invalid_status_filter;
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2};
    float quaternion[4];
    imu_vqf_status_t status;

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    status = imu_vqf_update_gyro(
        &filter, gyro, 0.24f * TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_DT_INVALID) != 0u,
                 "positive dt below relative minimum rejected");
    status = imu_vqf_update_gyro(
        &filter, gyro, IMU_VQF_DT_MIN_FACTOR * TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_GYRO_UPDATED) != 0u,
                 "relative minimum dt accepted");
    status = imu_vqf_update_gyro(
        &filter, gyro, IMU_VQF_DT_MAX_FACTOR * TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_GYRO_UPDATED) != 0u,
                 "relative maximum dt accepted");
    status = imu_vqf_update_accel(
        &filter, accel,
        (IMU_VQF_DT_MAX_FACTOR + 0.01f) * TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_DT_INVALID) != 0u,
                 "accelerometer dt above relative maximum rejected");

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, 0.01f);
    status = imu_vqf_update(&filter, gyro, accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_DT_INVALID) != 0u,
                 "combined update rejects accel-incompatible dt");

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    require_true(!imu_vqf_is_ready(NULL),
                 "null instance is not ready");
    require_true(!imu_vqf_is_ready(&filter),
                 "configured filter is not ready before accel");
    (void)imu_vqf_update_accel(&filter, accel, TEST_DT_S);
    require_true(imu_vqf_is_ready(&filter),
                 "filter ready after valid accel");

    invalid_status_filter = filter;
    invalid_status_filter.status = 0u;
    require_true(
        !imu_vqf_get_quaternion(&invalid_status_filter, quaternion),
        "configured flag corruption invalidates instance");
    require_true(!imu_vqf_get_quaternion(NULL, quaternion),
                 "null quaternion instance rejected");

    imu_vqf_clear_sticky_status(NULL);
    memset(&invalid_status_filter, 0, sizeof(invalid_status_filter));
    imu_vqf_clear_sticky_status(&invalid_status_filter);
}

static void test_stationary_golden(void)
{
    imu_vqf_t filter;
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2};
    imu_vqf_diagnostics_t diagnostics;

    require_true(
        (imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S) &
         IMU_VQF_STATUS_CONFIG_INVALID) == 0u,
        "stationary init");
    run_constant(&filter, gyro, accel, 3000u);
    require_golden(&filter, &IMU_VQF_GOLDEN_STATIONARY_3000,
                   "stationary official golden");
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "stationary diagnostics");
    require_true(diagnostics.gyro_update_count == 3000u,
                 "stationary gyro count");
    require_true(diagnostics.accel_update_count == 3000u,
                 "stationary accel count");
    require_near(diagnostics.last_accel_norm_m_s2,
                 IMU_VQF_GRAVITY_M_S2, 1.0e-5f,
                 "stationary acceleration norm");
}

static void test_tilt_golden(void)
{
    imu_vqf_t filter;
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 6.93434858f, 6.93434858f};

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    run_constant(&filter, gyro, accel, 3000u);
    require_golden(&filter, &IMU_VQF_GOLDEN_TILT_ROLL_45_3000,
                   "tilt official golden");
}

static void test_constant_yaw_golden(void)
{
    imu_vqf_t filter;
    const float half_pi = 1.57079632679489661923f;
    const float gyro[3] = {0.0f, 0.0f, half_pi};
    const float accel[3] = {0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2};
    float yaw;

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    run_constant(&filter, gyro, accel, 1000u);
    require_golden(&filter, &IMU_VQF_GOLDEN_YAW_90_DEG_1000,
                   "constant yaw official golden");
    require_true(imu_vqf_get_relative_yaw(&filter, &yaw),
                 "relative yaw available");
    require_near(yaw, half_pi, 2.0e-5f, "relative yaw value");
}

static void test_moving_acceleration_golden(void)
{
    imu_vqf_t filter;
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float level_accel[3] = {
        0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2
    };
    const float burst_accel[3] = {
        3.0f, 0.0f, IMU_VQF_GRAVITY_M_S2
    };

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    run_constant(&filter, gyro, level_accel, 4000u);
    run_constant(&filter, gyro, burst_accel, 1000u);
    require_golden(
        &filter, &IMU_VQF_GOLDEN_MOVING_ACCEL_BURST_1000,
        "moving acceleration official golden");
    run_constant(&filter, gyro, level_accel, 3000u);
    require_golden(
        &filter, &IMU_VQF_GOLDEN_MOVING_ACCEL_RECOVERY_3000,
        "moving acceleration recovery official golden");
}

static void test_stationary_bias_golden(void)
{
    imu_vqf_t filter;
    const float biased_gyro[3] = {0.01f, -0.005f, 0.002f};
    const float accel[3] = {0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2};

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    run_constant(&filter, biased_gyro, accel, 10000u);
    require_golden(&filter, &IMU_VQF_GOLDEN_STATIONARY_BIAS_10000,
                   "stationary bias official golden");
}

static void test_official_nominal_trace(void)
{
    imu_vqf_t filter;
    uint64_t cumulative_hash = TEST_FNV1A_OFFSET;
    uint32_t sample_index;
    size_t checkpoint_index = 0u;
    const size_t checkpoint_count =
        sizeof(IMU_VQF_GOLDEN_NOMINAL_TRACE_HASHES) /
        sizeof(IMU_VQF_GOLDEN_NOMINAL_TRACE_HASHES[0]);

    require_true(
        imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S) ==
            (IMU_VQF_STATUS_CONFIGURED |
             IMU_VQF_STATUS_YAW_RELATIVE),
        "official nominal trace init");
    require_true(
        memcmp(filter.accel_lp_b,
               IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS.accel_lp_b,
               sizeof(filter.accel_lp_b)) == 0 &&
            memcmp(
                filter.accel_lp_a,
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS.accel_lp_a,
                sizeof(filter.accel_lp_a)) == 0 &&
            memcmp(
                filter.rest_gyro_lp_b,
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS.rest_lp_b,
                sizeof(filter.rest_gyro_lp_b)) == 0 &&
            memcmp(
                filter.rest_gyro_lp_a,
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS.rest_lp_a,
                sizeof(filter.rest_gyro_lp_a)) == 0 &&
            memcmp(
                filter.rest_accel_lp_b,
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS.rest_lp_b,
                sizeof(filter.rest_accel_lp_b)) == 0 &&
            memcmp(
                filter.rest_accel_lp_a,
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS.rest_lp_a,
                sizeof(filter.rest_accel_lp_a)) == 0,
        "official nominal trace filter coefficient bits");
    require_true(
        filter.bias_p0 ==
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS.bias_p0 &&
            filter.bias_v ==
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS.bias_v &&
            filter.bias_motion_w ==
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS
                    .bias_motion_w &&
            filter.bias_vertical_w ==
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS
                    .bias_vertical_w &&
            filter.bias_rest_w ==
                IMU_VQF_GOLDEN_DEFAULT_1KHZ_COEFFICIENTS.bias_rest_w,
        "official nominal trace bias coefficient bits");

    for (sample_index = 1u;
         sample_index <= IMU_VQF_OFFICIAL_TRACE_SAMPLE_COUNT;
         sample_index++) {
        float gyro[3];
        float accel[3];
        const imu_vqf_status_t expected_updates =
            IMU_VQF_STATUS_GYRO_UPDATED |
            IMU_VQF_STATUS_ACCEL_UPDATED;
        imu_vqf_status_t status;

        imu_vqf_official_trace_sample(
            sample_index, gyro, accel);
        status = imu_vqf_update(
            &filter, gyro, accel, TEST_DT_S);
        require_true(
            (status & IMU_VQF_STATUS_FAULT_MASK) == 0u &&
                (status & expected_updates) == expected_updates,
            "official nominal trace update accepted");

        cumulative_hash = nominal_trace_state_hash(
            cumulative_hash, sample_index, gyro, accel, &filter);

        if (sample_index == UINT32_C(5725)) {
            require_true(!filter.rest_detected,
                         "official trace before rest entry");
        } else if (sample_index == UINT32_C(5726)) {
            require_true(filter.rest_detected,
                         "official trace rest entry");
        } else if (sample_index == UINT32_C(6000)) {
            require_true(filter.rest_detected,
                         "official trace rest retained");
        } else if (sample_index == UINT32_C(6001)) {
            require_true(!filter.rest_detected,
                         "official trace immediate rest exit");
        }

        if (checkpoint_index < checkpoint_count &&
            sample_index ==
                IMU_VQF_GOLDEN_NOMINAL_TRACE_HASHES
                    [checkpoint_index].sample_index) {
            require_trace_hash(
                cumulative_hash,
                &IMU_VQF_GOLDEN_NOMINAL_TRACE_HASHES
                    [checkpoint_index]);
            require_native_quaternion_getters(
                &filter, "official trace native quaternion getters");
            checkpoint_index++;
        }
    }

    require_true(checkpoint_index == checkpoint_count,
                 "all official trace checkpoints visited");
}

static void test_split_and_combined_equivalence(void)
{
    imu_vqf_t combined;
    imu_vqf_t split;
    const float gyro[3] = {0.2f, -0.1f, 0.05f};
    const float accel[3] = {0.4f, -0.2f, IMU_VQF_GRAVITY_M_S2};
    float combined_quaternion[4];
    float split_quaternion[4];
    uint32_t i;
    size_t component;

    (void)imu_vqf_init(&combined, NULL, TEST_DT_S, TEST_DT_S);
    (void)imu_vqf_init(&split, NULL, TEST_DT_S, TEST_DT_S);

    for (i = 0u; i < 4000u; i++) {
        (void)imu_vqf_update(&combined, gyro, accel, TEST_DT_S);
        (void)imu_vqf_update_gyro(&split, gyro, TEST_DT_S);
        (void)imu_vqf_update_accel(&split, accel, TEST_DT_S);
    }

    require_true(imu_vqf_get_quaternion(&combined,
                                        combined_quaternion),
                 "combined quaternion available");
    require_true(imu_vqf_get_quaternion(&split, split_quaternion),
                 "split quaternion available");
    for (component = 0u; component < 4u; component++) {
        require_near(split_quaternion[component],
                     combined_quaternion[component], 1.0e-7f,
                     "split and combined quaternion");
    }
}

static void test_reliable_accel_weight_one_parity(void)
{
    imu_vqf_t reference;
    imu_vqf_t reliable;
    uint32_t i;

    (void)imu_vqf_init(&reference, NULL, TEST_DT_S, TEST_DT_S);
    (void)imu_vqf_init(&reliable, NULL, TEST_DT_S, TEST_DT_S);

    for (i = 0u; i < 5000u; i++) {
        const float phase = (float)i * 0.0017f;
        const float gyro[3] = {
            0.2f * sinf(phase),
            -0.1f * cosf(phase * 0.7f),
            0.03f,
        };
        const float accel[3] = {
            0.7f * sinf(phase * 0.31f),
            0.5f * cosf(phase * 0.23f),
            IMU_VQF_GRAVITY_M_S2 +
                0.2f * sinf(phase * 0.11f),
        };
        const float dt_s =
            (i % 3u == 0u) ? 0.0009f :
            ((i % 3u == 1u) ? TEST_DT_S : 0.0011f);
        imu_vqf_status_t reference_status;
        imu_vqf_status_t reliable_status;

        reference_status =
            imu_vqf_update_gyro(&reference, gyro, dt_s);
        reliable_status =
            imu_vqf_update_gyro(&reliable, gyro, dt_s);
        require_true(reference_status == reliable_status,
                     "reliability-one gyro status parity");

        reference_status =
            imu_vqf_update_accel(&reference, accel, dt_s);
        reliable_status = imu_vqf_update_accel_reliable(
            &reliable, accel, dt_s, 1.0f, true);
        require_true(reference_status == reliable_status,
                     "reliability-one accel status parity");
        require_true(
            memcmp(&reference, &reliable, sizeof(reference)) == 0,
            "reliability-one state is bit-identical to reference API");
    }
}

static void test_reliable_accel_zero_advances_observations(void)
{
    imu_vqf_t filter;
    const float first_accel[3] = {
        0.0f, 6.93434858f, 6.93434858f
    };
    const float second_accel[3] = {
        1.0f, 6.0f, 7.0f
    };
    float accel_quat_before[4];
    imu_vqf_diagnostics_t diagnostics;
    imu_vqf_status_t status;

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    memcpy(accel_quat_before, filter.accel_quat,
           sizeof(accel_quat_before));

    status = imu_vqf_update_accel_reliable(
        &filter, first_accel, 0.0011f, 0.0f, false);
    require_true((status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u &&
                     (status & IMU_VQF_STATUS_DT_DEVIATION) != 0u,
                 "zero reliability accepts physical accel and actual dt");
    require_true(
        memcmp(accel_quat_before, filter.accel_quat,
               sizeof(accel_quat_before)) == 0,
        "zero reliability applies no inclination correction");
    require_true(!filter.have_accel && !imu_vqf_is_ready(&filter),
                 "zero reliability cannot initialize gravity alignment");
    require_near(filter.last_accel_lp[1], first_accel[1], 0.0f,
                 "zero reliability advances inclination input filter");
    require_near(filter.rest_last_accel_lp[2], first_accel[2], 0.0f,
                 "zero reliability advances rest observation filter");
    require_near(filter.rest_time_s, 0.0011f, 1.0e-9f,
                 "rest observation uses actual elapsed dt");
    require_near(
        filter.last_accel_correction_rate_rad_s, 0.0f, 0.0f,
        "zero reliability reports zero applied correction rate");

    status = imu_vqf_update_accel_reliable(
        &filter, second_accel, 0.0009f, 0.0f, false);
    require_true((status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u,
                 "second zero-reliability observation accepted");
    require_true(filter.accel_lp_state[1] == 2.0 &&
                     filter.rest_accel_lp_state[1] == 2.0 &&
                     filter.motion_bias_rotation_lp_state[1] == 2.0,
                 "all real-accel-dependent filters advance");
    require_true(filter.rest_last_squared_deviation[1] > 0.0f,
                 "real accel updates rest deviation");
    require_true(
        memcmp(accel_quat_before, filter.accel_quat,
               sizeof(accel_quat_before)) == 0,
        "repeated zero reliability leaves inclination unchanged");
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "zero-reliability diagnostics available");
    require_true(diagnostics.accel_update_count == 2u,
                 "zero-reliability observations are counted");
    require_near(diagnostics.last_accel_dt_s, 0.0009f, 0.0f,
                 "diagnostics retain actual elapsed dt");
}

static void test_fractional_correction_near_level(void)
{
    imu_vqf_t filter;
    const float tilt = 0.0001f;
    const float accel[3] = {
        0.0f, tilt * IMU_VQF_GRAVITY_M_S2, IMU_VQF_GRAVITY_M_S2
    };

    /* A float cosine rounds to 1 here. Half weight must still rotate the
     * quaternion by half the tilt, with a matching rate diagnostic. */
    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    const imu_vqf_status_t status = imu_vqf_update_accel_reliable(
        &filter, accel, TEST_DT_S, 0.5f, false);
    require_true((status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u,
                 "small fractional correction accepted");
    require_near(filter.accel_quat[1], tilt * 0.25f, 1.0e-8f,
                 "fractional correction retains horizontal information");
    require_near(filter.last_accel_correction_rate_rad_s,
                 tilt * 0.5f / TEST_DT_S, 1.0e-5f,
                 "small fractional correction reports the applied rate");
}

static void test_reliable_accel_fractional_correction(void)
{
    imu_vqf_t full;
    imu_vqf_t half;
    imu_vqf_params_t params;
    const float tilted_accel[3] = {
        0.0f, 6.93434858f, 6.93434858f
    };
    float full_angle;
    float half_angle;

    imu_vqf_default_params(&params);
    params.motion_bias_enabled = false;
    params.rest_bias_enabled = false;
    (void)imu_vqf_init(&full, &params, TEST_DT_S, TEST_DT_S);
    (void)imu_vqf_init(&half, &params, TEST_DT_S, TEST_DT_S);

    (void)imu_vqf_update_accel_reliable(
        &full, tilted_accel, TEST_DT_S, 1.0f, false);
    (void)imu_vqf_update_accel_reliable(
        &half, tilted_accel, TEST_DT_S, 0.5f, false);

    full_angle =
        2.0f * acosf(fabsf(full.accel_quat[0]));
    half_angle =
        2.0f * acosf(fabsf(half.accel_quat[0]));
    require_near(half_angle, 0.5f * full_angle, 2.0e-6f,
                 "fractional reliability scales inclination angle");
    require_near(
        half.last_accel_correction_rate_rad_s,
        0.5f * full.last_accel_correction_rate_rad_s,
        2.0e-5f,
        "fractional reliability scales applied correction rate");
    require_true(
        memcmp(full.last_accel_lp, half.last_accel_lp,
               sizeof(full.last_accel_lp)) == 0 &&
            memcmp(full.accel_lp_state, half.accel_lp_state,
                   sizeof(full.accel_lp_state)) == 0,
        "fractional reliability does not alter physical accel filtering");
}

static void test_reliable_accel_motion_bias_information(void)
{
    imu_vqf_t baseline;
    imu_vqf_t zero_reliability;
    imu_vqf_t half_reliability;
    imu_vqf_t full_reliability;
    imu_vqf_t tiny_reliability;
    imu_vqf_params_t params;
    const float gyro[3] = {0.01f, -0.005f, 0.002f};
    const float level_accel[3] = {
        0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2
    };
    const float disturbed_accel[3] = {
        4.0f, -3.0f, IMU_VQF_GRAVITY_M_S2
    };
    float baseline_bias[3];
    float zero_bias[3];
    float trace_before;
    uint32_t i;
    imu_vqf_status_t status;

    imu_vqf_default_params(&params);
    params.rest_bias_enabled = false;
    (void)imu_vqf_init(&baseline, &params, TEST_DT_S, TEST_DT_S);
    for (i = 0u; i < 4000u; i++) {
        (void)imu_vqf_update_gyro(&baseline, gyro, TEST_DT_S);
        (void)imu_vqf_update_accel_reliable(
            &baseline, level_accel, TEST_DT_S, 1.0f, false);
    }

    zero_reliability = baseline;
    half_reliability = baseline;
    full_reliability = baseline;
    tiny_reliability = baseline;
    trace_before = covariance_trace(&baseline);
    require_true(imu_vqf_get_gyro_bias(
                     &baseline, baseline_bias, NULL),
                 "motion-bias baseline available");

    status = imu_vqf_update_accel_reliable(
        &zero_reliability, disturbed_accel, TEST_DT_S, 0.0f, false);
    require_true((status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
                 "zero-reliability motion update has no fault");
    require_true(imu_vqf_get_gyro_bias(
                     &zero_reliability, zero_bias, NULL),
                 "zero-reliability bias available");
    require_true(memcmp(baseline_bias, zero_bias,
                        sizeof(baseline_bias)) == 0,
                 "zero reliability cannot change motion bias");
    require_true(covariance_trace(&zero_reliability) >= trace_before,
                 "zero reliability cannot contract bias covariance");

    status = imu_vqf_update_accel_reliable(
        &half_reliability, disturbed_accel, TEST_DT_S, 0.5f, false);
    require_true((status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
                 "half-reliability motion update has no fault");

    status = imu_vqf_update_accel_reliable(
        &full_reliability, disturbed_accel, TEST_DT_S, 1.0f, false);
    require_true((status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
                 "full-reliability motion update has no fault");
    require_true(covariance_trace(&full_reliability) <
                     covariance_trace(&zero_reliability),
                 "full reliability supplies more bias information");
    require_true(covariance_trace(&full_reliability) <
                     covariance_trace(&half_reliability) &&
                     covariance_trace(&half_reliability) <
                     covariance_trace(&zero_reliability),
                 "motion-bias information scales monotonically");

    status = imu_vqf_update_accel_reliable(
        &tiny_reliability, disturbed_accel, TEST_DT_S,
        FLT_TRUE_MIN, false);
    require_true((status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
                 "finite in-range tiny reliability is accepted");
    require_true(covariance_trace(&tiny_reliability) >= trace_before,
                 "unrepresentably weak information cannot contract covariance");
}

static void test_reliable_accel_rest_eligibility(void)
{
    imu_vqf_t resting;
    imu_vqf_t ineligible;
    imu_vqf_t eligible;
    imu_vqf_params_t params;
    const float biased_gyro[3] = {0.01f, -0.005f, 0.002f};
    const float accel[3] = {
        0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2
    };
    float ineligible_bias[3];
    float eligible_bias[3];
    imu_vqf_status_t status;
    uint32_t i;

    imu_vqf_default_params(&params);
    params.motion_bias_enabled = false;
    params.rest_min_time_s = 0.0f;
    (void)imu_vqf_init(&resting, &params, TEST_DT_S, TEST_DT_S);

    for (i = 0u; i < 10u; i++) {
        (void)imu_vqf_update_gyro(
            &resting, biased_gyro, TEST_DT_S);
        status = imu_vqf_update_accel_reliable(
            &resting, accel, TEST_DT_S, 0.0f, false);
        require_true((status & IMU_VQF_STATUS_REST_DETECTED) != 0u,
                     "internal rest observations advance while ineligible");
    }

    ineligible = resting;
    eligible = resting;
    (void)imu_vqf_update_gyro(
        &ineligible, biased_gyro, TEST_DT_S);
    (void)imu_vqf_update_gyro(
        &eligible, biased_gyro, TEST_DT_S);

    status = imu_vqf_update_accel_reliable(
        &ineligible, accel, TEST_DT_S, 0.0f, false);
    require_true((status & IMU_VQF_STATUS_REST_DETECTED) != 0u,
                 "external ineligibility does not falsify internal rest");
    status = imu_vqf_update_accel_reliable(
        &eligible, accel, TEST_DT_S, 0.0f, true);
    require_true((status & IMU_VQF_STATUS_REST_DETECTED) != 0u,
                 "independently eligible rest remains detected");

    require_true(covariance_trace(&eligible) <
                     covariance_trace(&ineligible),
                 "rest bias covariance contracts only when eligible");
    require_true(imu_vqf_get_gyro_bias(
                     &ineligible, ineligible_bias, NULL) &&
                     imu_vqf_get_gyro_bias(
                         &eligible, eligible_bias, NULL),
                 "rest eligibility biases available");
    require_true(memcmp(ineligible_bias, eligible_bias,
                        sizeof(ineligible_bias)) != 0,
                 "eligible rest alone permits gyro-bias correction");
}

static void test_reliable_accel_input_guards(void)
{
    imu_vqf_t filter;
    imu_vqf_t uninitialized;
    const float accel[3] = {
        0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2
    };
    float accel_quat_before[4];
    double accel_filter_before[3 * 2];
    imu_vqf_status_t status;

    memset(&uninitialized, 0, sizeof(uninitialized));
    require_true(
        imu_vqf_update_accel_reliable(
            NULL, accel, TEST_DT_S, 1.0f, true) ==
            IMU_VQF_STATUS_NULL_ARGUMENT,
        "reliable update rejects null instance");
    require_true(
        (imu_vqf_update_accel_reliable(
             &uninitialized, accel, TEST_DT_S, 1.0f, true) &
         IMU_VQF_STATUS_NOT_INITIALIZED) != 0u,
        "reliable update rejects uninitialized instance");

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    memcpy(accel_quat_before, filter.accel_quat,
           sizeof(accel_quat_before));
    memcpy(accel_filter_before, filter.accel_lp_state,
           sizeof(accel_filter_before));

    status = imu_vqf_update_accel_reliable(
        &filter, accel, TEST_DT_S, NAN, false);
    require_true((status & IMU_VQF_STATUS_RELIABILITY_INVALID) != 0u,
                 "nonfinite reliability rejected");
    status = imu_vqf_update_accel_reliable(
        &filter, accel, TEST_DT_S, -0.01f, false);
    require_true((status & IMU_VQF_STATUS_RELIABILITY_INVALID) != 0u,
                 "negative reliability rejected");
    status = imu_vqf_update_accel_reliable(
        &filter, accel, TEST_DT_S, 1.01f, false);
    require_true((status & IMU_VQF_STATUS_RELIABILITY_INVALID) != 0u,
                 "reliability above one rejected");
    require_true(filter.accel_update_count == 0u &&
                     filter.rejected_accel_count == 3u,
                 "invalid reliability rejects rather than advances");
    require_true(
        memcmp(accel_quat_before, filter.accel_quat,
               sizeof(accel_quat_before)) == 0 &&
            memcmp(accel_filter_before, filter.accel_lp_state,
                   sizeof(accel_filter_before)) == 0,
        "invalid reliability leaves orientation and filters unchanged");

    status = imu_vqf_update_accel_reliable(
        &filter, accel, TEST_DT_S, -0.0f, false);
    require_true((status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u &&
                     (status &
                      IMU_VQF_STATUS_RELIABILITY_INVALID) == 0u,
                 "negative zero is valid zero reliability");
    require_true(
        (filter.sticky_status &
         IMU_VQF_STATUS_RELIABILITY_INVALID) != 0u,
        "invalid reliability fault latches");
}

static void test_rest_evidence_invalidation(void)
{
    imu_vqf_t filter;
    imu_vqf_t expected;
    imu_vqf_t uninitialized;
    imu_vqf_params_t params;
    const float quiet_gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {
        0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2
    };
    float covariance_before_recovery;
    float covariance_before_rest_return;
    imu_vqf_status_t status;

    memset(&uninitialized, 0, sizeof(uninitialized));
    require_true(
        imu_vqf_invalidate_rest_evidence(NULL) ==
            IMU_VQF_STATUS_NULL_ARGUMENT,
        "rest invalidation rejects null instance");
    status = imu_vqf_invalidate_rest_evidence(&uninitialized);
    require_true(
        (status & IMU_VQF_STATUS_NOT_INITIALIZED) != 0u &&
            (uninitialized.sticky_status &
             IMU_VQF_STATUS_NOT_INITIALIZED) != 0u,
        "rest invalidation rejects and latches uninitialized instance");

    imu_vqf_default_params(&params);
    params.motion_bias_enabled = false;
    params.rest_min_time_s = 0.003f;
    (void)imu_vqf_init(&filter, &params, TEST_DT_S, TEST_DT_S);
    run_constant(&filter, quiet_gyro, accel, 4u);
    require_true(filter.rest_detected &&
                     filter.rest_time_s >= params.rest_min_time_s,
                 "rest invalidation setup qualifies rest");

    expected = filter;
    expected.rest_time_s = 0.0f;
    expected.rest_detected = false;
    expected.status =
        IMU_VQF_STATUS_CONFIGURED |
        IMU_VQF_STATUS_ORIENTATION_VALID |
        IMU_VQF_STATUS_YAW_RELATIVE;
    status = imu_vqf_invalidate_rest_evidence(&filter);
    require_true(
        (status & IMU_VQF_STATUS_FAULT_MASK) == 0u &&
            (status & IMU_VQF_STATUS_REST_DETECTED) == 0u &&
            memcmp(&filter, &expected, sizeof(filter)) == 0,
        "rest invalidation changes only dwell and detected state");

    covariance_before_recovery = covariance_trace(&filter);
    status = imu_vqf_update_gyro(
        &filter, quiet_gyro, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
                 "quiet recovery gyro accepted");
    status = imu_vqf_update_accel_reliable(
        &filter, accel, TEST_DT_S, 0.0f, true);
    require_true(
        (status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u &&
            (status & IMU_VQF_STATUS_REST_DETECTED) == 0u &&
            !filter.rest_detected &&
            fabsf(filter.rest_time_s - TEST_DT_S) < 1.0e-7f,
        "first accepted accel restarts dwell at its own dt");
    require_true(
        covariance_trace(&filter) >= covariance_before_recovery,
        "first recovery sample cannot bridge into rest-bias update");

    status = imu_vqf_update(
        &filter, quiet_gyro, accel, TEST_DT_S);
    require_true(
        (status & IMU_VQF_STATUS_REST_DETECTED) == 0u &&
            fabsf(filter.rest_time_s - 2.0f * TEST_DT_S) <
                1.0e-7f,
        "rest remains false before complete fresh dwell");
    covariance_before_rest_return = covariance_trace(&filter);
    status = imu_vqf_update(
        &filter, quiet_gyro, accel, TEST_DT_S);
    require_true(
        (status & IMU_VQF_STATUS_REST_DETECTED) != 0u &&
            filter.rest_detected &&
            fabsf(filter.rest_time_s - 3.0f * TEST_DT_S) <
                1.0e-7f,
        "rest returns only after complete accepted dwell");
    require_true(
        covariance_trace(&filter) < covariance_before_rest_return,
        "rest-bias learning resumes after fresh dwell");
}

static void test_external_gyro_bias_rebase_success(void)
{
    imu_vqf_t filter;
    imu_vqf_t before_rebase;
    const float gyro[3] = {0.01f, -0.005f, 0.002f};
    const float accel[3] = {
        0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2
    };
    const float residual_old[3] = {
        0.0078125f, -0.00390625f, 0.001953125f
    };
    const float old_external[3] = {
        0.015625f, -0.0078125f, 0.00390625f
    };
    const float new_external[3] = {
        0.01171875f, -0.01171875f, 0.001953125f
    };
    const float next_external[3] = {
        0.0078125f, -0.00390625f, 0.0f
    };
    const float expected_first[3] = {
        0.01171875f, 0.0f, 0.00390625f
    };
    const float expected_second[3] = {
        0.015625f, -0.0078125f, 0.005859375f
    };
    float total_before[3];
    float gyro_quat_before[4];
    float accel_quat_before[4];
    float last_accel_lp_before[3];
    double accel_lp_state_before[3 * 2];
    float rest_last_accel_lp_before[3];
    double rest_accel_lp_state_before[3 * 2];
    float last_accel_correction_before;
    uint32_t gyro_update_count_before;
    uint32_t accel_update_count_before;
    imu_vqf_diagnostics_t diagnostics;
    imu_vqf_status_t status;
    size_t i;

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    run_constant(&filter, gyro, accel, 2000u);
    require_true(filter.rest_detected,
                 "rebase setup establishes rest");
    memcpy(filter.gyro_bias_rad_s, residual_old,
           sizeof(residual_old));
    for (i = 0u; i < 9u; i++) {
        filter.bias_covariance[i] = (float)(i + 1u);
    }
    for (i = 0u;
         i < sizeof(filter.motion_bias_rotation_lp_state) /
                 sizeof(filter.motion_bias_rotation_lp_state[0]);
         i++) {
        filter.motion_bias_rotation_lp_state[i] =
            (double)(i + 1u);
    }
    for (i = 0u;
         i < sizeof(filter.motion_bias_lp_state) /
                 sizeof(filter.motion_bias_lp_state[0]);
         i++) {
        filter.motion_bias_lp_state[i] = (double)(i + 1u);
    }
    filter.rest_last_squared_deviation[0] = 1.0f;
    filter.rest_last_squared_deviation[1] = 2.0f;

    memcpy(gyro_quat_before, filter.gyro_quat,
           sizeof(gyro_quat_before));
    memcpy(accel_quat_before, filter.accel_quat,
           sizeof(accel_quat_before));
    memcpy(last_accel_lp_before, filter.last_accel_lp,
           sizeof(last_accel_lp_before));
    memcpy(accel_lp_state_before, filter.accel_lp_state,
           sizeof(accel_lp_state_before));
    memcpy(rest_last_accel_lp_before, filter.rest_last_accel_lp,
           sizeof(rest_last_accel_lp_before));
    memcpy(rest_accel_lp_state_before, filter.rest_accel_lp_state,
           sizeof(rest_accel_lp_state_before));
    last_accel_correction_before =
        filter.last_accel_correction_rate_rad_s;
    gyro_update_count_before = filter.gyro_update_count;
    accel_update_count_before = filter.accel_update_count;
    for (i = 0u; i < 3u; i++) {
        total_before[i] = residual_old[i] + old_external[i];
    }
    before_rebase = filter;

    status = imu_vqf_rebase_external_gyro_bias(
        &filter, old_external, new_external);
    require_true(
        (status & IMU_VQF_STATUS_GYRO_BIAS_REBASED) != 0u &&
            (status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
        "valid external gyro-bias transition accepted");
    require_true(
        (status & IMU_VQF_STATUS_ORIENTATION_VALID) != 0u &&
            (status & IMU_VQF_STATUS_REST_DETECTED) == 0u,
        "rebase preserves orientation validity and clears rest");
    require_rebase_success_changes_only_expected_state(
        &before_rebase, &filter,
        "rebase changes only bias-learning and rest evidence");
    require_true(
        memcmp(gyro_quat_before, filter.gyro_quat,
               sizeof(gyro_quat_before)) == 0 &&
            memcmp(accel_quat_before, filter.accel_quat,
                   sizeof(accel_quat_before)) == 0,
        "rebase preserves both quaternion states bit exactly");
    require_true(
        memcmp(last_accel_lp_before, filter.last_accel_lp,
               sizeof(last_accel_lp_before)) == 0 &&
            memcmp(accel_lp_state_before, filter.accel_lp_state,
                   sizeof(accel_lp_state_before)) == 0 &&
            memcmp(rest_last_accel_lp_before,
                   filter.rest_last_accel_lp,
                   sizeof(rest_last_accel_lp_before)) == 0 &&
            memcmp(rest_accel_lp_state_before,
                   filter.rest_accel_lp_state,
                   sizeof(rest_accel_lp_state_before)) == 0 &&
            filter.last_accel_correction_rate_rad_s ==
                last_accel_correction_before,
        "rebase preserves accelerometer filters and alignment");
    require_true(
        filter.gyro_update_count == gyro_update_count_before &&
            filter.accel_update_count == accel_update_count_before,
        "rebase does not fabricate sensor updates");

    for (i = 0u; i < 3u; i++) {
        require_true(filter.gyro_bias_rad_s[i] ==
                         expected_first[i],
                     "rebase residual follows exact transfer equation");
        require_true(
            filter.gyro_bias_rad_s[i] + new_external[i] ==
                total_before[i],
            "rebase preserves exact total gyro bias per axis");
    }
    for (i = 0u; i < 9u; i++) {
        const float expected_covariance =
            (i == 0u || i == 4u || i == 8u)
                ? filter.bias_p0
                : 0.0f;
        require_true(filter.bias_covariance[i] ==
                         expected_covariance,
                     "rebase restores conservative covariance");
    }
    require_all_nan(
        filter.motion_bias_rotation_lp_state, 9u * 2u,
        "rebase resets motion rotation filter");
    require_all_nan(
        filter.motion_bias_lp_state, 2u * 2u,
        "rebase resets motion bias filter");
    require_all_nan(
        filter.rest_gyro_lp_state, 3u * 2u,
        "rebase resets rest gyro filter");
    require_true(
        filter.rest_last_gyro_lp[0] == 0.0f &&
            filter.rest_last_gyro_lp[1] == 0.0f &&
            filter.rest_last_gyro_lp[2] == 0.0f &&
            filter.rest_last_squared_deviation[0] == 0.0f &&
            filter.rest_last_squared_deviation[1] == 0.0f &&
            filter.rest_time_s == 0.0f &&
            filter.rest_gyro_reprime_pending &&
            !filter.rest_detected,
        "rebase discards all prior rest evidence");
    require_true(filter.gyro_bias_rebase_count == 1u &&
                     filter.rejected_gyro_bias_rebase_count == 0u,
                 "successful rebase is counted");
    require_true(
        (filter.sticky_status &
         IMU_VQF_STATUS_GYRO_BIAS_REBASED) == 0u,
        "successful rebase is not a sticky fault");

    status = imu_vqf_rebase_external_gyro_bias(
        &filter, new_external, next_external);
    require_true(
        (status & IMU_VQF_STATUS_GYRO_BIAS_REBASED) != 0u,
        "repeated external gyro-bias transition accepted");
    for (i = 0u; i < 3u; i++) {
        require_true(filter.gyro_bias_rad_s[i] ==
                         expected_second[i] &&
                         filter.gyro_bias_rad_s[i] +
                                 next_external[i] ==
                             total_before[i],
                     "repeated rebase preserves total bias");
    }
    require_true(filter.gyro_bias_rebase_count == 2u,
                 "repeated transitions are counted");

    filter.gyro_bias_rebase_count = UINT32_MAX;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, next_external, next_external);
    require_true(
        (status & IMU_VQF_STATUS_GYRO_BIAS_REBASED) != 0u &&
            filter.gyro_bias_rebase_count == UINT32_MAX,
        "successful rebase count saturates");
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "rebase diagnostics available");
    require_true(
        diagnostics.gyro_bias_rebase_count == UINT32_MAX &&
            diagnostics.rejected_gyro_bias_rebase_count == 0u &&
            diagnostics.rest_gyro_reprime_pending,
        "rebase diagnostics expose saturating counters");
}

static void test_external_gyro_bias_rebase_reprime_order(void)
{
    imu_vqf_t filter;
    imu_vqf_t moving_filter;
    imu_vqf_params_t params;
    const float old_external[3] = {0.01f, 0.0f, 0.0f};
    const float new_external[3] = {0.0f, 0.0f, 0.0f};
    const float quiet_gyro_after_rebase[3] = {0.01f, 0.0f, 0.0f};
    const float moving_gyro[3] = {0.2f, 0.0f, 0.0f};
    const float invalid_gyro[3] = {NAN, 0.0f, 0.0f};
    const float accel[3] = {
        0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2
    };
    float bias_before[3];
    float covariance_before[9];
    float covariance_before_rest_update;
    imu_vqf_diagnostics_t diagnostics;
    imu_vqf_status_t status;

    imu_vqf_default_params(&params);
    params.motion_bias_enabled = false;
    params.rest_min_time_s = 0.0f;
    (void)imu_vqf_init(&filter, &params, TEST_DT_S, TEST_DT_S);

    status = imu_vqf_rebase_external_gyro_bias(
        &filter, old_external, new_external);
    require_true(
        (status & IMU_VQF_STATUS_GYRO_BIAS_REBASED) != 0u &&
            filter.rest_gyro_reprime_pending &&
            !filter.rest_detected,
        "rebase requires fresh gyro rest evidence");
    memcpy(bias_before, filter.gyro_bias_rad_s,
           sizeof(bias_before));
    memcpy(covariance_before, filter.bias_covariance,
           sizeof(covariance_before));

    status = imu_vqf_update_accel_reliable(
        &filter, accel, TEST_DT_S, 0.0f, true);
    require_true(
        (status & IMU_VQF_STATUS_REST_DETECTED) == 0u &&
            filter.rest_gyro_reprime_pending &&
            !filter.rest_detected,
        "accel-before-gyro cannot restore rest after rebase");
    require_true(
        memcmp(filter.gyro_bias_rad_s, bias_before,
               sizeof(bias_before)) == 0 &&
            memcmp(filter.bias_covariance, covariance_before,
                   sizeof(covariance_before)) == 0,
        "accel-before-gyro cannot update rebased bias");

    moving_filter = filter;
    status = imu_vqf_update_gyro(
        &moving_filter, moving_gyro, TEST_DT_S);
    require_true(
        (status & IMU_VQF_STATUS_GYRO_UPDATED) != 0u &&
            moving_filter.rest_gyro_reprime_pending &&
            !moving_filter.rest_detected,
        "accepted moving gyro cannot satisfy the post-rebase gate");

    status = imu_vqf_update_gyro(
        &filter, invalid_gyro, TEST_DT_S);
    require_true(
        (status & IMU_VQF_STATUS_GYRO_NONFINITE) != 0u &&
            filter.rest_gyro_reprime_pending,
        "rejected gyro cannot satisfy the post-rebase gate");

    status = imu_vqf_update_gyro(
        &filter, quiet_gyro_after_rebase, TEST_DT_S);
    require_true(
        (status & IMU_VQF_STATUS_GYRO_UPDATED) != 0u &&
            !filter.rest_gyro_reprime_pending &&
            !filter.rest_detected,
        "fresh quiet gyro satisfies the post-rebase gate");
    covariance_before_rest_update = covariance_trace(&filter);

    status = imu_vqf_update_accel_reliable(
        &filter, accel, TEST_DT_S, 0.0f, true);
    require_true(
        (status & IMU_VQF_STATUS_REST_DETECTED) != 0u &&
            filter.rest_detected,
        "rest may resume after fresh gyro evidence");
    require_true(
        covariance_trace(&filter) < covariance_before_rest_update,
        "rest bias learning resumes only after gyro reprime");
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics) &&
                     !diagnostics.rest_gyro_reprime_pending,
                 "diagnostics report completed gyro reprime");
}

static void test_external_gyro_bias_rebase_rejections(void)
{
    imu_vqf_t baseline;
    imu_vqf_t before;
    imu_vqf_t filter;
    imu_vqf_t uninitialized;
    const float zero[3] = {0.0f, 0.0f, 0.0f};
    float invalid[3] = {0.0f, 0.0f, 0.0f};
    float clip;
    imu_vqf_diagnostics_t diagnostics;
    imu_vqf_status_t status;

    memset(&uninitialized, 0, sizeof(uninitialized));
    require_true(
        imu_vqf_rebase_external_gyro_bias(NULL, zero, zero) ==
            IMU_VQF_STATUS_NULL_ARGUMENT,
        "rebase rejects null instance");
    status = imu_vqf_rebase_external_gyro_bias(
        &uninitialized, zero, zero);
    require_true(
        (status & IMU_VQF_STATUS_NOT_INITIALIZED) != 0u &&
            (uninitialized.sticky_status &
             IMU_VQF_STATUS_NOT_INITIALIZED) != 0u,
        "rebase rejects and latches uninitialized instance");

    (void)imu_vqf_init(&baseline, NULL, TEST_DT_S, TEST_DT_S);
    (void)imu_vqf_update(
        &baseline,
        (const float[3]){0.1f, -0.2f, 0.05f},
        (const float[3]){0.4f, -0.3f, IMU_VQF_GRAVITY_M_S2},
        TEST_DT_S);
    memset(baseline.gyro_bias_rad_s, 0,
           sizeof(baseline.gyro_bias_rad_s));
    imu_vqf_clear_sticky_status(&baseline);
    clip = baseline.params.bias_clip_deg_s *
           (3.14159265358979323846f / 180.0f);

    filter = baseline;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, NULL, zero);
    require_true(
        (status & IMU_VQF_STATUS_NULL_ARGUMENT) != 0u &&
            (status &
             IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects null old calibration");
    require_rebase_rejection_is_atomic(
        &before, &filter, "null old calibration is atomic");

    filter = baseline;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, zero, NULL);
    require_true(
        (status & IMU_VQF_STATUS_NULL_ARGUMENT) != 0u &&
            (status &
             IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects null new calibration");
    require_rebase_rejection_is_atomic(
        &before, &filter, "null new calibration is atomic");

    invalid[0] = NAN;
    filter = baseline;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, invalid, zero);
    require_true(
        (status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects nonfinite old calibration");
    require_rebase_rejection_is_atomic(
        &before, &filter, "nonfinite old calibration is atomic");

    invalid[0] = 0.0f;
    invalid[2] = INFINITY;
    filter = baseline;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, zero, invalid);
    require_true(
        (status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects nonfinite new calibration");
    require_rebase_rejection_is_atomic(
        &before, &filter, "nonfinite new calibration is atomic");

    invalid[2] = 0.0f;
    invalid[0] = -nextafterf(clip, INFINITY);
    filter = baseline;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, zero, invalid);
    require_true(
        (status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects positive residual above clip");
    require_rebase_rejection_is_atomic(
        &before, &filter, "positive out-of-range rebase is atomic");

    invalid[0] = 0.0f;
    invalid[2] = nextafterf(clip, INFINITY);
    filter = baseline;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, zero, invalid);
    require_true(
        (status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects negative residual above clip");
    require_rebase_rejection_is_atomic(
        &before, &filter, "negative out-of-range rebase is atomic");

    filter = baseline;
    filter.gyro_bias_rad_s[1] = NAN;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, zero, zero);
    require_true(
        (status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects nonfinite current residual");
    require_rebase_rejection_is_atomic(
        &before, &filter, "nonfinite residual rejection is atomic");

    filter = baseline;
    filter.gyro_bias_rad_s[1] = nextafterf(clip, INFINITY);
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, zero, zero);
    require_true(
        (status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects corrupt current residual outside clip");
    require_rebase_rejection_is_atomic(
        &before, &filter, "out-of-range prior rejection is atomic");

    filter = baseline;
    filter.params.bias_clip_deg_s = NAN;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, zero, zero);
    require_true(
        (status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects invalid instance clip");
    require_rebase_rejection_is_atomic(
        &before, &filter, "invalid clip rejection is atomic");

    filter = baseline;
    filter.bias_p0 = NAN;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, zero, zero);
    require_true(
        (status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rebase rejects invalid initial covariance");
    require_rebase_rejection_is_atomic(
        &before, &filter, "invalid covariance rejection is atomic");

    filter = baseline;
    filter.gyro_bias_rad_s[0] = clip;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, zero, zero);
    require_true(
        (status & IMU_VQF_STATUS_GYRO_BIAS_REBASED) != 0u &&
            filter.gyro_bias_rad_s[0] == clip,
        "rebase accepts residual exactly at clip");

    filter = baseline;
    invalid[0] = FLT_MAX;
    invalid[1] = -FLT_MAX;
    invalid[2] = FLT_MAX;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, invalid, invalid);
    require_true(
        (status & IMU_VQF_STATUS_GYRO_BIAS_REBASED) != 0u &&
            filter.gyro_bias_rad_s[0] == 0.0f &&
            filter.gyro_bias_rad_s[1] == 0.0f &&
            filter.gyro_bias_rad_s[2] == 0.0f,
        "double intermediates preserve finite cancelling calibration");

    filter = baseline;
    filter.rejected_gyro_bias_rebase_count = UINT32_MAX;
    invalid[0] = NAN;
    before = filter;
    status = imu_vqf_rebase_external_gyro_bias(
        &filter, invalid, zero);
    require_true(
        (status &
         IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "saturated rejection remains reported");
    require_rebase_rejection_is_atomic(
        &before, &filter, "rejected rebase counter saturates");
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "rejected rebase diagnostics available");
    require_true(
        diagnostics.rejected_gyro_bias_rebase_count ==
            UINT32_MAX &&
            (diagnostics.sticky_status &
             IMU_VQF_STATUS_BIAS_REBASE_REJECTED) != 0u,
        "rejected rebase count and sticky fault are diagnostic");
}

static void test_input_guards_and_diagnostics(void)
{
    imu_vqf_t filter;
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float bad_gyro[3] = {NAN, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2};
    const float bad_accel[3] = {0.0f, INFINITY, 0.0f};
    const float zero_accel[3] = {0.0f, 0.0f, 0.0f};
    float before[4];
    float after[4];
    imu_vqf_diagnostics_t diagnostics;
    imu_vqf_status_t status;

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    (void)imu_vqf_update(&filter, gyro, accel, TEST_DT_S);
    require_true(imu_vqf_get_quaternion(&filter, before),
                 "guard baseline quaternion");

    status = imu_vqf_update_gyro(&filter, bad_gyro, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_GYRO_NONFINITE) != 0u,
                 "NaN gyro rejected");
    status = imu_vqf_update_accel(&filter, bad_accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_ACCEL_NONFINITE) != 0u,
                 "infinite accel rejected");
    status = imu_vqf_update_gyro(&filter, gyro, 0.0f);
    require_true((status & IMU_VQF_STATUS_DT_INVALID) != 0u,
                 "zero dt rejected");
    status = imu_vqf_update_accel(&filter, accel, NAN);
    require_true((status & IMU_VQF_STATUS_DT_INVALID) != 0u,
                 "NaN dt rejected");
    status = imu_vqf_update(&filter, gyro, accel, 0.01f);
    require_true((status & IMU_VQF_STATUS_DT_INVALID) != 0u,
                 "out-of-window dt rejected");
    status = imu_vqf_update_accel(&filter, zero_accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_ACCEL_ZERO) != 0u,
                 "zero acceleration ignored");

    require_true(imu_vqf_get_quaternion(&filter, after),
                 "guard result quaternion");
    require_true(memcmp(before, after, sizeof(before)) == 0,
                 "rejected inputs do not change orientation");

    status = imu_vqf_update(&filter, gyro, accel, 1.1f * TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_DT_DEVIATION) != 0u,
                 "accepted timing deviation reported");
    require_true((status & IMU_VQF_STATUS_GYRO_UPDATED) != 0u,
                 "deviating gyro accepted");
    require_true((status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u,
                 "deviating accel accepted");

    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "guard diagnostics");
    require_true(diagnostics.rejected_gyro_count == 3u,
                 "rejected gyro count");
    require_true(diagnostics.rejected_accel_count == 4u,
                 "rejected accel count");
    require_true(diagnostics.invalid_dt_count == 3u,
                 "invalid dt count");
    require_true(
        (diagnostics.sticky_status &
         (IMU_VQF_STATUS_GYRO_NONFINITE |
          IMU_VQF_STATUS_ACCEL_NONFINITE |
          IMU_VQF_STATUS_DT_INVALID |
          IMU_VQF_STATUS_ACCEL_ZERO |
          IMU_VQF_STATUS_DT_DEVIATION)) != 0u,
        "faults and warnings latch");

    imu_vqf_clear_sticky_status(&filter);
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "cleared diagnostics");
    require_true(diagnostics.sticky_status == 0u,
                 "sticky diagnostics clear");
}

static void test_normalization_and_numeric_recovery(void)
{
    imu_vqf_t filter;
    const float accel[3] = {0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2};
    uint32_t i;
    imu_vqf_status_t status;
    imu_vqf_diagnostics_t diagnostics;

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    for (i = 0u; i < 100000u; i++) {
        const float phase = (float)i * 0.0001f;
        const float gyro[3] = {
            0.4f * sinf(phase),
            0.3f * cosf(phase * 0.7f),
            0.2f,
        };
        status = imu_vqf_update(&filter, gyro, accel, TEST_DT_S);
        require_true((status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
                     "long-run update remains finite");
    }
    require_quaternion_norm(&filter, 2.0e-6f,
                            "long-run quaternion normalized");

    filter.gyro_quat[0] = 0.0f;
    filter.gyro_quat[1] = 0.0f;
    filter.gyro_quat[2] = 0.0f;
    filter.gyro_quat[3] = 0.0f;
    status = imu_vqf_update_gyro(
        &filter, (const float[3]){0.1f, 0.0f, 0.0f}, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_NUMERIC_RECOVERY) != 0u,
                 "corrupt quaternion recovered");
    require_true(!imu_vqf_is_ready(&filter),
                 "recovery invalidates orientation until next accel");

    status = imu_vqf_update_accel(&filter, accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u,
                 "accel restores orientation validity");
    require_quaternion_norm(&filter, 2.0e-6f,
                            "recovered quaternion normalized");
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "recovery diagnostics");
    require_true(diagnostics.numeric_recovery_count == 1u,
                 "numeric recovery counted");
}

static void test_fault_injection_and_optional_paths(void)
{
    imu_vqf_t filter;
    imu_vqf_t uninitialized;
    imu_vqf_params_t params;
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2};
    const float inverted_accel[3] = {
        0.0f, 0.0f, -IMU_VQF_GRAVITY_M_S2
    };
    const float enormous[3] = {FLT_MAX, FLT_MAX, FLT_MAX};
    const float tiny_accel[3] = {1.0e-30f, 0.0f, 0.0f};
    float quaternion[4];
    float bias[3];
    float yaw;
    imu_vqf_diagnostics_t diagnostics;
    imu_vqf_status_t status;

    memset(&uninitialized, 0, sizeof(uninitialized));
    imu_vqf_default_params(NULL);
    require_true(
        imu_vqf_update_gyro(NULL, gyro, TEST_DT_S) ==
            IMU_VQF_STATUS_NULL_ARGUMENT,
        "null gyro instance rejected");
    require_true(
        imu_vqf_update_accel(NULL, accel, TEST_DT_S) ==
            IMU_VQF_STATUS_NULL_ARGUMENT,
        "null accel instance rejected");
    require_true(
        imu_vqf_update(NULL, gyro, accel, TEST_DT_S) ==
            IMU_VQF_STATUS_NULL_ARGUMENT,
        "null combined instance rejected");
    require_true(
        (imu_vqf_update_gyro(&uninitialized, gyro, TEST_DT_S) &
         IMU_VQF_STATUS_NOT_INITIALIZED) != 0u,
        "uninitialized gyro update rejected");
    memset(&uninitialized, 0, sizeof(uninitialized));
    require_true(
        (imu_vqf_update_accel(&uninitialized, accel, TEST_DT_S) &
         IMU_VQF_STATUS_NOT_INITIALIZED) != 0u,
        "uninitialized accel update rejected");
    memset(&uninitialized, 0, sizeof(uninitialized));
    require_true(
        (imu_vqf_update(&uninitialized, gyro, accel, TEST_DT_S) &
         IMU_VQF_STATUS_NOT_INITIALIZED) != 0u,
        "uninitialized combined update rejected");

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    require_true(
        (imu_vqf_update_gyro(&filter, NULL, TEST_DT_S) &
         IMU_VQF_STATUS_NULL_ARGUMENT) != 0u,
        "null gyro vector rejected");
    require_true(
        (imu_vqf_update_accel(&filter, NULL, TEST_DT_S) &
         IMU_VQF_STATUS_NULL_ARGUMENT) != 0u,
        "null accel vector rejected");
    status = imu_vqf_update(&filter, NULL, accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_NULL_ARGUMENT) != 0u &&
                     (status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u,
                 "combined update accepts valid accel with null gyro");
    status = imu_vqf_update(&filter, gyro, NULL, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_NULL_ARGUMENT) != 0u &&
                     (status & IMU_VQF_STATUS_GYRO_UPDATED) != 0u,
                 "combined update accepts valid gyro with null accel");
    status = imu_vqf_update(
        &filter, (const float[3]){NAN, 0.0f, 0.0f}, accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_GYRO_NONFINITE) != 0u &&
                     (status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u,
                 "combined update isolates invalid gyro");
    status = imu_vqf_update(
        &filter, gyro, (const float[3]){0.0f, NAN, 0.0f}, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_ACCEL_NONFINITE) != 0u &&
                     (status & IMU_VQF_STATUS_GYRO_UPDATED) != 0u,
                 "combined update isolates invalid accel");

    filter.rejected_gyro_count = UINT32_MAX;
    (void)imu_vqf_update_gyro(&filter, NULL, TEST_DT_S);
    require_true(filter.rejected_gyro_count == UINT32_MAX,
                 "diagnostic counter saturates");

    require_true(
        (imu_vqf_update_gyro(&filter, enormous, TEST_DT_S) &
         IMU_VQF_STATUS_GYRO_NONFINITE) != 0u,
        "finite gyro with unsafe norm rejected");
    require_true(
        (imu_vqf_update_accel(&filter, enormous, TEST_DT_S) &
         IMU_VQF_STATUS_ACCEL_NONFINITE) != 0u,
        "finite accel with unsafe norm rejected");

    (void)imu_vqf_reset(&filter);
    filter.gyro_quat[0] = 0.0f;
    filter.gyro_quat[1] = 0.0f;
    filter.gyro_quat[2] = 0.0f;
    filter.gyro_quat[3] = 0.0f;
    status = imu_vqf_update_gyro(&filter, enormous, TEST_DT_S);
    require_true(
        (status & (IMU_VQF_STATUS_NUMERIC_RECOVERY |
                   IMU_VQF_STATUS_GYRO_NONFINITE)) ==
            (IMU_VQF_STATUS_NUMERIC_RECOVERY |
             IMU_VQF_STATUS_GYRO_NONFINITE),
        "gyro rejection retains same-update numeric recovery");
    require_true((status & IMU_VQF_STATUS_GYRO_UPDATED) == 0u,
                 "recovered rejected gyro is not counted as an update");
    require_true(!imu_vqf_is_ready(&filter),
                 "recovered rejected gyro invalidates orientation");
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "compound gyro recovery diagnostics");
    require_true(
        diagnostics.numeric_recovery_count == 1u &&
            diagnostics.rejected_gyro_count == 1u &&
            (diagnostics.sticky_status &
             (IMU_VQF_STATUS_NUMERIC_RECOVERY |
              IMU_VQF_STATUS_GYRO_NONFINITE)) ==
                (IMU_VQF_STATUS_NUMERIC_RECOVERY |
                 IMU_VQF_STATUS_GYRO_NONFINITE),
        "compound gyro recovery counters and sticky status");

    (void)imu_vqf_reset(&filter);
    filter.accel_quat[0] = 0.0f;
    filter.accel_quat[1] = 0.0f;
    filter.accel_quat[2] = 0.0f;
    filter.accel_quat[3] = 0.0f;
    status = imu_vqf_update_accel(&filter, enormous, TEST_DT_S);
    require_true(
        (status & (IMU_VQF_STATUS_NUMERIC_RECOVERY |
                   IMU_VQF_STATUS_ACCEL_NONFINITE)) ==
            (IMU_VQF_STATUS_NUMERIC_RECOVERY |
             IMU_VQF_STATUS_ACCEL_NONFINITE),
        "accel rejection retains same-update numeric recovery");
    require_true((status & IMU_VQF_STATUS_ACCEL_UPDATED) == 0u,
                 "recovered rejected accel is not counted as an update");
    require_true(!imu_vqf_is_ready(&filter),
                 "recovered rejected accel invalidates orientation");
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "compound accel recovery diagnostics");
    require_true(
        diagnostics.numeric_recovery_count == 1u &&
            diagnostics.rejected_accel_count == 1u &&
            (diagnostics.sticky_status &
             (IMU_VQF_STATUS_NUMERIC_RECOVERY |
              IMU_VQF_STATUS_ACCEL_NONFINITE)) ==
                (IMU_VQF_STATUS_NUMERIC_RECOVERY |
                 IMU_VQF_STATUS_ACCEL_NONFINITE),
        "compound accel recovery counters and sticky status");

    (void)imu_vqf_reset(&filter);
    filter.gyro_quat[0] = 0.0f;
    filter.gyro_quat[1] = 0.0f;
    filter.gyro_quat[2] = 0.0f;
    filter.gyro_quat[3] = 0.0f;
    status = imu_vqf_update_accel(
        &filter, (const float[3]){0.0f, 0.0f, 0.0f}, TEST_DT_S);
    require_true(
        (status & (IMU_VQF_STATUS_NUMERIC_RECOVERY |
                   IMU_VQF_STATUS_ACCEL_ZERO)) ==
            (IMU_VQF_STATUS_NUMERIC_RECOVERY |
             IMU_VQF_STATUS_ACCEL_ZERO),
        "zero-accel rejection retains same-update numeric recovery");

    (void)imu_vqf_reset(&filter);
    status = imu_vqf_update_accel(&filter, tiny_accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_ACCEL_NONFINITE) != 0u,
                 "non-normalizable acceleration rejected");

    (void)imu_vqf_reset(&filter);
    status = imu_vqf_update_accel(&filter, inverted_accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u,
                 "antipodal acceleration update accepted");
    require_quaternion_norm(&filter, 2.0e-6f,
                            "antipodal correction normalized");

    (void)imu_vqf_reset(&filter);
    (void)imu_vqf_update_accel(&filter, accel, TEST_DT_S);
    filter.accel_quat[0] = 0.0f;
    filter.accel_quat[1] = 0.0f;
    filter.accel_quat[2] = 0.0f;
    filter.accel_quat[3] = 0.0f;
    status = imu_vqf_update_accel(&filter, accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_NUMERIC_RECOVERY) != 0u,
                 "corrupt accel quaternion recovered");

    (void)imu_vqf_reset(&filter);
    filter.gyro_quat[0] = INFINITY;
    status = imu_vqf_update_gyro(&filter, gyro, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_NUMERIC_RECOVERY) != 0u &&
                     (status & IMU_VQF_STATUS_GYRO_UPDATED) != 0u,
                 "nonfinite quaternion recovered");

    filter.gyro_bias_rad_s[0] = NAN;
    status = imu_vqf_update_gyro(&filter, gyro, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_NUMERIC_RECOVERY) != 0u,
                 "nonfinite bias state recovered");
    require_true(imu_vqf_get_gyro_bias(&filter, bias, NULL),
                 "recovered bias available");
    require_near(bias[0], 0.0f, 0.0f, "recovered bias reset");

    (void)imu_vqf_reset(&filter);
    (void)imu_vqf_update_accel(&filter, accel, TEST_DT_S);
    filter.accel_quat[0] = 0.0f;
    filter.accel_quat[1] = 0.0f;
    filter.accel_quat[2] = 0.0f;
    filter.accel_quat[3] = 0.0f;
    status = imu_vqf_update_gyro(&filter, gyro, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_NUMERIC_RECOVERY) != 0u,
                 "gyro path detects corrupt accel quaternion");

    (void)imu_vqf_reset(&filter);
    (void)imu_vqf_update_accel(&filter, accel, TEST_DT_S);
    filter.gyro_quat[0] = 0.0f;
    filter.gyro_quat[1] = 0.0f;
    filter.gyro_quat[2] = 0.0f;
    filter.gyro_quat[3] = 0.0f;
    status = imu_vqf_update_accel(&filter, accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_NUMERIC_RECOVERY) != 0u,
                 "accel path detects corrupt gyro quaternion");

    (void)imu_vqf_reset(&filter);
    (void)imu_vqf_update_accel(&filter, accel, TEST_DT_S);
    filter.gyro_bias_rad_s[0] = NAN;
    status = imu_vqf_update_accel(&filter, accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_NUMERIC_RECOVERY) != 0u,
                 "accel bias update repairs nonfinite prior state");

    (void)imu_vqf_init(&filter, NULL, 1.0f, 1.0f);
    status = imu_vqf_update_gyro(
        &filter, (const float[3]){FLT_MAX, 0.0f, 0.0f}, 4.0f);
    require_true((status & IMU_VQF_STATUS_GYRO_NONFINITE) != 0u,
                 "finite gyro producing nonfinite step angle rejected");

    imu_vqf_default_params(&params);
    params.motion_bias_enabled = false;
    params.rest_bias_enabled = false;
    params.tau_acc_s = 0.0001f;
    (void)imu_vqf_init(&filter, &params, TEST_DT_S, TEST_DT_S);
    status = imu_vqf_update(&filter, gyro, accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
                 "bias-disabled passthrough-filter path");

    imu_vqf_default_params(&params);
    params.motion_bias_enabled = false;
    params.rest_bias_enabled = true;
    (void)imu_vqf_init(&filter, &params, TEST_DT_S, TEST_DT_S);
    status = imu_vqf_update(&filter, gyro, accel, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_FAULT_MASK) == 0u,
                 "rest-only estimator before rest detection");

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    memset(filter.bias_covariance, 0, sizeof(filter.bias_covariance));
    filter.bias_motion_w = 0.0f;
    filter.bias_vertical_w = 0.0f;
    status = imu_vqf_update(&filter, gyro, accel, TEST_DT_S);
    require_true(
        (status & IMU_VQF_STATUS_COVARIANCE_SINGULAR) != 0u,
        "singular covariance update skipped");
    require_true(imu_vqf_get_diagnostics(&filter, &diagnostics),
                 "singular covariance diagnostics");
    require_true(diagnostics.covariance_singular_count == 1u,
                 "singular covariance counted");

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    {
        size_t i;

        for (i = 0u; i < 9u; i++) {
            filter.bias_covariance[i] = FLT_MAX;
        }
    }
    status = imu_vqf_update(&filter, gyro, accel, TEST_DT_S);
    require_true(
        (status & IMU_VQF_STATUS_COVARIANCE_SINGULAR) != 0u,
        "nonfinite covariance determinant rejected");

    imu_vqf_default_params(&params);
    params.bias_sigma_motion_deg_s = 1.0e20f;
    status = imu_vqf_init(&filter, &params, TEST_DT_S, TEST_DT_S);
    require_true((status & IMU_VQF_STATUS_CONFIG_INVALID) != 0u,
                 "overflowing derived coefficient rejected");
    require_true(
        imu_vqf_reset(NULL) == IMU_VQF_STATUS_NULL_ARGUMENT,
        "null reset rejected");

    (void)imu_vqf_init(&filter, NULL, TEST_DT_S, TEST_DT_S);
    require_true(!imu_vqf_get_quaternion(&filter, NULL),
                 "null quaternion output rejected");
    require_true(!imu_vqf_get_gyro_propagated_quaternion(&filter, NULL),
                 "null gyro quaternion output rejected");
    require_true(!imu_vqf_get_relative_yaw(&filter, &yaw),
                 "yaw rejected before orientation");
    require_true(!imu_vqf_get_relative_yaw(&filter, NULL),
                 "null yaw output rejected");
    require_true(!imu_vqf_get_gyro_bias(&filter, NULL, NULL),
                 "null bias output rejected");
    require_true(!imu_vqf_get_diagnostics(&filter, NULL),
                 "null diagnostics output rejected");
    require_true(imu_vqf_get_status(NULL) ==
                     IMU_VQF_STATUS_NOT_INITIALIZED,
                 "null status getter rejected");
    require_true(imu_vqf_get_status(&filter) == filter.status,
                 "constant-time status getter matches state");
    require_true(imu_vqf_get_gyro_bias(&filter, bias, NULL),
                 "optional sigma output accepted");
    require_true(!imu_vqf_get_diagnostics(&uninitialized, &diagnostics),
                 "uninitialized diagnostics rejected");
    require_true(imu_vqf_get_status(&uninitialized) ==
                     IMU_VQF_STATUS_NOT_INITIALIZED,
                 "uninitialized status getter rejected");
    require_true(!imu_vqf_get_gyro_bias(&uninitialized, bias, NULL),
                 "uninitialized bias getter rejected");
    require_true(!imu_vqf_get_quaternion(&uninitialized, quaternion),
                 "uninitialized quaternion getter rejected");
    require_true(
        !imu_vqf_get_gyro_propagated_quaternion(
            &uninitialized, quaternion),
        "uninitialized gyro quaternion getter rejected");
}

int main(void)
{
    test_configuration_and_reset();
    test_configuration_boundaries();
    test_fixed_default_1khz_init();
    test_timing_and_api_boundaries();
    test_stationary_golden();
    test_tilt_golden();
    test_constant_yaw_golden();
    test_moving_acceleration_golden();
    test_stationary_bias_golden();
    test_official_nominal_trace();
    test_split_and_combined_equivalence();
    test_reliable_accel_weight_one_parity();
    test_reliable_accel_zero_advances_observations();
    test_fractional_correction_near_level();
    test_reliable_accel_fractional_correction();
    test_reliable_accel_motion_bias_information();
    test_reliable_accel_rest_eligibility();
    test_reliable_accel_input_guards();
    test_rest_evidence_invalidation();
    test_external_gyro_bias_rebase_success();
    test_external_gyro_bias_rebase_reprime_order();
    test_external_gyro_bias_rebase_rejections();
    test_input_guards_and_diagnostics();
    test_normalization_and_numeric_recovery();
    test_fault_injection_and_optional_paths();

    (void)printf("imu_vqf: all tests passed\n");
    return EXIT_SUCCESS;
}
