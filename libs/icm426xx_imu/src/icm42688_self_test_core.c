/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm42688_self_test_core.h"

#include <limits.h>
#include <math.h>
#include <string.h>

#define AXIS_MASK UINT8_C(0x07)
#define OTP_FACTOR_Q47 (UINT64_C(1) << 47)
#define OTP_FACTOR_ROUND (UINT64_C(1) << 46)
#define OTP_BASE_LSB 2620u
#define GYRO_FALLBACK_RESPONSE_LSB 7860u
#define GYRO_FALLBACK_BIAS_LSB 2620u
#define ACCEL_FALLBACK_RESPONSE_MIN_LSB 819u
#define ACCEL_FALLBACK_RESPONSE_MAX_LSB 19660u

static bool capture_id_valid(icm42688_self_test_capture_id_t capture)
{
    return (unsigned int)capture <
           (unsigned int)ICM42688_SELF_TEST_CAPTURE_COUNT;
}

static bool add_overflows_i64(int64_t left, int64_t right)
{
    return (right > 0 && left > INT64_MAX - right) ||
           (right < 0 && left < INT64_MIN - right);
}

static bool checked_add_u64(uint64_t left, uint64_t right, uint64_t *result)
{
    if (result == NULL || left > UINT64_MAX - right) {
        return false;
    }
    *result = left + right;
    return true;
}

static bool checked_multiply_u64(uint64_t left, uint64_t right,
                                 uint64_t *result)
{
    if (result == NULL || (right != 0u && left > UINT64_MAX / right)) {
        return false;
    }
    *result = left * right;
    return true;
}

/* The unsigned distance of two signed values, without signed overflow. */
static uint64_t i64_distance(int64_t left, int64_t right)
{
    const uint64_t left_ordered =
        ((uint64_t)left) ^ (UINT64_C(1) << 63);
    const uint64_t right_ordered =
        ((uint64_t)right) ^ (UINT64_C(1) << 63);

    return left_ordered >= right_ordered ?
               left_ordered - right_ordered :
               right_ordered - left_ordered;
}

static uint64_t i64_magnitude(int64_t value)
{
    return value < 0 ? UINT64_C(0) - (uint64_t)value : (uint64_t)value;
}

static bool all_codes_present(const uint8_t codes[ICM42688_SELF_TEST_AXIS_COUNT])
{
    for (uint8_t axis = 0u; axis < ICM42688_SELF_TEST_AXIS_COUNT; ++axis) {
        if (codes[axis] == 0u) {
            return false;
        }
    }
    return true;
}

/*
 * Checks 0.5 < response / nominal < 1.5 using exact cross multiplication.
 * A response whose doubling cannot be represented is necessarily above the
 * bounded ICM-42688 limit and therefore fails closed.
 */
static bool response_within_otp_limits(uint64_t response_sum,
                                       uint32_t otp_lsb)
{
    uint64_t nominal_sum;
    uint64_t doubled_response;
    uint64_t tripled_nominal;

    if (!checked_multiply_u64(
            ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE, otp_lsb, &nominal_sum) ||
        !checked_multiply_u64(response_sum, 2u, &doubled_response) ||
        !checked_multiply_u64(nominal_sum, 3u, &tripled_nominal)) {
        return false;
    }
    return doubled_response > nominal_sum &&
           doubled_response < tripled_nominal;
}

static bool capture_valid(const icm42688_self_test_capture_t *capture,
                          icm42688_self_test_result_code_t *code)
{
    if (capture->overflow) {
        *code = ICM42688_SELF_TEST_RESULT_OVERFLOW;
        return false;
    }
    if (capture->invalid_sample) {
        *code = ICM42688_SELF_TEST_RESULT_INVALID_SAMPLE;
        return false;
    }
    if (capture->sample_count != ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE) {
        *code = ICM42688_SELF_TEST_RESULT_INCOMPLETE;
        return false;
    }
    return true;
}

void icm42688_self_test_core_init(icm42688_self_test_core_t *core)
{
    if (core != NULL) {
        memset(core, 0, sizeof(*core));
    }
}

bool icm42688_self_test_capture_add_i64(
    icm42688_self_test_core_t *core,
    icm42688_self_test_capture_id_t capture_id,
    const int64_t sample[ICM42688_SELF_TEST_AXIS_COUNT])
{
    icm42688_self_test_capture_t *capture;

    if (core == NULL || sample == NULL || !capture_id_valid(capture_id)) {
        return false;
    }
    capture = &core->capture[capture_id];
    if (capture->sample_count >= ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE) {
        capture->overflow = true;
        return false;
    }
    for (uint8_t axis = 0u; axis < ICM42688_SELF_TEST_AXIS_COUNT; ++axis) {
        if (add_overflows_i64(capture->sum[axis], sample[axis])) {
            capture->overflow = true;
            return false;
        }
    }
    for (uint8_t axis = 0u; axis < ICM42688_SELF_TEST_AXIS_COUNT; ++axis) {
        capture->sum[axis] += sample[axis];
    }
    ++capture->sample_count;
    return true;
}

bool icm42688_self_test_capture_add_f64(
    icm42688_self_test_core_t *core,
    icm42688_self_test_capture_id_t capture_id,
    const double sample[ICM42688_SELF_TEST_AXIS_COUNT])
{
    int64_t integer_sample[ICM42688_SELF_TEST_AXIS_COUNT];
    icm42688_self_test_capture_t *capture;

    if (core == NULL || sample == NULL || !capture_id_valid(capture_id)) {
        return false;
    }
    capture = &core->capture[capture_id];
    for (uint8_t axis = 0u; axis < ICM42688_SELF_TEST_AXIS_COUNT; ++axis) {
        if (!isfinite(sample[axis]) || trunc(sample[axis]) != sample[axis] ||
            sample[axis] < -0x1p63 || sample[axis] >= 0x1p63) {
            capture->invalid_sample = true;
            return false;
        }
        integer_sample[axis] = (int64_t)sample[axis];
    }
    return icm42688_self_test_capture_add_i64(core, capture_id,
                                               integer_sample);
}

bool icm42688_self_test_otp_lsb(uint8_t code, uint32_t *otp_lsb)
{
    uint64_t factor = OTP_FACTOR_Q47;
    uint64_t product;
    uint64_t scaled;

    if (code == 0u || otp_lsb == NULL) {
        return false;
    }
    for (uint16_t exponent = 1u; exponent < (uint16_t)code; ++exponent) {
        if (!checked_multiply_u64(factor, 101u, &product) ||
            !checked_add_u64(product, 50u, &product)) {
            return false;
        }
        factor = product / 100u;
    }
    if (!checked_multiply_u64(OTP_BASE_LSB, factor, &scaled) ||
        !checked_add_u64(scaled, OTP_FACTOR_ROUND, &scaled)) {
        return false;
    }
    scaled >>= 47;
    if (scaled > UINT32_MAX) {
        return false;
    }
    *otp_lsb = (uint32_t)scaled;
    return true;
}

bool icm42688_self_test_evaluate(
    const icm42688_self_test_core_t *core,
    const icm42688_self_test_otp_codes_t *otp_codes,
    icm42688_self_test_report_t *report)
{
    bool gyro_otp;
    bool accel_otp;
    uint64_t gyro_fallback_response_sum;
    uint64_t gyro_fallback_bias_sum;
    uint64_t accel_fallback_response_min_sum;
    uint64_t accel_fallback_response_max_sum;

    if (report == NULL) {
        return false;
    }
    memset(report, 0, sizeof(*report));
    report->code = ICM42688_SELF_TEST_RESULT_NULL;
    if (core == NULL || otp_codes == NULL) {
        return false;
    }
    for (uint8_t capture = 0u; capture < ICM42688_SELF_TEST_CAPTURE_COUNT;
         ++capture) {
        if (!capture_valid(&core->capture[capture], &report->code)) {
            return false;
        }
    }

    gyro_otp = all_codes_present(otp_codes->gyro);
    accel_otp = all_codes_present(otp_codes->accel);
    report->gyro_used_otp = gyro_otp;
    report->accel_used_otp = accel_otp;
    if (!checked_multiply_u64(
            GYRO_FALLBACK_RESPONSE_LSB,
            ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE,
            &gyro_fallback_response_sum) ||
        !checked_multiply_u64(
            GYRO_FALLBACK_BIAS_LSB,
            ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE,
            &gyro_fallback_bias_sum) ||
        !checked_multiply_u64(
            ACCEL_FALLBACK_RESPONSE_MIN_LSB,
            ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE,
            &accel_fallback_response_min_sum) ||
        !checked_multiply_u64(
            ACCEL_FALLBACK_RESPONSE_MAX_LSB,
            ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE,
            &accel_fallback_response_max_sum)) {
        report->code = ICM42688_SELF_TEST_RESULT_OVERFLOW;
        return false;
    }

    for (uint8_t axis = 0u; axis < ICM42688_SELF_TEST_AXIS_COUNT; ++axis) {
        const uint64_t gyro_response = i64_distance(
            core->capture[ICM42688_SELF_TEST_GYRO_ON].sum[axis],
            core->capture[ICM42688_SELF_TEST_GYRO_OFF].sum[axis]);
        const uint64_t accel_response = i64_distance(
            core->capture[ICM42688_SELF_TEST_ACCEL_ON].sum[axis],
            core->capture[ICM42688_SELF_TEST_ACCEL_OFF].sum[axis]);
        bool gyro_pass;
        bool accel_pass;

        report->gyro_response_sum_lsb[axis] = gyro_response;
        report->accel_response_sum_lsb[axis] = accel_response;
        if (gyro_otp) {
            if (!icm42688_self_test_otp_lsb(
                    otp_codes->gyro[axis],
                    &report->gyro_otp_lsb[axis])) {
                report->code = ICM42688_SELF_TEST_RESULT_OVERFLOW;
                return false;
            }
            gyro_pass = response_within_otp_limits(
                gyro_response, report->gyro_otp_lsb[axis]);
        } else {
            gyro_pass =
                gyro_response >= gyro_fallback_response_sum &&
                i64_magnitude(
                    core->capture[ICM42688_SELF_TEST_GYRO_OFF].sum[axis]) <=
                    gyro_fallback_bias_sum;
        }
        if (accel_otp) {
            if (!icm42688_self_test_otp_lsb(
                    otp_codes->accel[axis],
                    &report->accel_otp_lsb[axis])) {
                report->code = ICM42688_SELF_TEST_RESULT_OVERFLOW;
                return false;
            }
            accel_pass = response_within_otp_limits(
                accel_response, report->accel_otp_lsb[axis]);
        } else {
            accel_pass =
                accel_response >= accel_fallback_response_min_sum &&
                accel_response <= accel_fallback_response_max_sum;
        }
        if (gyro_pass) {
            report->gyro_axis_pass_mask |= (uint8_t)(UINT8_C(1) << axis);
        }
        if (accel_pass) {
            report->accel_axis_pass_mask |= (uint8_t)(UINT8_C(1) << axis);
        }
    }
    report->passed = report->gyro_axis_pass_mask == AXIS_MASK &&
                     report->accel_axis_pass_mask == AXIS_MASK;
    report->code = report->passed ?
                       ICM42688_SELF_TEST_RESULT_PASS :
                       ICM42688_SELF_TEST_RESULT_LIMIT_FAILURE;
    return report->passed;
}
