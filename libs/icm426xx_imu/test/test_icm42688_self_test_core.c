/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm42688_self_test_core.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void require_true(bool condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static void add_constant_capture(icm42688_self_test_core_t *core,
                                 icm42688_self_test_capture_id_t capture,
                                 int64_t value,
                                 uint16_t samples)
{
    const int64_t sample[ICM42688_SELF_TEST_AXIS_COUNT] = {
        value, value, value};

    for (uint16_t index = 0u; index < samples; ++index) {
        require_true(icm42688_self_test_capture_add_i64(core, capture, sample),
                     "capture sample accepted");
    }
}

static void make_captures(icm42688_self_test_core_t *core,
                          int64_t gyro_off,
                          int64_t gyro_on,
                          int64_t accel_off,
                          int64_t accel_on)
{
    icm42688_self_test_core_init(core);
    add_constant_capture(core, ICM42688_SELF_TEST_GYRO_OFF, gyro_off,
                         ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE);
    add_constant_capture(core, ICM42688_SELF_TEST_GYRO_ON, gyro_on,
                         ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE);
    add_constant_capture(core, ICM42688_SELF_TEST_ACCEL_OFF, accel_off,
                         ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE);
    add_constant_capture(core, ICM42688_SELF_TEST_ACCEL_ON, accel_on,
                         ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE);
}

static icm42688_self_test_otp_codes_t all_codes(uint8_t code)
{
    icm42688_self_test_otp_codes_t codes;

    memset(&codes, code, sizeof(codes));
    return codes;
}

static void test_otp_formula(void)
{
    /*
     * Independently generated with 80-digit decimal arithmetic as
     * round-half-up(2620 * (101 / 100)^(code - 1)).
     */
    static const struct {
        uint8_t code;
        uint32_t expected_lsb;
    } vectors[] = {
        {1u, 2620u},
        {2u, 2646u},
        {3u, 2673u},
        {100u, 7016u},
        {200u, 18978u},
        {255u, 32804u},
    };
    uint32_t otp = 0u;

    for (size_t index = 0u; index < sizeof(vectors) / sizeof(vectors[0]);
         ++index) {
        require_true(
            icm42688_self_test_otp_lsb(vectors[index].code, &otp) &&
                otp == vectors[index].expected_lsb,
            "OTP high-precision reference vector");
    }
    require_true(!icm42688_self_test_otp_lsb(0u, &otp),
                 "zero OTP rejected");
    require_true(!icm42688_self_test_otp_lsb(1u, NULL),
                 "null OTP output rejected");
}

static void test_otp_pass_and_strict_boundaries(void)
{
    icm42688_self_test_core_t core;
    icm42688_self_test_report_t report;
    icm42688_self_test_otp_codes_t codes = all_codes(1u);

    make_captures(&core, 0, 2620, 0, 2620);
    require_true(icm42688_self_test_evaluate(&core, &codes, &report),
                 "nominal OTP self-test passes");
    require_true(report.gyro_used_otp && report.accel_used_otp,
                 "OTP path selected");
    require_true(report.gyro_axis_pass_mask == 0x07u &&
                     report.accel_axis_pass_mask == 0x07u,
                 "all OTP axes pass");

    make_captures(&core, 4000, 1380, 4000, 1380);
    require_true(icm42688_self_test_evaluate(&core, &codes, &report),
                 "response uses absolute on-off difference");
    core.capture[ICM42688_SELF_TEST_ACCEL_ON].sum[2] = 0;
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report) &&
                     report.accel_axis_pass_mask == 0x03u &&
                     report.code ==
                         ICM42688_SELF_TEST_RESULT_LIMIT_FAILURE,
                 "every axis must pass");

    make_captures(&core, 0, 1310, 0, 2620);
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report) &&
                     report.code ==
                         ICM42688_SELF_TEST_RESULT_LIMIT_FAILURE,
                 "OTP lower boundary is strict");
    make_captures(&core, 0, 1311, 0, 2620);
    require_true(icm42688_self_test_evaluate(&core, &codes, &report),
                 "OTP response just above lower boundary passes");
    make_captures(&core, 0, 3930, 0, 2620);
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report) &&
                     report.code ==
                         ICM42688_SELF_TEST_RESULT_LIMIT_FAILURE,
                 "OTP upper boundary is strict");
    make_captures(&core, 0, 3929, 0, 2620);
    require_true(icm42688_self_test_evaluate(&core, &codes, &report),
                 "OTP response just below upper boundary passes");
}

static void test_otp_codes_are_per_axis(void)
{
    icm42688_self_test_core_t core;
    icm42688_self_test_report_t report;
    icm42688_self_test_otp_codes_t codes = {
        .gyro = {1u, 2u, 3u}, .accel = {1u, 2u, 3u}};
    const int64_t gyro_on[3] = {2620, 2646, 2673};
    const int64_t accel_on[3] = {2620, 2646, 2673};
    const int64_t zero[3] = {0, 0, 0};

    icm42688_self_test_core_init(&core);
    for (uint16_t index = 0u; index < ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE;
         ++index) {
        require_true(icm42688_self_test_capture_add_i64(
                         &core, ICM42688_SELF_TEST_GYRO_OFF, zero),
                     "gyro off sample");
        require_true(icm42688_self_test_capture_add_i64(
                         &core, ICM42688_SELF_TEST_GYRO_ON, gyro_on),
                     "gyro on sample");
        require_true(icm42688_self_test_capture_add_i64(
                         &core, ICM42688_SELF_TEST_ACCEL_OFF, zero),
                     "accel off sample");
        require_true(icm42688_self_test_capture_add_i64(
                         &core, ICM42688_SELF_TEST_ACCEL_ON, accel_on),
                     "accel on sample");
    }
    require_true(icm42688_self_test_evaluate(&core, &codes, &report),
                 "different nonzero OTP codes pass per axis");
    require_true(report.gyro_otp_lsb[0] == 2620u &&
                     report.gyro_otp_lsb[1] == 2646u &&
                     report.gyro_otp_lsb[2] == 2673u,
                 "per-axis OTP report");
}

static void test_sensor_wide_zero_code_fallback(void)
{
    icm42688_self_test_core_t core;
    icm42688_self_test_report_t report;
    icm42688_self_test_otp_codes_t codes = all_codes(1u);

    codes.gyro[1] = 0u;
    codes.accel[2] = 0u;
    make_captures(&core, 2620, 10480, 0, 819);
    require_true(icm42688_self_test_evaluate(&core, &codes, &report),
                 "zero code fallback boundaries pass");
    require_true(!report.gyro_used_otp && !report.accel_used_otp,
                 "one zero selects fallback for its whole sensor");

    make_captures(&core, 2620, 10479, 0, 819);
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report),
                 "gyro fallback response below minimum fails");
    make_captures(&core, 2621, 10481, 0, 819);
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report),
                 "gyro fallback off-bias above maximum fails");
    make_captures(&core, 2620, 10480, 0, 818);
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report),
                 "accel fallback response below minimum fails");
    make_captures(&core, 2620, 10480, 0, 19661);
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report),
                 "accel fallback response above maximum fails");
    make_captures(&core, 2620, 10480, 0, 19660);
    require_true(icm42688_self_test_evaluate(&core, &codes, &report),
                 "accel fallback upper boundary passes");
}

static void test_invalid_capture_states(void)
{
    icm42688_self_test_core_t core;
    icm42688_self_test_report_t report;
    const icm42688_self_test_otp_codes_t codes = all_codes(1u);
    const double nonfinite[3] = {NAN, 0.0, 0.0};
    const double minimum_i64[3] = {-0x1p63, 0.0, 0.0};
    const double above_i64[3] = {0x1p63, 0.0, 0.0};
    const int64_t one[3] = {1, 1, 1};
    const int64_t huge[3] = {INT64_MAX, INT64_MAX, INT64_MAX};
    const int64_t minimum[3] = {INT64_MIN, INT64_MIN, INT64_MIN};
    const int64_t negative_one[3] = {-1, -1, -1};

    icm42688_self_test_core_init(&core);
    add_constant_capture(&core, ICM42688_SELF_TEST_GYRO_OFF, 0,
                         ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE - 1u);
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report) &&
                     report.code == ICM42688_SELF_TEST_RESULT_INCOMPLETE,
                 "partial captures fail");

    make_captures(&core, 0, 2620, 0, 2620);
    require_true(!icm42688_self_test_capture_add_i64(
                     &core, ICM42688_SELF_TEST_GYRO_OFF, one),
                 "201st sample rejected");
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report) &&
                     report.code == ICM42688_SELF_TEST_RESULT_OVERFLOW,
                 "over-count fails self-test");

    make_captures(&core, 0, 2620, 0, 2620);
    require_true(!icm42688_self_test_capture_add_f64(
                     &core, ICM42688_SELF_TEST_ACCEL_OFF, nonfinite),
                 "non-finite sample rejected");
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report) &&
                     report.code == ICM42688_SELF_TEST_RESULT_INVALID_SAMPLE,
                 "non-finite capture fails self-test");

    icm42688_self_test_core_init(&core);
    require_true(icm42688_self_test_capture_add_f64(
                     &core, ICM42688_SELF_TEST_GYRO_OFF, minimum_i64),
                 "exact floating-point int64 minimum accepted");
    require_true(!icm42688_self_test_capture_add_f64(
                     &core, ICM42688_SELF_TEST_GYRO_OFF, above_i64),
                 "floating-point value above int64 maximum rejected");

    icm42688_self_test_core_init(&core);
    require_true(icm42688_self_test_capture_add_i64(
                     &core, ICM42688_SELF_TEST_GYRO_OFF, huge),
                 "first maximum sample accepted");
    require_true(!icm42688_self_test_capture_add_i64(
                     &core, ICM42688_SELF_TEST_GYRO_OFF, one),
                 "sum overflow rejected");
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report) &&
                     report.code == ICM42688_SELF_TEST_RESULT_OVERFLOW,
                 "sum overflow fails self-test");

    icm42688_self_test_core_init(&core);
    require_true(icm42688_self_test_capture_add_i64(
                     &core, ICM42688_SELF_TEST_GYRO_OFF, minimum),
                 "first minimum sample accepted");
    require_true(!icm42688_self_test_capture_add_i64(
                     &core, ICM42688_SELF_TEST_GYRO_OFF, negative_one),
                 "negative sum overflow rejected");
}

static void test_evaluation_arithmetic_extremes(void)
{
    icm42688_self_test_core_t core;
    icm42688_self_test_report_t report;
    const icm42688_self_test_otp_codes_t codes = all_codes(255u);

    make_captures(&core, 0, 32804, 0, 32804);
    core.capture[ICM42688_SELF_TEST_GYRO_OFF].sum[0] = INT64_MIN;
    core.capture[ICM42688_SELF_TEST_GYRO_ON].sum[0] = INT64_MAX;
    require_true(!icm42688_self_test_evaluate(&core, &codes, &report),
                 "maximum unsigned response fails closed");
    require_true(
        report.code == ICM42688_SELF_TEST_RESULT_LIMIT_FAILURE &&
            report.gyro_response_sum_lsb[0] == UINT64_MAX,
        "maximum unsigned response is represented without overflow");

    {
        icm42688_self_test_otp_codes_t fallback_codes = all_codes(0u);
        const int64_t minimum_plus_response =
            INT64_MIN +
            (int64_t)(7860u * ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE);

        make_captures(&core, 2620, 10480, 0, 819);
        core.capture[ICM42688_SELF_TEST_GYRO_OFF].sum[0] = INT64_MIN;
        core.capture[ICM42688_SELF_TEST_GYRO_ON].sum[0] =
            minimum_plus_response;
        require_true(
            !icm42688_self_test_evaluate(&core, &fallback_codes, &report) &&
                report.code ==
                    ICM42688_SELF_TEST_RESULT_LIMIT_FAILURE,
            "int64 minimum bias magnitude fails without signed overflow");
    }
}

int main(void)
{
    test_otp_formula();
    test_otp_pass_and_strict_boundaries();
    test_otp_codes_are_per_axis();
    test_sensor_wide_zero_code_fallback();
    test_invalid_capture_states();
    test_evaluation_arithmetic_extremes();
    puts("PASS: icm42688 self-test core");
    return 0;
}
