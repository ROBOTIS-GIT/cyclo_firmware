/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * HAL-independent ICM-42688-P self-test capture and decision core.
 */

#ifndef ICM42688_SELF_TEST_CORE_H
#define ICM42688_SELF_TEST_CORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ICM42688_SELF_TEST_AXIS_COUNT 3u
#define ICM42688_SELF_TEST_CAPTURE_COUNT 4u
#define ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE 200u
#define ICM42688_SELF_TEST_FS_SEL 3u

/* ICM-42688-P bank/register locations of the factory self-test codes. */
#define ICM42688_SELF_TEST_GYRO_OTP_BANK 1u
#define ICM42688_SELF_TEST_GYRO_OTP_REG_X 0x5fu
#define ICM42688_SELF_TEST_GYRO_OTP_REG_Y 0x60u
#define ICM42688_SELF_TEST_GYRO_OTP_REG_Z 0x61u
#define ICM42688_SELF_TEST_ACCEL_OTP_BANK 2u
#define ICM42688_SELF_TEST_ACCEL_OTP_REG_X 0x3bu
#define ICM42688_SELF_TEST_ACCEL_OTP_REG_Y 0x3cu
#define ICM42688_SELF_TEST_ACCEL_OTP_REG_Z 0x3du

typedef enum {
    ICM42688_SELF_TEST_GYRO_OFF = 0,
    ICM42688_SELF_TEST_GYRO_ON,
    ICM42688_SELF_TEST_ACCEL_OFF,
    ICM42688_SELF_TEST_ACCEL_ON,
} icm42688_self_test_capture_id_t;

typedef enum {
    ICM42688_SELF_TEST_RESULT_PASS = 0,
    ICM42688_SELF_TEST_RESULT_LIMIT_FAILURE,
    ICM42688_SELF_TEST_RESULT_NULL,
    ICM42688_SELF_TEST_RESULT_INCOMPLETE,
    ICM42688_SELF_TEST_RESULT_INVALID_SAMPLE,
    ICM42688_SELF_TEST_RESULT_OVERFLOW,
} icm42688_self_test_result_code_t;

/*
 * A capture accepts exactly 200 valid raw-LSB samples for each axis.  Sums are
 * intentionally retained instead of rounded means, so decision boundaries are
 * exact even when a mean has a fractional LSB.
 */
typedef struct {
    int64_t sum[ICM42688_SELF_TEST_AXIS_COUNT];
    uint16_t sample_count;
    bool invalid_sample;
    bool overflow;
} icm42688_self_test_capture_t;

typedef struct {
    icm42688_self_test_capture_t capture[ICM42688_SELF_TEST_CAPTURE_COUNT];
} icm42688_self_test_core_t;

typedef struct {
    uint8_t gyro[ICM42688_SELF_TEST_AXIS_COUNT];
    uint8_t accel[ICM42688_SELF_TEST_AXIS_COUNT];
} icm42688_self_test_otp_codes_t;

typedef struct {
    icm42688_self_test_result_code_t code;
    bool passed;
    bool gyro_used_otp;
    bool accel_used_otp;
    uint8_t gyro_axis_pass_mask;
    uint8_t accel_axis_pass_mask;
    uint32_t gyro_otp_lsb[ICM42688_SELF_TEST_AXIS_COUNT];
    uint32_t accel_otp_lsb[ICM42688_SELF_TEST_AXIS_COUNT];
    uint64_t gyro_response_sum_lsb[ICM42688_SELF_TEST_AXIS_COUNT];
    uint64_t accel_response_sum_lsb[ICM42688_SELF_TEST_AXIS_COUNT];
} icm42688_self_test_report_t;

void icm42688_self_test_core_init(icm42688_self_test_core_t *core);

/* Adds one raw-LSB sample. Values may use the full int64_t range. */
bool icm42688_self_test_capture_add_i64(
    icm42688_self_test_core_t *core,
    icm42688_self_test_capture_id_t capture,
    const int64_t sample[ICM42688_SELF_TEST_AXIS_COUNT]);

/*
 * Convenience ingestion boundary for HALs that hand samples to the core as
 * floating point. Samples must be finite, integral raw LSB values. A rejected
 * value permanently invalidates the selected capture.
 */
bool icm42688_self_test_capture_add_f64(
    icm42688_self_test_core_t *core,
    icm42688_self_test_capture_id_t capture,
    const double sample[ICM42688_SELF_TEST_AXIS_COUNT]);

/* Returns the FS_SEL=3 factory response in LSB; false for code zero/null. */
bool icm42688_self_test_otp_lsb(uint8_t code, uint32_t *otp_lsb);

/* Evaluates all four captures and all six axes. */
bool icm42688_self_test_evaluate(
    const icm42688_self_test_core_t *core,
    const icm42688_self_test_otp_codes_t *otp_codes,
    icm42688_self_test_report_t *report);

#ifdef __cplusplus
}
#endif

#endif
