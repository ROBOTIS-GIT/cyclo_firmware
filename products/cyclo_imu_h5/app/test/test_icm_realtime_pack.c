/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_realtime_pack.h"

#include <assert.h>
#include <math.h>
#include <string.h>

static uint32_t read32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Opposite poison patterns expose missing bytes, including on error paths.
 * Build an independent mirror from the read descriptors to catch holes,
 * accidental writes to neighbouring registers and unintentional reordering. */
static void pack(uint8_t ct[ICM_CT_SIZE], const icm42670p_sample_t *sample,
                 const imu_pipeline_output_t *output)
{
    const float bias[3] = {-0.5f, 0.25f, 0.75f};
    const icm_snapshot_calibration_t calibration = {
        .bias_rad_s = bias, .source_changes = 0x76543210u, .sample_count = 0xabcd,
        .status = 7, .result = 3
    };
    icm_realtime_snapshot_t first, second;
    memset(&first, 0xa5, sizeof(first));
    memset(&second, 0x5a, sizeof(second));
    first.sequence = second.sequence = UINT32_MAX;
    first.hw_error = second.hw_error = ICM_HW_ERR_IMU_TIMING;
    icm_realtime_pack(&first, sample, output, &calibration);
    icm_realtime_pack(&second, sample, output, &calibration);
    assert(first.sequence == UINT32_MAX && second.sequence == UINT32_MAX);
    uint8_t expected[ICM_CT_SIZE];
    memset(ct, 0xbd, ICM_CT_SIZE);
    memcpy(expected, ct, sizeof(expected));
    for (size_t i = 0; i < ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT; ++i) {
        const cyclo_ct_snapshot_segment_layout_t *seg = &realtime_snapshot_segment_layout[i];
        assert(seg->address + seg->length <= sizeof(expected));
        assert(seg->data_offset + seg->length <= sizeof(second));
        memcpy(expected + seg->address, (const uint8_t *)&second + seg->data_offset, seg->length);
    }
    icm_realtime_snapshot_copy_to_ct(&first, ct, 0u);
    assert(memcmp(ct, expected, sizeof(expected)) == 0);
    assert(ct[ICM_CT_HW_ERROR] == ICM_HW_ERR_IMU_TIMING);
    assert(read32(ct + ICM_CT_GYRO_BIAS_X_Q20) == (uint32_t)-524288);
    assert(read32(ct + ICM_CT_ORI_GYRO_SOURCE_CHANGES) == 0x76543210u);
    assert(ct[180] == 0xcdu && ct[181] == 0xabu && ct[182] == 0xbdu);
    assert(ct[ICM_CT_GYRO_CAL_STATUS] == 7 && ct[ICM_CT_GYRO_CAL_RESULT] == 3);
}

/* Check the documented wire offsets independently of the table macros.
 * Distinct components catch reordered axes as well as a swapped sensor. */
static void test_public_sample(void)
{
    uint8_t ct[ICM_CT_SIZE];
    const icm42670p_sample_t sample = {.sample_count = 42};
    const imu_pipeline_output_t out = {
        .interval_end_time_us = 1000,
        .integration_dt_ns = 1000000,
        .delta_angle_flu_rad = {0.001f, -0.002f, 0.003f},
        .gyro_residual_flu_rad_s = {0.25f, 0.0f, -0.25f},
        .delta_velocity_flu_m_s = {0.0005f, -0.001f, 0.002f},
        .q_wb = {.w = 0.5f, .x = -0.5f, .y = 0.25f, .z = -0.25f},
        .validity = IMU_PIPELINE_VALID_DELTA_ANGLE | IMU_PIPELINE_VALID_DELTA_VELOCITY |
                    IMU_PIPELINE_VALID_ATTITUDE | IMU_PIPELINE_VALID_YAW_RELATIVE
    };
    pack(ct, &sample, &out);
    const int32_t q20 = 1 << 20, q30 = 1 << 30;
    const int32_t words[] = {
        1000, 3 * q20 / 4, -2 * q20, 13 * q20 / 4,
        q20 / 2, -q20, 2 * q20,
        q30 / 2, -q30 / 2, q30 / 4, -q30 / 4, 42
    };
    for (size_t i = 0; i < sizeof(words) / sizeof(words[0]); ++i) {
        assert(read32(ct + 80 + 4 * i) == (uint32_t)words[i]);
    }
    assert(read32(ct + 300) == ((1u << 3) | (1u << 6) | (1u << 7) | (1u << 8)));
}

int main(void)
{
    test_public_sample();
    uint8_t ct[ICM_CT_SIZE];
    icm42670p_sample_t sample = {
        .chip = ICM42670P_CHIP_42688P, .who_am_i = 0x47,
        .sample_count = 9876, .native_status = 3, .temperature_cdeg = -257,
        .fifo_invalid_timestamp_count = 13, .fifo_backlog_reset_count = 27,
        .fifo_skipped_sample_count = 81
    };
    imu_pipeline_output_t out = {
        .sequence = 1234, .interval_end_time_us = UINT64_C(0x9876543212345678),
        .integration_dt_ns = 1000000000u, .delta_angle_flu_rad = {.z = -0.5f},
        .delta_velocity_flu_m_s = {.y = 2.0f}, .q_wb = {.w = 1.125f, .x = -1.25f},
        .validity = IMU_PIPELINE_VALID_DELTA_ANGLE | IMU_PIPELINE_VALID_DELTA_VELOCITY
    };
    pack(ct, &sample, &out);
    assert(read32(ct + 80) == 0x12345678u && read32(ct + 124) == 9876);
    assert(read32(ct + 260) == 1234 && read32(ct + 264) == 0x12345678u);
    assert(read32(ct + 268) == 0x98765432u && read32(ct + 272) == 1000000000u);
    assert(read32(ct + ICM_CT_QUAT_W_Q30) == (1u << 30));
    assert(read32(ct + ICM_CT_QUAT_X_Q30) == (uint32_t)-(1 << 30));
    assert(ct[ICM_CT_CHIP_ID] == ICM_CHIP_ID_42688P && ct[ICM_CT_WHO_AM_I] == 0x47);
    assert(ct[ICM_CT_TEMPERATURE] == 0xff && ct[ICM_CT_TEMPERATURE + 1] == 0xfe);
    assert(read32(ct + ICM_CT_FIFO_INVALID_TS_COUNT) == 13);
    assert(read32(ct + ICM_CT_FIFO_BACKLOG_RESET_COUNT) == 27);
    assert(read32(ct + ICM_CT_FIFO_SKIPPED_COUNT) == 81);
    assert(read32(ct + ICM_CT_GYRO_Z_Q20) == (uint32_t)-524288);
    assert(read32(ct + ICM_CT_ACCEL_Y_Q20) == 2097152);

    out.gyro_residual_flu_rad_s = (imu_vec3f_t){0.015625f, -0.0078125f, 0.015625f};
    pack(ct, &sample, &out);
    assert(read32(ct + ICM_CT_GYRO_X_Q20) == (uint32_t)-16384);
    assert(read32(ct + ICM_CT_GYRO_Y_Q20) == 8192);
    assert(read32(ct + ICM_CT_GYRO_Z_Q20) == (uint32_t)-540672);
    assert(read32(ct + ICM_CT_DELTA_ANGLE_Z_Q30) == (uint32_t)-(1 << 29));
    assert(read32(ct + ICM_CT_QUAT_W_Q30) == (1u << 30));
    out.gyro_residual_flu_rad_s = (imu_vec3f_t){0};
    out.validity = IMU_PIPELINE_VALID_DELTA_ANGLE;
    pack(ct, &sample, &out);
    assert(read32(ct + ICM_CT_GYRO_Z_Q20) == (uint32_t)-524288);
    assert(read32(ct + ICM_CT_ACCEL_Y_Q20) == 0);
    out.validity = IMU_PIPELINE_VALID_DELTA_VELOCITY;
    pack(ct, &sample, &out);
    assert(read32(ct + ICM_CT_GYRO_Z_Q20) == 0);
    assert(read32(ct + ICM_CT_ACCEL_Y_Q20) == 2097152);

    out.integration_dt_ns = 0;
    out.q_wb.z = NAN;
    sample.native_status = 0;
    sample.chip = 0;
    pack(ct, &sample, &out);
    assert(ct[ICM_CT_CHIP_ID] == ICM_CHIP_ID_UNKNOWN);
    for (unsigned i = ICM_CT_GYRO_X_Q20; i < ICM_CT_QUAT_W_Q30; ++i) assert(ct[i] == 0);
    assert(read32(ct + ICM_CT_QUAT_W_Q30) == (1u << 30));
    for (unsigned i = ICM_CT_QUAT_X_Q30; i < ICM_CT_SAMPLE_COUNT; ++i) assert(ct[i] == 0);
    assert(read32(ct + ICM_CT_DELTA_ANGLE_Z_Q30) == (uint32_t)-(1 << 29));
    assert(read32(ct + ICM_CT_DELTA_VELOCITY_Y_Q24) == (2u << 24));
    return 0;
}
