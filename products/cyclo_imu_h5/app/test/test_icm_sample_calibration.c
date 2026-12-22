/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_sample_calibration.h"
#include "icm_dxl_ct.h"
#include <assert.h>

static void update(icm_sample_calibration_t *cal, icm42670p_sample_t *sample)
{
    sample->timestamp_us += 1000u;
    icm_sample_calibration_admit(cal, sample);
    icm_sample_calibration_gyro(cal, sample);
    icm_sample_calibration_accel(cal, sample);
}

int main(void)
{
    icm42670p_sample_t sample = {
        .chip = ICM42670P_CHIP_42688P,
        .status = ICM42670P_STATUS_ONLINE,
        .irq_timestamp_valid = true,
        .dma_complete_timestamp_valid = true,
        .accel_g = {0, 0, 1},
        .gyro_rad_s = {0.001f, -0.002f, 0.003f}
    };
    icm_sample_calibration_t live = {0};
    imu_calibration_admission_init(&live.admission);
    imu_gyro_calibration_init(&live.gyro);
    imu_accel_calibration_init(&live.accel);
    update(&live, &sample);
    assert(live.decision.reject_flags == 0u);
    imu_calibration_admission_start_gyro(&live.admission);
    imu_gyro_calibration_start(&live.gyro);
    for (int i = 0; i < 100; ++i) update(&live, &sample);
    assert(live.gyro.sample_count == 100u);

    /* Simulate dropping a job between the two calibration steps. */
    icm_sample_calibration_t candidate = live;
    sample.fifo_skipped_sample_count++;
    icm_sample_calibration_admit(&candidate, &sample);
    assert(candidate.decision.reject_flags & IMU_CALIBRATION_REJECT_FIFO_GAP);
    icm_sample_calibration_gyro(&candidate, &sample);
    assert(candidate.gyro.sample_count == 0u);
    assert(live.gyro.sample_count == 100u);
    assert(live.admission.fifo_skipped_sample_count == 0u);

    /* A fresh uninterrupted capture can complete with valid provenance. */
    sample.fifo_skipped_sample_count = 0;
    live.gyro_eeprom_saved = true;
    for (int i = 0; i < 1024; ++i) update(&live, &sample);
    assert(imu_gyro_calibration_bias_valid(&live.gyro));
    assert(imu_calibration_admission_gyro_save_allowed(&live.admission));
    assert(!live.gyro_eeprom_saved);
    assert(live.corrected_gyro_rad_s[0] == sample.gyro_rad_s[0] - live.gyro.bias_x_rad_s);
    assert(live.corrected_gyro_rad_s[1] == sample.gyro_rad_s[1] - live.gyro.bias_y_rad_s);
    assert(live.corrected_gyro_rad_s[2] == sample.gyro_rad_s[2] - live.gyro.bias_z_rad_s);

    live.gyro_eeprom_saved = true;
    sample.clip_flags = ICM42670P_CLIP_GYRO_MASK;
    update(&live, &sample);
    assert(live.decision.reject_flags & IMU_CALIBRATION_REJECT_GYRO_CLIPPED);
    assert(live.gyro_status & IMU_GYRO_CAL_STATUS_SATURATED);
    assert(live.gyro_status & ICM_GYRO_CAL_STATUS_EEP_SAVED);
    sample.clip_flags = 0;
    sample.status = 0;
    update(&live, &sample);
    assert(live.decision.reject_flags & IMU_CALIBRATION_REJECT_OFFLINE);
    assert(live.gyro_status & IMU_GYRO_CAL_STATUS_IMU_OFFLINE);
    assert(live.accel_update_count == 1127u);

    /* A gyro that finishes without an admission transaction is discarded. */
    sample.status = ICM42670P_STATUS_ONLINE;
    imu_calibration_admission_cancel_gyro(&live.admission);
    imu_gyro_calibration_start(&live.gyro);
    for (int i = 0; i < 1024; ++i) update(&live, &sample);
    assert(!imu_gyro_calibration_bias_valid(&live.gyro));
    assert(live.gyro_status & ICM_GYRO_CAL_STATUS_SAVE_ERROR);
    return 0;
}
