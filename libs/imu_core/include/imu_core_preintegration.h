/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Allocation-free IMU preintegration.
 */

#ifndef IMU_CORE_PREINTEGRATION_H
#define IMU_CORE_PREINTEGRATION_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float seconds_per_sensor_tick;
    float min_dt_s;
    float max_dt_s;
    float max_window_dt_s;
    uint32_t max_intervals;
} imu_preintegrator_config_t;

typedef enum {
    IMU_PREINTEGRATOR_INVALID_ARGUMENT = 0,
    IMU_PREINTEGRATOR_PRIMED,
    IMU_PREINTEGRATOR_INTEGRATED,
    IMU_PREINTEGRATOR_PARTIAL,
    IMU_PREINTEGRATOR_GAP,
    IMU_PREINTEGRATOR_WINDOW_FULL
} imu_preintegrator_push_result_t;

typedef struct {
    imu_preintegrator_config_t config;
    imu_sample_t previous_sample;
    imu_vec3f_t angle_sum;
    imu_vec3f_t velocity_sum;
    imu_vec3f_t coning_sum;
    imu_vec3f_t last_delta_angle;
    imu_vec3f_t angle_before_last;
    uint64_t window_start_sensor_tick;
    uint64_t window_end_sensor_tick;
    uint64_t window_start_mcu_us;
    uint64_t window_end_mcu_us;
    float window_dt_s;
    uint32_t interval_count;
    uint32_t output_sequence;
    imu_increment_flags_t window_flags;
    imu_sample_flags_t source_flags;
    bool initialized;
    bool has_previous;
    bool window_has_event;
    bool angle_poisoned;
    bool velocity_poisoned;
    bool sensor_time_valid;
    bool mcu_time_valid;
} imu_preintegrator_t;

bool imu_preintegrator_init(imu_preintegrator_t *integrator,
                            const imu_preintegrator_config_t *config);
void imu_preintegrator_reset(imu_preintegrator_t *integrator);
/*
 * Changes the scale used only for intervals pushed after this call. Existing
 * window sums and the retained endpoint are not rescaled. This allows a
 * bounded, filtered clock-rate estimate to converge without injecting clock
 * phase corrections into motion increments.
 */
bool imu_preintegrator_set_seconds_per_sensor_tick(
    imu_preintegrator_t *integrator,
    float seconds_per_sensor_tick);
/*
 * Re-express only the retained gyro endpoint at an already-completed output
 * boundary. No partial window may be present. Previously published coning
 * history remains in its original calibration domain; the next interval
 * begins with the shifted endpoint and no elapsed time is discarded.
 */
bool imu_preintegrator_rebase_gyro_boundary(
    imu_preintegrator_t *integrator,
    imu_vec3f_t gyro_offset_rad_s);
imu_preintegrator_push_result_t imu_preintegrator_push(
    imu_preintegrator_t *integrator,
    const imu_sample_t *sample);

/*
 * Returns false when no interval or invalidity event has accumulated.
 * Taking an increment clears the window but retains the most recent sample as
 * the boundary for the next window.  Consumers must inspect output->valid;
 * flagged/poisoned channel values are diagnostic only.
 */
bool imu_preintegrator_take(imu_preintegrator_t *integrator,
                            imu_increment_t *output);

#ifdef __cplusplus
}
#endif

#endif
