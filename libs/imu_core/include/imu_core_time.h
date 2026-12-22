/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Sensor-tick unwrapping and a bounded affine sensor/MCU clock mapper.
 */

#ifndef IMU_CORE_TIME_H
#define IMU_CORE_TIME_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    IMU_TICK_FIRST = 0,
    IMU_TICK_ADVANCED,
    IMU_TICK_WRAPPED,
    IMU_TICK_GAP,
    IMU_TICK_DUPLICATE,
    IMU_TICK_BACKWARD,
    IMU_TICK_AMBIGUOUS
} imu_tick_update_t;

typedef struct {
    uint64_t unwrapped_tick;
    uint32_t last_raw_tick;
    uint32_t max_forward_step_ticks;
    uint32_t accepted_count;
    uint32_t duplicate_count;
    uint32_t rejected_count;
    bool initialized;
} imu_tick_unwrapper_t;

/*
 * max_forward_step_ticks == 0 disables gap classification.  Forward modular
 * distances greater than 2^31 are rejected as backward samples.  A distance
 * of exactly 2^31 is rejected as ambiguous.
 */
void imu_tick_unwrapper_init(imu_tick_unwrapper_t *unwrapper,
                             uint32_t max_forward_step_ticks);
imu_tick_update_t imu_tick_unwrapper_update(imu_tick_unwrapper_t *unwrapper,
                                            uint32_t raw_tick,
                                            uint64_t *unwrapped_tick);
bool imu_tick_update_is_accepted(imu_tick_update_t update);

typedef struct {
    double nominal_us_per_tick;
    double max_rate_error_ppm;
    double offset_gain;
    double rate_gain;
    double max_offset_step_us;
    double max_anchor_residual_us;
    uint64_t min_rate_update_ticks;
    /* Zero means unlimited extrapolation; production profiles should bound it. */
    uint64_t max_extrapolation_ticks;
} imu_clock_mapper_config_t;

typedef enum {
    IMU_CLOCK_ANCHOR_FIRST = 0,
    IMU_CLOCK_ANCHOR_UPDATED,
    IMU_CLOCK_ANCHOR_RATE_CLAMPED,
    IMU_CLOCK_ANCHOR_OUTLIER,
    IMU_CLOCK_ANCHOR_NON_MONOTONIC,
    IMU_CLOCK_ANCHOR_INVALID
} imu_clock_anchor_result_t;

/*
 * The mapper is a bounded first-order affine clock servo:
 *
 *     mcu_time_us = reference_mcu_us
 *                 + us_per_tick * (sensor_tick - reference_sensor_tick)
 *
 * Rate, phase correction, anchor residual, and extrapolation are independently
 * bounded by the caller-provided configuration.  Anchor observations must be
 * paired timestamps; arbitrary FIFO read-completion latency is not a clock
 * observation unless that latency has been accounted for by the caller.
 */
typedef struct {
    imu_clock_mapper_config_t config;
    /* Derived at init/reset. The key preserves edits to caller-owned configs. */
    struct {
        double nominal_us_per_tick;
        double max_rate_error_ppm;
        double minimum;
        double maximum;
    } cached_rate_bounds;
    uint64_t reference_sensor_tick;
    double reference_mcu_us;
    uint64_t last_anchor_sensor_tick;
    uint64_t last_anchor_mcu_us;
    uint64_t rate_anchor_sensor_tick;
    uint64_t rate_anchor_mcu_us;
    uint64_t last_mapped_sensor_tick;
    uint64_t last_mapped_mcu_us;
    double us_per_tick;
    double last_residual_us;
    uint32_t accepted_anchor_count;
    uint32_t rejected_anchor_count;
    bool rate_observed;
    bool rate_sync_valid;
    bool has_mapped_time;
    bool initialized;
} imu_clock_mapper_t;

bool imu_clock_mapper_init(imu_clock_mapper_t *mapper,
                           const imu_clock_mapper_config_t *config);
/* reset() is valid only after a successful init(). */
void imu_clock_mapper_reset(imu_clock_mapper_t *mapper);
imu_clock_anchor_result_t imu_clock_mapper_observe(
    imu_clock_mapper_t *mapper,
    uint64_t sensor_tick,
    uint64_t mcu_time_us,
    double *residual_us);
/*
 * predict() is stateless.  map() is the stream-facing operation and rejects
 * out-of-order sensor ticks or a refit that would make emitted MCU time
 * non-monotonic.  Both are available after the first anchor; callers that
 * require a measured rate must additionally require is_synchronized().
 */
bool imu_clock_mapper_predict(const imu_clock_mapper_t *mapper,
                              uint64_t sensor_tick,
                              uint64_t *mcu_time_us);
bool imu_clock_mapper_map(imu_clock_mapper_t *mapper,
                          uint64_t sensor_tick,
                          uint64_t *mcu_time_us);
/*
 * A trusted rate remains available across a rejected/clamped observation so
 * integration need not jump back to nominal. Synchronization is stricter: it
 * remains false after a rate clamp until a later in-envelope rate observation
 * requalifies the affine clock relationship.
 */
/* Check a clock scale against the supplied configuration's drift envelope. */
bool imu_clock_mapper_rate_in_range(const imu_clock_mapper_t *mapper,
                                    const imu_clock_mapper_config_t *config,
                                    double us_per_tick);
bool imu_clock_mapper_has_trusted_rate(
    const imu_clock_mapper_t *mapper);
bool imu_clock_mapper_is_synchronized(const imu_clock_mapper_t *mapper);
double imu_clock_mapper_rate_ppm(const imu_clock_mapper_t *mapper);

#ifdef __cplusplus
}
#endif

#endif
