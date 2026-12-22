/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_preintegration.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "imu_core_frame.h"

#define IMU_PREINT_TIME_FAULTS \
    (IMU_INCREMENT_FLAG_GAP | \
     IMU_INCREMENT_FLAG_NON_MONOTONIC_TIME | \
     IMU_INCREMENT_FLAG_DT_OUT_OF_RANGE | \
     IMU_INCREMENT_FLAG_TIME_INVALID | \
     IMU_INCREMENT_FLAG_FIFO_OVERFLOW)

static bool config_valid(const imu_preintegrator_config_t *config)
{
    return (config != NULL) &&
           isfinite(config->seconds_per_sensor_tick) &&
           (config->seconds_per_sensor_tick > 0.0f) &&
           isfinite(config->min_dt_s) &&
           (config->min_dt_s > 0.0f) &&
           isfinite(config->max_dt_s) &&
           (config->max_dt_s >= config->min_dt_s) &&
           isfinite(config->max_window_dt_s) &&
           (config->max_window_dt_s >= config->max_dt_s) &&
           (config->max_intervals > 0u);
}

static bool sample_has_sensor_time(const imu_sample_t *sample)
{
    return (sample->valid & IMU_VALID_SENSOR_TIME) != 0u;
}

static bool sample_has_mcu_time(const imu_sample_t *sample)
{
    return (sample->valid & IMU_VALID_MCU_TIME) != 0u;
}

static bool sample_gyro_good(const imu_sample_t *sample)
{
    const imu_sample_flags_t rejected_flags =
        IMU_SAMPLE_FLAG_GYRO_SATURATED | IMU_SAMPLE_FLAG_GYRO_CLIPPED;

    return ((sample->valid & IMU_VALID_GYRO) != 0u) &&
           ((sample->flags & rejected_flags) == 0u) &&
           imu_vec3f_is_finite(sample->gyro_rad_s);
}

static bool sample_accel_good(const imu_sample_t *sample)
{
    const imu_sample_flags_t rejected_flags =
        IMU_SAMPLE_FLAG_ACCEL_SATURATED | IMU_SAMPLE_FLAG_ACCEL_CLIPPED;

    return ((sample->valid & IMU_VALID_ACCEL) != 0u) &&
           ((sample->flags & rejected_flags) == 0u) &&
           imu_vec3f_is_finite(sample->accel_m_s2);
}

static void include_source_flag_value(imu_preintegrator_t *integrator,
                                      imu_sample_flags_t flags)
{
    integrator->source_flags |= flags;

    if ((flags & (IMU_SAMPLE_FLAG_GYRO_SATURATED |
                  IMU_SAMPLE_FLAG_ACCEL_SATURATED)) != 0u) {
        integrator->window_flags |=
            IMU_INCREMENT_FLAG_SOURCE_SATURATED;
    }
    if ((flags & (IMU_SAMPLE_FLAG_GYRO_CLIPPED |
                  IMU_SAMPLE_FLAG_ACCEL_CLIPPED)) != 0u) {
        integrator->window_flags |= IMU_INCREMENT_FLAG_SOURCE_CLIPPED;
    }
    if ((flags & IMU_SAMPLE_FLAG_FIFO_OVERFLOW) != 0u) {
        integrator->window_flags |=
            IMU_INCREMENT_FLAG_FIFO_OVERFLOW | IMU_INCREMENT_FLAG_GAP;
    } else if ((flags & IMU_SAMPLE_FLAG_FIFO_GAP) != 0u) {
        integrator->window_flags |= IMU_INCREMENT_FLAG_GAP;
    }
}

static void include_source_flags(imu_preintegrator_t *integrator,
                                 const imu_sample_t *sample)
{
    include_source_flag_value(integrator, sample->flags);
}

static void clear_coning_continuity(imu_preintegrator_t *integrator)
{
    integrator->last_delta_angle = imu_vec3f(0.0f, 0.0f, 0.0f);
    integrator->angle_before_last = imu_vec3f(0.0f, 0.0f, 0.0f);
}

static void poison_angle(imu_preintegrator_t *integrator,
                         const imu_sample_t *sample)
{
    integrator->angle_poisoned = true;
    integrator->window_flags |= IMU_INCREMENT_FLAG_GYRO_INVALID;
    if ((sample->valid & IMU_VALID_GYRO) != 0u &&
        !imu_vec3f_is_finite(sample->gyro_rad_s)) {
        integrator->window_flags |= IMU_INCREMENT_FLAG_NONFINITE_INPUT;
    }
    clear_coning_continuity(integrator);
}

static void poison_velocity(imu_preintegrator_t *integrator,
                            const imu_sample_t *sample)
{
    integrator->velocity_poisoned = true;
    integrator->window_flags |= IMU_INCREMENT_FLAG_ACCEL_INVALID;
    if ((sample->valid & IMU_VALID_ACCEL) != 0u &&
        !imu_vec3f_is_finite(sample->accel_m_s2)) {
        integrator->window_flags |= IMU_INCREMENT_FLAG_NONFINITE_INPUT;
    }
}

static void poison_both_channels(imu_preintegrator_t *integrator)
{
    integrator->angle_poisoned = true;
    integrator->velocity_poisoned = true;
    integrator->window_flags |= IMU_INCREMENT_FLAG_GYRO_INVALID |
                                IMU_INCREMENT_FLAG_ACCEL_INVALID;
    clear_coning_continuity(integrator);
}

static void begin_window(imu_preintegrator_t *integrator)
{
    if (integrator->window_has_event || !integrator->has_previous) {
        return;
    }

    integrator->window_start_sensor_tick =
        integrator->previous_sample.sensor_time_ticks;
    integrator->window_end_sensor_tick =
        integrator->previous_sample.sensor_time_ticks;
    integrator->window_start_mcu_us =
        integrator->previous_sample.mcu_time_us;
    integrator->window_end_mcu_us =
        integrator->previous_sample.mcu_time_us;
    integrator->sensor_time_valid = true;
    integrator->mcu_time_valid =
        sample_has_mcu_time(&integrator->previous_sample);
    include_source_flag_value(
        integrator,
        integrator->previous_sample.flags &
            ~(IMU_SAMPLE_FLAG_FIFO_GAP | IMU_SAMPLE_FLAG_FIFO_OVERFLOW));
}

static void extend_mcu_endpoint(imu_preintegrator_t *integrator,
                                const imu_sample_t *sample)
{
    if (!integrator->mcu_time_valid ||
        !sample_has_mcu_time(&integrator->previous_sample) ||
        !sample_has_mcu_time(sample) ||
        (sample->mcu_time_us <= integrator->previous_sample.mcu_time_us)) {
        integrator->mcu_time_valid = false;
        integrator->window_flags |=
            IMU_INCREMENT_FLAG_MCU_TIME_INVALID;
    }
}

static void clear_window(imu_preintegrator_t *integrator,
                         bool preserve_coning_boundary)
{
    integrator->angle_sum = imu_vec3f(0.0f, 0.0f, 0.0f);
    integrator->velocity_sum = imu_vec3f(0.0f, 0.0f, 0.0f);
    integrator->coning_sum = imu_vec3f(0.0f, 0.0f, 0.0f);
    integrator->angle_before_last = imu_vec3f(0.0f, 0.0f, 0.0f);
    if (!preserve_coning_boundary) {
        integrator->last_delta_angle = imu_vec3f(0.0f, 0.0f, 0.0f);
    }
    integrator->window_start_sensor_tick = 0u;
    integrator->window_end_sensor_tick = 0u;
    integrator->window_start_mcu_us = 0u;
    integrator->window_end_mcu_us = 0u;
    integrator->window_dt_s = 0.0f;
    integrator->interval_count = 0u;
    integrator->window_flags = 0u;
    integrator->source_flags = 0u;
    integrator->window_has_event = false;
    integrator->angle_poisoned = false;
    integrator->velocity_poisoned = false;
    integrator->sensor_time_valid = false;
    integrator->mcu_time_valid = false;
}

static void reprime_after_gap(imu_preintegrator_t *integrator,
                              const imu_sample_t *sample)
{
    integrator->previous_sample = *sample;
    integrator->has_previous = sample_has_sensor_time(sample);
    clear_coning_continuity(integrator);
}

static imu_vec3f_t trapezoid(imu_vec3f_t previous,
                             imu_vec3f_t current,
                             float dt_s)
{
    return imu_vec3f_scale(imu_vec3f_add(previous, current), 0.5f * dt_s);
}

static bool integrate_angle(imu_preintegrator_t *integrator,
                            const imu_sample_t *sample,
                            float dt_s)
{
    imu_vec3f_t delta_angle;
    imu_vec3f_t correction_basis;
    imu_vec3f_t correction;
    imu_vec3f_t next_coning_sum;
    imu_vec3f_t next_angle_sum;

    delta_angle = trapezoid(integrator->previous_sample.gyro_rad_s,
                            sample->gyro_rad_s,
                            dt_s);

    /*
     * Generalized multi-sample coning correction.  Keeping the previous
     * interval across a take() assigns the boundary cross-term to the next
     * output window and avoids silently dropping it at a packet boundary.
     */
    correction_basis = imu_vec3f_add(
        integrator->angle_before_last,
        imu_vec3f_scale(integrator->last_delta_angle, 1.0f / 6.0f));
    correction = imu_vec3f_scale(
        imu_vec3f_cross(correction_basis, delta_angle),
        0.5f);
    next_coning_sum = imu_vec3f_add(integrator->coning_sum, correction);
    next_angle_sum = imu_vec3f_add(integrator->angle_sum, delta_angle);
    if (!imu_vec3f_is_finite(delta_angle) ||
        !imu_vec3f_is_finite(correction_basis) ||
        !imu_vec3f_is_finite(correction) ||
        !imu_vec3f_is_finite(next_coning_sum) ||
        !imu_vec3f_is_finite(next_angle_sum)) {
        return false;
    }

    integrator->coning_sum = next_coning_sum;
    integrator->last_delta_angle = delta_angle;
    integrator->angle_before_last = integrator->angle_sum;
    integrator->angle_sum = next_angle_sum;
    return true;
}

bool imu_preintegrator_init(imu_preintegrator_t *integrator,
                            const imu_preintegrator_config_t *config)
{
    if ((integrator == NULL) || !config_valid(config)) {
        return false;
    }

    memset(integrator, 0, sizeof(*integrator));
    integrator->config = *config;
    integrator->initialized = true;
    return true;
}

void imu_preintegrator_reset(imu_preintegrator_t *integrator)
{
    imu_preintegrator_config_t config;

    if ((integrator == NULL) || !integrator->initialized) {
        return;
    }

    config = integrator->config;
    memset(integrator, 0, sizeof(*integrator));
    integrator->config = config;
    integrator->initialized = true;
}

bool imu_preintegrator_set_seconds_per_sensor_tick(
    imu_preintegrator_t *integrator,
    float seconds_per_sensor_tick)
{
    if (integrator == NULL || !integrator->initialized ||
        !isfinite(seconds_per_sensor_tick) ||
        seconds_per_sensor_tick <= 0.0f) {
        return false;
    }

    integrator->config.seconds_per_sensor_tick =
        seconds_per_sensor_tick;
    return true;
}

bool imu_preintegrator_rebase_gyro_boundary(
    imu_preintegrator_t *integrator,
    imu_vec3f_t gyro_offset_rad_s)
{
    imu_vec3f_t rebased;

    if (integrator == NULL || !integrator->initialized ||
        !imu_vec3f_is_finite(gyro_offset_rad_s) ||
        integrator->window_has_event ||
        integrator->interval_count != 0u) {
        return false;
    }
    if (!integrator->has_previous) {
        return true;
    }
    if (!sample_gyro_good(&integrator->previous_sample)) {
        return false;
    }
    rebased = imu_vec3f_add(
        integrator->previous_sample.gyro_rad_s,
        gyro_offset_rad_s);
    if (!imu_vec3f_is_finite(rebased)) {
        return false;
    }
    integrator->previous_sample.gyro_rad_s = rebased;
    return true;
}

imu_preintegrator_push_result_t imu_preintegrator_push(
    imu_preintegrator_t *integrator,
    const imu_sample_t *sample)
{
    uint64_t delta_ticks;
    float dt_s;
    bool previous_gyro_good;
    bool current_gyro_good;
    bool previous_accel_good;
    bool current_accel_good;
    bool gyro_integrated = false;
    bool accel_integrated = false;
    bool source_gap;

    if ((integrator == NULL) || (sample == NULL) ||
        !integrator->initialized) {
        return IMU_PREINTEGRATOR_INVALID_ARGUMENT;
    }

    source_gap = (sample->flags &
                  (IMU_SAMPLE_FLAG_FIFO_GAP |
                   IMU_SAMPLE_FLAG_FIFO_OVERFLOW)) != 0u;

    if (!sample_has_sensor_time(sample)) {
        begin_window(integrator);
        include_source_flags(integrator, sample);
        integrator->window_flags |= IMU_INCREMENT_FLAG_TIME_INVALID |
                                    IMU_INCREMENT_FLAG_GAP;
        poison_both_channels(integrator);
        integrator->window_has_event = true;
        integrator->sensor_time_valid = false;
        integrator->mcu_time_valid = false;
        integrator->has_previous = false;
        return IMU_PREINTEGRATOR_GAP;
    }

    if (!integrator->has_previous) {
        integrator->previous_sample = *sample;
        integrator->has_previous = true;
        include_source_flags(integrator, sample);

        if (source_gap) {
            begin_window(integrator);
            integrator->window_has_event = true;
            integrator->window_flags |= IMU_INCREMENT_FLAG_GAP;
            poison_both_channels(integrator);
            return IMU_PREINTEGRATOR_GAP;
        }

        if (!sample_gyro_good(sample)) {
            begin_window(integrator);
            integrator->window_has_event = true;
            poison_angle(integrator, sample);
        }
        if (!sample_accel_good(sample)) {
            begin_window(integrator);
            integrator->window_has_event = true;
            poison_velocity(integrator, sample);
        }
        return integrator->window_has_event ?
               IMU_PREINTEGRATOR_PARTIAL :
               IMU_PREINTEGRATOR_PRIMED;
    }

    begin_window(integrator);

    if (sample->sensor_time_ticks <=
        integrator->previous_sample.sensor_time_ticks) {
        include_source_flags(integrator, sample);
        integrator->window_flags |=
            IMU_INCREMENT_FLAG_NON_MONOTONIC_TIME |
            IMU_INCREMENT_FLAG_GAP;
        poison_both_channels(integrator);
        integrator->window_has_event = true;
        integrator->sensor_time_valid = false;
        integrator->mcu_time_valid = false;
        return IMU_PREINTEGRATOR_GAP;
    }

    delta_ticks = sample->sensor_time_ticks -
                  integrator->previous_sample.sensor_time_ticks;
    dt_s = (float)delta_ticks * integrator->config.seconds_per_sensor_tick;
    if (!isfinite(dt_s) || (dt_s < integrator->config.min_dt_s) ||
        (dt_s > integrator->config.max_dt_s)) {
        include_source_flags(integrator, sample);
        integrator->window_flags |=
            IMU_INCREMENT_FLAG_DT_OUT_OF_RANGE |
            IMU_INCREMENT_FLAG_GAP;
        poison_both_channels(integrator);
        integrator->window_has_event = true;
        extend_mcu_endpoint(integrator, sample);
        reprime_after_gap(integrator, sample);
        integrator->window_end_sensor_tick = sample->sensor_time_ticks;
        integrator->window_end_mcu_us = sample->mcu_time_us;
        return IMU_PREINTEGRATOR_GAP;
    }

    if ((integrator->interval_count >= integrator->config.max_intervals) ||
        ((integrator->window_dt_s + dt_s) >
         integrator->config.max_window_dt_s)) {
        return IMU_PREINTEGRATOR_WINDOW_FULL;
    }

    include_source_flags(integrator, sample);
    if (source_gap) {
        integrator->window_flags |= IMU_INCREMENT_FLAG_GAP;
        poison_both_channels(integrator);
        integrator->window_has_event = true;
        extend_mcu_endpoint(integrator, sample);
        reprime_after_gap(integrator, sample);
        integrator->window_end_sensor_tick = sample->sensor_time_ticks;
        integrator->window_end_mcu_us = sample->mcu_time_us;
        return IMU_PREINTEGRATOR_GAP;
    }

    previous_gyro_good = sample_gyro_good(&integrator->previous_sample);
    current_gyro_good = sample_gyro_good(sample);
    previous_accel_good = sample_accel_good(&integrator->previous_sample);
    current_accel_good = sample_accel_good(sample);

    if (!previous_gyro_good) {
        poison_angle(integrator, &integrator->previous_sample);
    }
    if (!current_gyro_good) {
        poison_angle(integrator, sample);
    }
    if (!previous_accel_good) {
        poison_velocity(integrator, &integrator->previous_sample);
    }
    if (!current_accel_good) {
        poison_velocity(integrator, sample);
    }

    if (!integrator->angle_poisoned &&
        previous_gyro_good && current_gyro_good) {
        if (integrate_angle(integrator, sample, dt_s)) {
            gyro_integrated = true;
        } else {
            poison_angle(integrator, sample);
            integrator->window_flags |=
                IMU_INCREMENT_FLAG_NONFINITE_INPUT;
        }
    }

    if (!integrator->velocity_poisoned &&
        previous_accel_good && current_accel_good) {
        const imu_vec3f_t delta_velocity =
            trapezoid(integrator->previous_sample.accel_m_s2,
                      sample->accel_m_s2,
                      dt_s);
        const imu_vec3f_t next_velocity_sum =
            imu_vec3f_add(integrator->velocity_sum, delta_velocity);

        if (imu_vec3f_is_finite(delta_velocity) &&
            imu_vec3f_is_finite(next_velocity_sum)) {
            integrator->velocity_sum = next_velocity_sum;
            accel_integrated = true;
        } else {
            poison_velocity(integrator, sample);
            integrator->window_flags |=
                IMU_INCREMENT_FLAG_NONFINITE_INPUT;
        }
    }

    integrator->window_dt_s += dt_s;
    integrator->interval_count++;
    integrator->window_end_sensor_tick = sample->sensor_time_ticks;
    integrator->window_end_mcu_us = sample->mcu_time_us;
    extend_mcu_endpoint(integrator, sample);
    integrator->window_has_event = true;
    integrator->previous_sample = *sample;

    return (gyro_integrated && accel_integrated) ?
           IMU_PREINTEGRATOR_INTEGRATED :
           IMU_PREINTEGRATOR_PARTIAL;
}

bool imu_preintegrator_take(imu_preintegrator_t *integrator,
                            imu_increment_t *output)
{
    bool interval_valid;
    bool preserve_coning_boundary;

    if ((integrator == NULL) || (output == NULL) ||
        !integrator->initialized || !integrator->window_has_event) {
        return false;
    }

    memset(output, 0, sizeof(*output));
    output->sequence = integrator->output_sequence;
    output->start_sensor_time_ticks =
        integrator->window_start_sensor_tick;
    output->end_sensor_time_ticks =
        integrator->window_end_sensor_tick;
    output->start_mcu_time_us = integrator->window_start_mcu_us;
    output->end_mcu_time_us = integrator->window_end_mcu_us;
    output->dt_s = integrator->window_dt_s;
    output->delta_angle_rad =
        imu_vec3f_add(integrator->angle_sum, integrator->coning_sum);
    output->delta_velocity_m_s = integrator->velocity_sum;
    output->interval_count = integrator->interval_count;
    output->flags = integrator->window_flags;
    output->source_flags = integrator->source_flags;

    if (!imu_vec3f_is_finite(output->delta_angle_rad)) {
        integrator->angle_poisoned = true;
        output->flags |= IMU_INCREMENT_FLAG_GYRO_INVALID |
                         IMU_INCREMENT_FLAG_NONFINITE_INPUT;
    }
    if (!imu_vec3f_is_finite(output->delta_velocity_m_s)) {
        integrator->velocity_poisoned = true;
        output->flags |= IMU_INCREMENT_FLAG_ACCEL_INVALID |
                         IMU_INCREMENT_FLAG_NONFINITE_INPUT;
    }

    output->valid |= IMU_VALID_SEQUENCE;
    if (integrator->sensor_time_valid) {
        output->valid |= IMU_VALID_SENSOR_TIME;
    }
    if (integrator->sensor_time_valid && integrator->mcu_time_valid) {
        output->valid |= IMU_VALID_MCU_TIME;
    }
    interval_valid = integrator->sensor_time_valid &&
                     (integrator->interval_count > 0u) &&
                     ((integrator->window_flags &
                       IMU_PREINT_TIME_FAULTS) == 0u) &&
                     isfinite(integrator->window_dt_s) &&
                     (integrator->window_dt_s > 0.0f);
    if (interval_valid) {
        output->valid |= IMU_VALID_INTERVAL;
    }
    if (interval_valid && !integrator->angle_poisoned) {
        output->valid |= IMU_VALID_DELTA_ANGLE;
    }
    if (interval_valid && !integrator->velocity_poisoned) {
        output->valid |= IMU_VALID_DELTA_VELOCITY;
    }

    preserve_coning_boundary =
        interval_valid && !integrator->angle_poisoned;
    integrator->output_sequence++;
    clear_window(integrator, preserve_coning_boundary);
    return true;
}
