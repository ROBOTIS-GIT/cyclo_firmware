/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_confidence.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float clamp_unit(float value)
{
    if (value < 0.0f) {
        return 0.0f;
    }
    if (value > 1.0f) {
        return 1.0f;
    }
    return value;
}

static uint32_t saturating_increment(uint32_t value)
{
    return (value == UINT32_MAX) ? value : value + 1u;
}

static bool ordered_thresholds(float full_trust, float zero_trust)
{
    return isfinite(full_trust) && isfinite(zero_trust) &&
           (full_trust >= 0.0f) && (zero_trust > full_trust);
}

static bool config_valid(const imu_accel_confidence_config_t *config)
{
    return (config != NULL) &&
           isfinite(config->gravity_m_s2) &&
           (config->gravity_m_s2 > 0.0f) &&
           isfinite(config->freefall_threshold_m_s2) &&
           (config->freefall_threshold_m_s2 >= 0.0f) &&
           (config->freefall_threshold_m_s2 < config->gravity_m_s2) &&
           ordered_thresholds(config->norm_full_trust_error_m_s2,
                              config->norm_zero_trust_error_m_s2) &&
           ordered_thresholds(config->innovation_full_trust_rad,
                              config->innovation_zero_trust_rad) &&
           isfinite(config->moving_rise_rate_per_s) &&
           (config->moving_rise_rate_per_s >= 0.0f) &&
           isfinite(config->stationary_rise_rate_per_s) &&
           (config->stationary_rise_rate_per_s >=
            config->moving_rise_rate_per_s) &&
           isfinite(config->fall_rate_per_s) &&
           (config->fall_rate_per_s > 0.0f) &&
           isfinite(config->enable_threshold) &&
           isfinite(config->disable_threshold) &&
           (config->enable_threshold > config->disable_threshold) &&
           (config->enable_threshold <= 1.0f) &&
           (config->disable_threshold >= 0.0f) &&
           isfinite(config->max_dt_s) &&
           (config->max_dt_s > 0.0f);
}

static float metric_score(float magnitude,
                          float full_trust,
                          float zero_trust)
{
    if (magnitude <= full_trust) {
        return 1.0f;
    }
    if (magnitude >= zero_trust) {
        return 0.0f;
    }

    return (zero_trust - magnitude) / (zero_trust - full_trust);
}

static float minimum2(float a, float b)
{
    return (a < b) ? a : b;
}

bool imu_accel_confidence_reject(
    imu_accel_confidence_t *gate,
    float dt_s,
    imu_accel_reject_flags_t reason)
{
    const imu_accel_reject_flags_t allowed_reasons =
        IMU_ACCEL_REJECT_HARD_MASK;
    float maximum_step;

    if ((gate == NULL) || !gate->initialized) {
        return false;
    }

    gate->active_reject_flags = reason & allowed_reasons;
    if ((reason & ~allowed_reasons) != 0u ||
        gate->active_reject_flags == 0u ||
        !isfinite(dt_s) ||
        dt_s < 0.0f ||
        dt_s > gate->config.max_dt_s) {
        gate->active_reject_flags |= IMU_ACCEL_REJECT_INPUT_INVALID;
        dt_s = 0.0f;
    }
    gate->target_confidence = 0.0f;
    gate->hard_reject_recovery = true;
    maximum_step = gate->config.fall_rate_per_s * dt_s;
    gate->confidence = clamp_unit(
        gate->confidence - fminf(gate->confidence, maximum_step));
    gate->correction_enabled = false;
    gate->update_count = saturating_increment(gate->update_count);
    gate->rejected_update_count =
        saturating_increment(gate->rejected_update_count);
    return false;
}

bool imu_accel_confidence_init(
    imu_accel_confidence_t *gate,
    const imu_accel_confidence_config_t *config)
{
    if ((gate == NULL) || !config_valid(config)) {
        return false;
    }

    memset(gate, 0, sizeof(*gate));
    gate->config = *config;
    gate->initialized = true;
    return true;
}

void imu_accel_confidence_reset(imu_accel_confidence_t *gate)
{
    imu_accel_confidence_config_t config;

    if ((gate == NULL) || !gate->initialized) {
        return;
    }

    config = gate->config;
    memset(gate, 0, sizeof(*gate));
    gate->config = config;
    gate->initialized = true;
}

bool imu_accel_confidence_update(
    imu_accel_confidence_t *gate,
    const imu_accel_confidence_input_t *input)
{
    float norm_error;
    float norm_score;
    float innovation_score;
    float target;
    float slew_rate;
    float maximum_step;
    float difference;
    bool hard_reject;
    bool bootstrap_dwell;
    bool bootstrap_motion;
    bool stationary_bootstrap;

    if ((gate == NULL) || !gate->initialized) {
        return false;
    }

    gate->active_reject_flags = 0u;
    if (input == NULL) {
        return imu_accel_confidence_reject(
            gate,
            gate->config.max_dt_s,
            IMU_ACCEL_REJECT_INPUT_INVALID);
    }

    /*
     * Preserve every caller-supplied hard-integrity decision. In particular,
     * the pipeline's stationary/input validator may classify an otherwise
     * finite scalar tuple as INPUT_INVALID; silently dropping that bit here
     * would allow the rejected observation to reach the estimator.
     */
    gate->active_reject_flags =
        input->reject_flags & IMU_ACCEL_REJECT_HARD_MASK;
    if (!isfinite(input->accel_norm_m_s2) ||
        !isfinite(input->gravity_innovation_rad) ||
        !isfinite(input->dt_s) ||
        (input->accel_norm_m_s2 < 0.0f) ||
        (input->gravity_innovation_rad < 0.0f) ||
        (input->dt_s <= 0.0f) ||
        (input->dt_s > gate->config.max_dt_s)) {
        gate->active_reject_flags |= IMU_ACCEL_REJECT_INPUT_INVALID;
    }
    if (isfinite(input->accel_norm_m_s2) &&
        (input->accel_norm_m_s2 <=
         gate->config.freefall_threshold_m_s2)) {
        gate->active_reject_flags |= IMU_ACCEL_REJECT_FREEFALL;
    }
    stationary_bootstrap =
        input->stationary_bootstrap_active && input->stationary &&
        input->stationary_bootstrap_dwell_complete;
    bootstrap_motion =
        input->stationary_bootstrap_active && !input->stationary;
    bootstrap_dwell =
        input->stationary_bootstrap_active && input->stationary &&
        !input->stationary_bootstrap_dwell_complete;

    if ((gate->active_reject_flags &
         IMU_ACCEL_REJECT_INPUT_INVALID) != 0u) {
        target = 0.0f;
    } else {
        norm_error = fabsf(input->accel_norm_m_s2 -
                           gate->config.gravity_m_s2);
        norm_score = metric_score(
            norm_error,
            gate->config.norm_full_trust_error_m_s2,
            gate->config.norm_zero_trust_error_m_s2);
        innovation_score = metric_score(
            input->gravity_innovation_rad,
            gate->config.innovation_full_trust_rad,
            gate->config.innovation_zero_trust_rad);
        if (norm_score < 1.0f) {
            gate->active_reject_flags |= IMU_ACCEL_REJECT_NORM;
        }
        if (!stationary_bootstrap && innovation_score < 1.0f) {
            gate->active_reject_flags |= IMU_ACCEL_REJECT_INNOVATION;
        }
        if (bootstrap_motion) {
            gate->active_reject_flags |=
                IMU_ACCEL_REJECT_BOOTSTRAP_MOTION;
            target = 0.0f;
        } else if (bootstrap_dwell) {
            gate->active_reject_flags |=
                IMU_ACCEL_REJECT_BOOTSTRAP_DWELL;
            target = 0.0f;
        } else if (stationary_bootstrap) {
            target = norm_score;
        } else {
            target = minimum2(norm_score, innovation_score);
        }
    }

    hard_reject =
        (gate->active_reject_flags & IMU_ACCEL_REJECT_HARD_MASK) != 0u;
    if (hard_reject) {
        gate->hard_reject_recovery = true;
        target = 0.0f;
    } else if (gate->hard_reject_recovery) {
        gate->active_reject_flags |= IMU_ACCEL_REJECT_RECOVERY;
        target = 0.0f;
    }
    gate->target_confidence = clamp_unit(target);

    if ((gate->active_reject_flags &
         IMU_ACCEL_REJECT_INPUT_INVALID) != 0u) {
        slew_rate = gate->config.fall_rate_per_s;
        maximum_step = slew_rate * gate->config.max_dt_s;
        difference = -gate->confidence;
        if (difference < -maximum_step) {
            difference = -maximum_step;
        }
        gate->confidence = clamp_unit(gate->confidence + difference);
    } else {
        if (gate->target_confidence > gate->confidence) {
            slew_rate = input->stationary ?
                        gate->config.stationary_rise_rate_per_s :
                        gate->config.moving_rise_rate_per_s;
        } else {
            slew_rate = gate->config.fall_rate_per_s;
        }
        maximum_step = slew_rate * input->dt_s;
        difference = gate->target_confidence - gate->confidence;
        if (difference > maximum_step) {
            difference = maximum_step;
        } else if (difference < -maximum_step) {
            difference = -maximum_step;
        }
        gate->confidence = clamp_unit(gate->confidence + difference);
    }

    if (!hard_reject && gate->hard_reject_recovery &&
        (gate->confidence <= gate->config.disable_threshold)) {
        gate->hard_reject_recovery = false;
    }

    if (hard_reject || gate->hard_reject_recovery ||
        bootstrap_motion || bootstrap_dwell ||
        (gate->confidence <= gate->config.disable_threshold)) {
        gate->correction_enabled = false;
    } else if (!gate->correction_enabled &&
               (gate->confidence >= gate->config.enable_threshold)) {
        gate->correction_enabled = true;
    }

    gate->update_count = saturating_increment(gate->update_count);
    if ((gate->active_reject_flags != 0u) ||
        !gate->correction_enabled) {
        gate->rejected_update_count =
            saturating_increment(gate->rejected_update_count);
    }
    return gate->correction_enabled;
}

bool imu_accel_confidence_correction_enabled(
    const imu_accel_confidence_t *gate)
{
    return (gate != NULL) && gate->initialized &&
           gate->correction_enabled &&
           !gate->hard_reject_recovery &&
           ((gate->active_reject_flags &
             (IMU_ACCEL_REJECT_HARD_MASK |
              IMU_ACCEL_REJECT_BOOTSTRAP_MASK)) == 0u);
}
