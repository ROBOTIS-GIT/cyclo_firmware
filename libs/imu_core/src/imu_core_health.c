/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_health.h"

#include <stddef.h>
#include <string.h>

static bool health_config_valid(const imu_health_config_t *config)
{
    return (config != NULL) &&
           (config->bad_updates_to_degraded > 0u) &&
           (config->good_updates_to_recovering > 0u) &&
           (config->good_updates_to_running > 0u);
}

static uint32_t saturating_increment(uint32_t value)
{
    return (value == UINT32_MAX) ? value : value + 1u;
}

static uint64_t elapsed_us(uint64_t now_us, uint64_t start_us)
{
    return (now_us >= start_us) ? now_us - start_us : 0u;
}

static bool timeout_expired(uint64_t now_us,
                            uint64_t start_us,
                            uint64_t timeout_us)
{
    return (timeout_us != 0u) &&
           (elapsed_us(now_us, start_us) >= timeout_us);
}

static void transition_to(imu_health_monitor_t *monitor,
                          imu_health_state_t next_state,
                          uint64_t now_us)
{
    if (monitor->state == next_state) {
        return;
    }

    monitor->state = next_state;
    monitor->state_entered_us = now_us;
    monitor->alignment_timeout_suspended =
        next_state == IMU_HEALTH_ALIGNING &&
        (monitor->active_faults & IMU_FAULT_CALIBRATION) != 0u;
    monitor->consecutive_good_updates = 0u;
    monitor->consecutive_bad_updates = 0u;
    if (next_state == IMU_HEALTH_RUNNING) {
        monitor->recovery_episode_attempts = 0u;
    }
    monitor->transition_count = saturating_increment(monitor->transition_count);
}

static void activate_and_latch(imu_health_monitor_t *monitor,
                               imu_faults_t fault)
{
    monitor->active_faults |= fault;
    monitor->latched_faults |= fault;
}

static bool input_is_healthy(const imu_health_monitor_t *monitor)
{
    return ((monitor->validity & monitor->config.required_validity) ==
            monitor->config.required_validity) &&
           ((monitor->active_faults &
             monitor->config.degrading_fault_mask) == 0u);
}

bool imu_health_init(imu_health_monitor_t *monitor,
                     const imu_health_config_t *config,
                     uint64_t now_us)
{
    if ((monitor == NULL) || !health_config_valid(config)) {
        return false;
    }

    memset(monitor, 0, sizeof(*monitor));
    monitor->config = *config;
    monitor->state = IMU_HEALTH_BOOT;
    monitor->state_entered_us = now_us;
    monitor->last_update_us = now_us;
    monitor->initialized = true;
    return true;
}

imu_health_state_t imu_health_update(imu_health_monitor_t *monitor,
                                     const imu_health_input_t *input)
{
    bool healthy;
    uint64_t now_us;

    if ((monitor == NULL) || !monitor->initialized) {
        return IMU_HEALTH_FAILED;
    }

    if (input == NULL) {
        activate_and_latch(monitor, IMU_FAULT_INTERNAL);
        transition_to(monitor, IMU_HEALTH_FAILED, monitor->last_update_us);
        return monitor->state;
    }

    monitor->validity = input->validity;
    monitor->active_faults = input->active_faults;
    now_us = input->now_us;

    if (input->now_us < monitor->last_update_us) {
        monitor->active_faults |= IMU_FAULT_TIMESTAMP;
        now_us = monitor->last_update_us;
    }

    if ((monitor->state == IMU_HEALTH_ALIGNING) ||
        (monitor->state == IMU_HEALTH_RUNNING) ||
        (monitor->state == IMU_HEALTH_DEGRADED) ||
        (monitor->state == IMU_HEALTH_RECOVERING)) {
        if ((monitor->validity & monitor->config.required_validity) !=
            monitor->config.required_validity) {
            monitor->active_faults |= IMU_FAULT_DATA_INVALID;
        }
    }

    monitor->latched_faults |=
        monitor->active_faults & monitor->config.latched_fault_mask;
    monitor->latched_faults |=
        monitor->active_faults & monitor->config.fatal_fault_mask;
    monitor->last_update_us = now_us;

    if ((monitor->active_faults & monitor->config.fatal_fault_mask) != 0u) {
        transition_to(monitor, IMU_HEALTH_FAILED, now_us);
        return monitor->state;
    }

    healthy = input_is_healthy(monitor);

    switch (monitor->state) {
    case IMU_HEALTH_BOOT:
        if (input->start_requested) {
            if (monitor->config.skip_self_test) {
                transition_to(monitor, IMU_HEALTH_ALIGNING, now_us);
            } else {
                transition_to(monitor, IMU_HEALTH_SELF_TEST, now_us);
                if (input->self_test_started) {
                    monitor->self_test_active = true;
                    monitor->self_test_started_us = now_us;
                }
            }
        }
        break;

    case IMU_HEALTH_SELF_TEST:
        if (input->self_test_started && !monitor->self_test_active) {
            monitor->self_test_active = true;
            monitor->self_test_started_us = now_us;
        }
        if (input->self_test_complete) {
            if (monitor->self_test_active &&
                input->self_test_passed &&
                ((monitor->active_faults & IMU_FAULT_SELF_TEST) == 0u)) {
                transition_to(monitor, IMU_HEALTH_ALIGNING, now_us);
            } else {
                activate_and_latch(monitor, IMU_FAULT_SELF_TEST);
                transition_to(monitor, IMU_HEALTH_FAILED, now_us);
            }
        } else if (monitor->self_test_active &&
                   timeout_expired(now_us,
                                   monitor->self_test_started_us,
                                   monitor->config.self_test_timeout_us)) {
            activate_and_latch(monitor, IMU_FAULT_SELF_TEST);
            transition_to(monitor, IMU_HEALTH_FAILED, now_us);
        }
        break;

    case IMU_HEALTH_ALIGNING:
        if ((monitor->active_faults &
             IMU_FAULT_CONFIGURATION) != 0u) {
            transition_to(monitor, IMU_HEALTH_DEGRADED, now_us);
        } else if ((monitor->active_faults &
                    IMU_FAULT_CALIBRATION) != 0u) {
            /*
             * A calibration-required module cannot align an estimator yet.
             * Preserve the explicit calibration fault, but do not consume the
             * independent estimator-alignment deadline while its prerequisite
             * is knowingly unavailable.
             */
            monitor->alignment_timeout_suspended = true;
        } else if (healthy && input->alignment_complete) {
            transition_to(monitor, IMU_HEALTH_RUNNING, now_us);
        } else {
            if (monitor->alignment_timeout_suspended) {
                monitor->state_entered_us = now_us;
                monitor->alignment_timeout_suspended = false;
            }
            if (timeout_expired(now_us,
                                monitor->state_entered_us,
                                monitor->config.alignment_timeout_us)) {
                activate_and_latch(monitor, IMU_FAULT_ALIGNMENT_TIMEOUT);
                if ((monitor->config.fatal_fault_mask &
                     IMU_FAULT_ALIGNMENT_TIMEOUT) != 0u) {
                    transition_to(monitor, IMU_HEALTH_FAILED, now_us);
                } else {
                    transition_to(monitor, IMU_HEALTH_DEGRADED, now_us);
                }
            }
        }
        break;

    case IMU_HEALTH_RUNNING:
        if ((monitor->active_faults &
             IMU_FAULT_CONFIGURATION) != 0u) {
            /*
             * A verified sensor-register mismatch invalidates the current
             * acquisition contract immediately. Do not spend the ordinary
             * bad-sample debounce budget while the driver is already
             * performing its bounded reconfiguration sequence.
             */
            transition_to(monitor, IMU_HEALTH_DEGRADED, now_us);
        } else if (!input->alignment_complete) {
            transition_to(monitor, IMU_HEALTH_DEGRADED, now_us);
        } else if (healthy) {
            monitor->consecutive_bad_updates = 0u;
        } else {
            monitor->consecutive_bad_updates =
                saturating_increment(monitor->consecutive_bad_updates);
            if (monitor->consecutive_bad_updates >=
                monitor->config.bad_updates_to_degraded) {
                transition_to(monitor, IMU_HEALTH_DEGRADED, now_us);
            }
        }
        break;

    case IMU_HEALTH_DEGRADED:
        if (timeout_expired(now_us,
                            monitor->state_entered_us,
                            monitor->config.degraded_timeout_us)) {
            activate_and_latch(monitor, IMU_FAULT_RECOVERY_TIMEOUT);
            transition_to(monitor, IMU_HEALTH_FAILED, now_us);
        } else if (healthy && input->alignment_complete &&
                   input->recovery_complete) {
            monitor->consecutive_good_updates =
                saturating_increment(monitor->consecutive_good_updates);
            if (monitor->consecutive_good_updates >=
                monitor->config.good_updates_to_recovering) {
                if ((monitor->config.max_recovery_attempts != 0u) &&
                    (monitor->recovery_episode_attempts >=
                     monitor->config.max_recovery_attempts)) {
                    activate_and_latch(monitor, IMU_FAULT_RECOVERY_TIMEOUT);
                    transition_to(monitor,
                                  IMU_HEALTH_FAILED,
                                  now_us);
                } else {
                    monitor->recovery_episode_attempts =
                        saturating_increment(
                            monitor->recovery_episode_attempts);
                    monitor->recovery_attempts =
                        saturating_increment(monitor->recovery_attempts);
                    transition_to(monitor,
                                  IMU_HEALTH_RECOVERING,
                                  now_us);
                }
            }
        } else {
            monitor->consecutive_good_updates = 0u;
        }
        break;

    case IMU_HEALTH_RECOVERING:
        if (timeout_expired(now_us,
                            monitor->state_entered_us,
                            monitor->config.recovering_timeout_us)) {
            activate_and_latch(monitor, IMU_FAULT_RECOVERY_TIMEOUT);
            transition_to(monitor, IMU_HEALTH_FAILED, now_us);
        } else if (!healthy) {
            transition_to(monitor, IMU_HEALTH_DEGRADED, now_us);
        } else if (input->recovery_complete && input->alignment_complete) {
            monitor->consecutive_good_updates =
                saturating_increment(monitor->consecutive_good_updates);
            if (monitor->consecutive_good_updates >=
                monitor->config.good_updates_to_running) {
                transition_to(monitor, IMU_HEALTH_RUNNING, now_us);
            }
        } else {
            monitor->consecutive_good_updates = 0u;
        }
        break;

    case IMU_HEALTH_FAILED:
        break;

    default:
        activate_and_latch(monitor, IMU_FAULT_INTERNAL);
        transition_to(monitor, IMU_HEALTH_FAILED, now_us);
        break;
    }

    return monitor->state;
}

bool imu_health_begin_alignment(imu_health_monitor_t *monitor,
                                uint64_t now_us)
{
    bool timestamp_regressed = false;

    if (monitor == NULL || !monitor->initialized) {
        return false;
    }
    if (now_us < monitor->last_update_us) {
        now_us = monitor->last_update_us;
        activate_and_latch(monitor, IMU_FAULT_TIMESTAMP);
        timestamp_regressed = true;
    }
    monitor->last_update_us = now_us;
    if (timestamp_regressed &&
        (monitor->config.fatal_fault_mask & IMU_FAULT_TIMESTAMP) != 0u) {
        transition_to(monitor, IMU_HEALTH_FAILED, now_us);
        return true;
    }
    switch (monitor->state) {
    case IMU_HEALTH_ALIGNING:
        monitor->state_entered_us = now_us;
        monitor->alignment_timeout_suspended =
            (monitor->active_faults & IMU_FAULT_CALIBRATION) != 0u;
        monitor->consecutive_good_updates = 0u;
        monitor->consecutive_bad_updates = 0u;
        return true;
    case IMU_HEALTH_RUNNING:
    case IMU_HEALTH_DEGRADED:
    case IMU_HEALTH_RECOVERING:
        transition_to(monitor, IMU_HEALTH_ALIGNING, now_us);
        return true;
    case IMU_HEALTH_BOOT:
    case IMU_HEALTH_SELF_TEST:
    case IMU_HEALTH_FAILED:
    default:
        return true;
    }
}

void imu_health_reset(imu_health_monitor_t *monitor,
                      uint64_t now_us,
                      imu_faults_t clear_latched_mask)
{
    imu_health_config_t config;
    imu_faults_t retained_faults;

    if ((monitor == NULL) || !monitor->initialized) {
        return;
    }

    config = monitor->config;
    retained_faults = monitor->latched_faults & ~clear_latched_mask;
    memset(monitor, 0, sizeof(*monitor));
    monitor->config = config;
    monitor->state = IMU_HEALTH_BOOT;
    monitor->latched_faults = retained_faults;
    monitor->state_entered_us = now_us;
    monitor->last_update_us = now_us;
    monitor->initialized = true;
}

imu_faults_t imu_health_clear_latched_faults(imu_health_monitor_t *monitor,
                                             imu_faults_t requested_mask)
{
    imu_faults_t clearable;

    if ((monitor == NULL) || !monitor->initialized ||
        (monitor->state == IMU_HEALTH_FAILED)) {
        return 0u;
    }

    clearable = requested_mask & ~monitor->active_faults;
    clearable &= monitor->latched_faults;
    monitor->latched_faults &= ~clearable;
    return clearable;
}

bool imu_health_is_output_usable(const imu_health_monitor_t *monitor)
{
    return (monitor != NULL) && monitor->initialized &&
           (monitor->state == IMU_HEALTH_RUNNING) &&
           input_is_healthy(monitor);
}

const char *imu_health_state_name(imu_health_state_t state)
{
    switch (state) {
    case IMU_HEALTH_BOOT:
        return "BOOT";
    case IMU_HEALTH_SELF_TEST:
        return "SELF_TEST";
    case IMU_HEALTH_ALIGNING:
        return "ALIGNING";
    case IMU_HEALTH_RUNNING:
        return "RUNNING";
    case IMU_HEALTH_DEGRADED:
        return "DEGRADED";
    case IMU_HEALTH_RECOVERING:
        return "RECOVERING";
    case IMU_HEALTH_FAILED:
        return "FAILED";
    default:
        return "UNKNOWN";
    }
}
