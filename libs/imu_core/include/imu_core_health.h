/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Deterministic IMU health, validity, and latched-fault state machine.
 */

#ifndef IMU_CORE_HEALTH_H
#define IMU_CORE_HEALTH_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    IMU_HEALTH_BOOT = 0,
    IMU_HEALTH_SELF_TEST,
    IMU_HEALTH_ALIGNING,
    IMU_HEALTH_RUNNING,
    IMU_HEALTH_DEGRADED,
    IMU_HEALTH_RECOVERING,
    IMU_HEALTH_FAILED
} imu_health_state_t;

typedef uint32_t imu_faults_t;

#define IMU_FAULT_COMMUNICATION       (UINT32_C(1) << 0)
#define IMU_FAULT_FIFO_OVERFLOW       (UINT32_C(1) << 1)
#define IMU_FAULT_TIMESTAMP           (UINT32_C(1) << 2)
#define IMU_FAULT_DATA_INVALID        (UINT32_C(1) << 3)
#define IMU_FAULT_GYRO_SATURATED      (UINT32_C(1) << 4)
#define IMU_FAULT_ACCEL_SATURATED     (UINT32_C(1) << 5)
#define IMU_FAULT_CALIBRATION         (UINT32_C(1) << 6)
#define IMU_FAULT_ESTIMATOR           (UINT32_C(1) << 7)
#define IMU_FAULT_SELF_TEST           (UINT32_C(1) << 8)
#define IMU_FAULT_ALIGNMENT_TIMEOUT   (UINT32_C(1) << 9)
#define IMU_FAULT_RECOVERY_TIMEOUT    (UINT32_C(1) << 10)
#define IMU_FAULT_INTERNAL            (UINT32_C(1) << 11)
#define IMU_FAULT_FIFO_GAP            (UINT32_C(1) << 12)
#define IMU_FAULT_CONFIGURATION       (UINT32_C(1) << 13)
#define IMU_FAULT_KNOWN_MASK          UINT32_C(0x00003fff)

typedef struct {
    imu_validity_t required_validity;
    imu_faults_t degrading_fault_mask;
    imu_faults_t latched_fault_mask;
    imu_faults_t fatal_fault_mask;
    uint32_t bad_updates_to_degraded;
    uint32_t good_updates_to_recovering;
    uint32_t good_updates_to_running;
    uint32_t max_recovery_attempts;
    uint64_t self_test_timeout_us;
    uint64_t alignment_timeout_us;
    uint64_t degraded_timeout_us;
    uint64_t recovering_timeout_us;
    bool skip_self_test;
} imu_health_config_t;

/*
 * Count thresholds assume one update per fresh sample or explicit health
 * event; calling update repeatedly on cached data changes their time meaning.
 * max_recovery_attempts bounds retries within one degradation episode. The
 * episode counter resets only after RUNNING is recovered; recovery_attempts
 * remains a saturating lifetime diagnostic until imu_health_reset().
 */

typedef struct {
    uint64_t now_us;
    imu_validity_t validity;
    imu_faults_t active_faults;
    bool start_requested;
    bool self_test_started;
    bool self_test_complete;
    bool self_test_passed;
    bool alignment_complete;
    bool recovery_complete;
} imu_health_input_t;

typedef struct {
    imu_health_config_t config;
    imu_health_state_t state;
    imu_faults_t active_faults;
    imu_faults_t latched_faults;
    imu_validity_t validity;
    uint64_t state_entered_us;
    uint64_t self_test_started_us;
    uint64_t last_update_us;
    uint32_t consecutive_good_updates;
    uint32_t consecutive_bad_updates;
    uint32_t recovery_episode_attempts;
    uint32_t recovery_attempts;
    uint32_t transition_count;
    bool self_test_active;
    /*
     * Estimator alignment has no meaningful deadline until its calibration
     * prerequisites are available. The latch records that the full alignment
     * budget must start on the first calibration-valid update.
     */
    bool alignment_timeout_suspended;
    bool initialized;
} imu_health_monitor_t;

bool imu_health_init(imu_health_monitor_t *monitor,
                     const imu_health_config_t *config,
                     uint64_t now_us);
imu_health_state_t imu_health_update(imu_health_monitor_t *monitor,
                                     const imu_health_input_t *input);

/*
 * Declare that a new estimator alignment epoch is required while retaining
 * self-test provenance and all active/latched faults. BOOT, SELF_TEST, and
 * FAILED are not bypassed. A regressing timestamp is clamped and latched.
 */
bool imu_health_begin_alignment(imu_health_monitor_t *monitor,
                                uint64_t now_us);

/*
 * Reset to BOOT.  Only bits present in clear_latched_mask are cleared, making
 * warm-reset fault retention explicit.  A power-on path may pass UINT32_MAX.
 */
void imu_health_reset(imu_health_monitor_t *monitor,
                      uint64_t now_us,
                      imu_faults_t clear_latched_mask);

/*
 * Clear inactive latched faults during service.  Active faults and all faults
 * while FAILED remain latched.  The return value is the mask actually cleared.
 */
imu_faults_t imu_health_clear_latched_faults(imu_health_monitor_t *monitor,
                                             imu_faults_t requested_mask);
bool imu_health_is_output_usable(const imu_health_monitor_t *monitor);
const char *imu_health_state_name(imu_health_state_t state);

#ifdef __cplusplus
}
#endif

#endif
