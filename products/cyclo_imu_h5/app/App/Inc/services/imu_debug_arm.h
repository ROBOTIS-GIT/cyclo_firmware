/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * One-shot, reset-retained arm request for the characterization-only IMUDBG
 * transport.  The record is deliberately stored in .noinit SRAM: it survives
 * a software reset, but is consumed before the application starts streaming.
 */

#ifndef IMU_DEBUG_ARM_H
#define IMU_DEBUG_ARM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_DEBUG_ARM_MAGIC UINT32_C(0x49444247) /* "IDBG" */
#define IMU_DEBUG_ARM_COMMAND UINT32_C(0x314d5241) /* "ARM1", little-endian */
#define IMU_DEBUG_ARM_GUARD_XOR UINT32_C(0x49444247)
#define IMU_DEBUG_ARM_MIN_DURATION_MS UINT32_C(1000)
#define IMU_DEBUG_ARM_MAX_DURATION_MS UINT32_C(3600000)
#define IMU_DEBUG_ARM_REQUIRED_BAUD UINT32_C(6000000)
#define IMU_DEBUG_ARM_REQUIRED_STATUS_RETURN_LEVEL 2u
#define IMU_DEBUG_ARM_MAX_UNICAST_ID 252u

typedef struct {
    uint32_t magic;
    uint32_t magic_inverse;
    uint32_t command;
    uint32_t command_inverse;
    uint32_t session_id;
    uint32_t session_id_inverse;
    uint32_t duration_ms;
    uint32_t duration_ms_inverse;
} imu_debug_arm_record_t;

typedef enum {
    IMU_DEBUG_ARM_TX_IDLE = 0,
    IMU_DEBUG_ARM_TX_BUSY,
    IMU_DEBUG_ARM_TX_COMPLETE,
    IMU_DEBUG_ARM_TX_ABORTED,
} imu_debug_arm_tx_state_t;

typedef enum {
    IMU_DEBUG_ARM_COORDINATOR_IDLE = 0,
    IMU_DEBUG_ARM_COORDINATOR_WAIT_ACK,
    IMU_DEBUG_ARM_COORDINATOR_WAIT_RESET,
} imu_debug_arm_coordinator_state_t;

typedef enum {
    IMU_DEBUG_ARM_ACTION_NONE = 0,
    IMU_DEBUG_ARM_ACTION_CANCEL,
    IMU_DEBUG_ARM_ACTION_COMMIT,
    IMU_DEBUG_ARM_ACTION_RESET,
} imu_debug_arm_action_t;

typedef struct {
    imu_debug_arm_coordinator_state_t state;
    uint32_t expected_tx_generation;
    uint32_t state_started_ms;
    uint32_t session_id;
    uint32_t duration_ms;
} imu_debug_arm_coordinator_t;

typedef struct {
    imu_debug_arm_action_t action;
    uint32_t session_id;
    uint32_t duration_ms;
} imu_debug_arm_step_result_t;

bool imu_debug_arm_parameters_valid(uint32_t session_id,
                                    uint32_t duration_ms,
                                    uint32_t guard,
                                    uint32_t command);

/*
 * Enforces the on-wire safety preconditions in addition to the guarded
 * payload. The request must be direct unicast with acknowledgement enabled,
 * the live UART must already be at 6 Mbps, the effective return delay must be
 * zero, and the device must have no hardware-error/alert condition. A request
 * that cannot produce an immediate, clean acknowledgement must never create a
 * reset-retained record.
 */
bool imu_debug_arm_dxl_request_valid(uint8_t packet_id,
                                     uint8_t device_id,
                                     uint8_t status_return_level,
                                     uint32_t active_baudrate,
                                     uint16_t return_delay_us,
                                     uint8_t hardware_error_status,
                                     uint32_t session_id,
                                     uint32_t duration_ms,
                                     uint32_t guard,
                                     uint32_t command);

/*
 * LPDMA generation zero means "no accepted transfer yet"; accepted
 * transfers use 1..UINT32_MAX and skip zero when the counter wraps.
 */
static inline uint32_t
imu_debug_arm_expected_tx_generation(uint32_t current_generation)
{
    current_generation++;
    if (current_generation == 0u) {
        current_generation = 1u;
    }
    return current_generation;
}

void imu_debug_arm_coordinator_init(
    imu_debug_arm_coordinator_t *coordinator);

bool imu_debug_arm_coordinator_begin(
    imu_debug_arm_coordinator_t *coordinator,
    uint32_t current_tx_generation,
    uint32_t session_id,
    uint32_t duration_ms,
    uint32_t now_ms);

imu_debug_arm_step_result_t imu_debug_arm_coordinator_step(
    imu_debug_arm_coordinator_t *coordinator,
    uint32_t tx_generation,
    imu_debug_arm_tx_state_t tx_state,
    uint32_t now_ms,
    uint32_t ack_timeout_ms,
    uint32_t reset_delay_ms);

bool imu_debug_arm_coordinator_active(
    const imu_debug_arm_coordinator_t *coordinator);

bool imu_debug_arm_coordinator_waiting_ack(
    const imu_debug_arm_coordinator_t *coordinator);

void imu_debug_arm_record_write(volatile imu_debug_arm_record_t *record,
                                uint32_t session_id,
                                uint32_t duration_ms);

bool imu_debug_arm_record_consume(volatile imu_debug_arm_record_t *record,
                                  uint32_t *session_id,
                                  uint32_t *duration_ms);

void imu_debug_arm_retained_write(uint32_t session_id, uint32_t duration_ms);
bool imu_debug_arm_retained_consume(uint32_t *session_id,
                                    uint32_t *duration_ms);

#ifdef __cplusplus
}
#endif

#endif
