/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_debug_arm.h"

#include <stddef.h>
#include <string.h>

#define IMU_DEBUG_ARM_PARAMETERS_ARE_VALID(                              \
    session_id, duration_ms, guard, command)                             \
    ((session_id) != 0u &&                                               \
     (duration_ms) >= IMU_DEBUG_ARM_MIN_DURATION_MS &&                   \
     (duration_ms) <= IMU_DEBUG_ARM_MAX_DURATION_MS &&                   \
     (guard) ==                                                          \
         ((session_id) ^ (duration_ms) ^ IMU_DEBUG_ARM_GUARD_XOR) &&    \
     (command) == IMU_DEBUG_ARM_COMMAND)

/*
 * The application linker keeps .noinit out of the C zero table.  Power loss
 * may leave arbitrary contents, so every field has an independently checked
 * complement and magic is committed last.
 */
#if defined(IMU_DEBUG_ARM_HOST_TEST)
static volatile imu_debug_arm_record_t retained_arm_record;
#else
static volatile imu_debug_arm_record_t retained_arm_record
    __attribute__((section(".noinit.imu_debug_arm"), aligned(8)));
#endif

static void record_clear(volatile imu_debug_arm_record_t *record)
{
    if (record == NULL) {
        return;
    }
    /*
     * Magic is the commit word. Clearing it is the one-shot consume
     * operation; stale payload fields cannot be accepted.
     */
    record->magic = 0u;
}

bool imu_debug_arm_parameters_valid(uint32_t session_id,
                                    uint32_t duration_ms,
                                    uint32_t guard,
                                    uint32_t command)
{
    return IMU_DEBUG_ARM_PARAMETERS_ARE_VALID(
        session_id, duration_ms, guard, command);
}

bool imu_debug_arm_dxl_request_valid(uint8_t packet_id,
                                     uint8_t device_id,
                                     uint8_t status_return_level,
                                     uint32_t active_baudrate,
                                     uint16_t return_delay_us,
                                     uint8_t hardware_error_status,
                                     uint32_t session_id,
                                     uint32_t duration_ms,
                                     uint32_t guard,
                                     uint32_t command)
{
    return device_id <= IMU_DEBUG_ARM_MAX_UNICAST_ID &&
           packet_id == device_id &&
           status_return_level ==
               IMU_DEBUG_ARM_REQUIRED_STATUS_RETURN_LEVEL &&
           active_baudrate == IMU_DEBUG_ARM_REQUIRED_BAUD &&
           return_delay_us == 0u &&
           hardware_error_status == 0u &&
           IMU_DEBUG_ARM_PARAMETERS_ARE_VALID(
               session_id, duration_ms, guard, command);
}

void imu_debug_arm_coordinator_init(
    imu_debug_arm_coordinator_t *coordinator)
{
    if (coordinator != NULL) {
        memset(coordinator, 0, sizeof(*coordinator));
    }
}

bool imu_debug_arm_coordinator_begin(
    imu_debug_arm_coordinator_t *coordinator,
    uint32_t current_tx_generation,
    uint32_t session_id,
    uint32_t duration_ms,
    uint32_t now_ms)
{
    if (coordinator == NULL ||
        coordinator->state != IMU_DEBUG_ARM_COORDINATOR_IDLE ||
        session_id == 0u ||
        duration_ms < IMU_DEBUG_ARM_MIN_DURATION_MS ||
        duration_ms > IMU_DEBUG_ARM_MAX_DURATION_MS) {
        return false;
    }

    coordinator->expected_tx_generation =
        imu_debug_arm_expected_tx_generation(current_tx_generation);
    coordinator->state_started_ms = now_ms;
    coordinator->session_id = session_id;
    coordinator->duration_ms = duration_ms;
    coordinator->state = IMU_DEBUG_ARM_COORDINATOR_WAIT_ACK;
    return true;
}

static imu_debug_arm_step_result_t coordinator_result(
    imu_debug_arm_action_t action,
    uint32_t session_id,
    uint32_t duration_ms)
{
    const imu_debug_arm_step_result_t result = {
        .action = action,
        .session_id = session_id,
        .duration_ms = duration_ms,
    };

    return result;
}

static imu_debug_arm_step_result_t coordinator_cancel(
    imu_debug_arm_coordinator_t *coordinator)
{
    imu_debug_arm_coordinator_init(coordinator);
    return coordinator_result(IMU_DEBUG_ARM_ACTION_CANCEL, 0u, 0u);
}

imu_debug_arm_step_result_t imu_debug_arm_coordinator_step(
    imu_debug_arm_coordinator_t *coordinator,
    uint32_t tx_generation,
    imu_debug_arm_tx_state_t tx_state,
    uint32_t now_ms,
    uint32_t ack_timeout_ms,
    uint32_t reset_delay_ms)
{
    if (coordinator == NULL) {
        return coordinator_result(IMU_DEBUG_ARM_ACTION_CANCEL, 0u, 0u);
    }

    if (coordinator->state == IMU_DEBUG_ARM_COORDINATOR_WAIT_RESET) {
        if ((uint32_t)(now_ms - coordinator->state_started_ms) <
            reset_delay_ms) {
            return coordinator_result(IMU_DEBUG_ARM_ACTION_NONE, 0u, 0u);
        }
        imu_debug_arm_coordinator_init(coordinator);
        return coordinator_result(IMU_DEBUG_ARM_ACTION_RESET, 0u, 0u);
    }
    if (coordinator->state != IMU_DEBUG_ARM_COORDINATOR_WAIT_ACK) {
        return coordinator_result(IMU_DEBUG_ARM_ACTION_NONE, 0u, 0u);
    }

    if (tx_generation != coordinator->expected_tx_generation ||
        tx_state == IMU_DEBUG_ARM_TX_BUSY) {
        if ((uint32_t)(now_ms - coordinator->state_started_ms) <
            ack_timeout_ms) {
            return coordinator_result(IMU_DEBUG_ARM_ACTION_NONE, 0u, 0u);
        }
        return coordinator_cancel(coordinator);
    }
    if (tx_state != IMU_DEBUG_ARM_TX_COMPLETE) {
        return coordinator_cancel(coordinator);
    }

    {
        const uint32_t session_id = coordinator->session_id;
        const uint32_t duration_ms = coordinator->duration_ms;

        coordinator->session_id = 0u;
        coordinator->duration_ms = 0u;
        coordinator->state_started_ms = now_ms;
        coordinator->state = IMU_DEBUG_ARM_COORDINATOR_WAIT_RESET;
        return coordinator_result(
            IMU_DEBUG_ARM_ACTION_COMMIT, session_id, duration_ms);
    }
}

bool imu_debug_arm_coordinator_active(
    const imu_debug_arm_coordinator_t *coordinator)
{
    return coordinator != NULL &&
           coordinator->state != IMU_DEBUG_ARM_COORDINATOR_IDLE;
}

bool imu_debug_arm_coordinator_waiting_ack(
    const imu_debug_arm_coordinator_t *coordinator)
{
    return coordinator != NULL &&
           coordinator->state == IMU_DEBUG_ARM_COORDINATOR_WAIT_ACK;
}

void imu_debug_arm_record_write(volatile imu_debug_arm_record_t *record,
                                uint32_t session_id,
                                uint32_t duration_ms)
{
    if (record == NULL || session_id == 0u ||
        duration_ms < IMU_DEBUG_ARM_MIN_DURATION_MS ||
        duration_ms > IMU_DEBUG_ARM_MAX_DURATION_MS) {
        return;
    }

    /* Invalidate first so a reset during the update cannot arm a torn record. */
    record->magic = 0u;
    record->command = IMU_DEBUG_ARM_COMMAND;
    record->command_inverse = ~IMU_DEBUG_ARM_COMMAND;
    record->session_id = session_id;
    record->session_id_inverse = ~session_id;
    record->duration_ms = duration_ms;
    record->duration_ms_inverse = ~duration_ms;
    record->magic_inverse = ~IMU_DEBUG_ARM_MAGIC;
    record->magic = IMU_DEBUG_ARM_MAGIC;
}

bool imu_debug_arm_record_consume(volatile imu_debug_arm_record_t *record,
                                  uint32_t *session_id,
                                  uint32_t *duration_ms)
{
    uint32_t captured_magic;
    uint32_t captured_command;
    uint32_t captured_session;
    uint32_t captured_duration;
    bool valid;

    if (record == NULL || session_id == NULL || duration_ms == NULL) {
        return false;
    }

    captured_magic = record->magic;
    captured_command = record->command;
    captured_session = record->session_id;
    captured_duration = record->duration_ms;
    valid =
        record->magic_inverse == ~captured_magic &&
        captured_magic == IMU_DEBUG_ARM_MAGIC &&
        record->command_inverse == ~captured_command &&
        captured_command == IMU_DEBUG_ARM_COMMAND &&
        record->session_id_inverse == ~captured_session &&
        record->duration_ms_inverse == ~captured_duration &&
        captured_session != 0u &&
        captured_duration >= IMU_DEBUG_ARM_MIN_DURATION_MS &&
        captured_duration <= IMU_DEBUG_ARM_MAX_DURATION_MS;

    /* A valid or corrupt request is always one-shot. */
    record_clear(record);
    if (!valid) {
        *session_id = 0u;
        *duration_ms = 0u;
        return false;
    }

    *session_id = captured_session;
    *duration_ms = captured_duration;
    return true;
}

void imu_debug_arm_retained_write(uint32_t session_id, uint32_t duration_ms)
{
    imu_debug_arm_record_write(
        &retained_arm_record, session_id, duration_ms);
}

bool imu_debug_arm_retained_consume(uint32_t *session_id,
                                    uint32_t *duration_ms)
{
    return imu_debug_arm_record_consume(
        &retained_arm_record, session_id, duration_ms);
}
