/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "imu_debug_arm.h"

static void require_true(bool condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static void require_action(imu_debug_arm_step_result_t result,
                           imu_debug_arm_action_t expected,
                           const char *message)
{
    require_true(result.action == expected, message);
}

static void test_ack_reset_coordinator(void)
{
    imu_debug_arm_coordinator_t coordinator;
    imu_debug_arm_step_result_t result;
    const uint32_t session_id = UINT32_C(0x55667788);
    const uint32_t duration_ms = UINT32_C(10000);

    memset(&coordinator, 0xa5, sizeof(coordinator));
    imu_debug_arm_coordinator_init(NULL);
    imu_debug_arm_coordinator_init(&coordinator);
    require_true(
        !imu_debug_arm_coordinator_active(&coordinator) &&
            !imu_debug_arm_coordinator_waiting_ack(&coordinator),
        "initialized coordinator is idle");
    require_true(
        !imu_debug_arm_coordinator_active(NULL) &&
            !imu_debug_arm_coordinator_waiting_ack(NULL),
        "null coordinator queries are inactive");
    require_action(
        imu_debug_arm_coordinator_step(
            &coordinator,
            0u,
            IMU_DEBUG_ARM_TX_IDLE,
            0u,
            1u,
            1u),
        IMU_DEBUG_ARM_ACTION_NONE,
        "idle coordinator has no action");
    require_true(
        !imu_debug_arm_coordinator_begin(
            NULL, 0u, session_id, duration_ms, 0u),
        "null coordinator cannot begin");
    require_true(
        !imu_debug_arm_coordinator_begin(
            &coordinator, 0u, 0u, duration_ms, 0u),
        "zero-session coordinator request rejected");
    require_true(
        !imu_debug_arm_coordinator_begin(
            &coordinator,
            0u,
            session_id,
            IMU_DEBUG_ARM_MIN_DURATION_MS - 1u,
            0u),
        "short coordinator duration rejected");
    require_true(
        !imu_debug_arm_coordinator_begin(
            &coordinator,
            0u,
            session_id,
            IMU_DEBUG_ARM_MAX_DURATION_MS + 1u,
            0u),
        "long coordinator duration rejected");

    require_true(
        imu_debug_arm_coordinator_begin(
            &coordinator, 41u, session_id, duration_ms, 100u),
        "coordinator accepts valid request");
    require_true(
        coordinator.expected_tx_generation == 42u &&
            imu_debug_arm_coordinator_waiting_ack(&coordinator),
        "coordinator binds exactly the next generation");
    require_true(
        !imu_debug_arm_coordinator_begin(
            &coordinator, 42u, session_id, duration_ms, 100u),
        "coordinator rejects overlapping request");

    result = imu_debug_arm_coordinator_step(
        &coordinator,
        41u,
        IMU_DEBUG_ARM_TX_COMPLETE,
        200u,
        500u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_NONE,
        "old completed generation cannot satisfy acknowledgement");
    result = imu_debug_arm_coordinator_step(
        &coordinator,
        42u,
        IMU_DEBUG_ARM_TX_BUSY,
        300u,
        500u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_NONE,
        "bound busy transfer remains pending");
    result = imu_debug_arm_coordinator_step(
        &coordinator,
        42u,
        IMU_DEBUG_ARM_TX_ABORTED,
        301u,
        500u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_CANCEL,
        "bound aborted transfer cancels request");
    require_true(
        !imu_debug_arm_coordinator_active(&coordinator),
        "aborted acknowledgement returns coordinator to idle");

    require_true(
        imu_debug_arm_coordinator_begin(
            &coordinator, 9u, session_id, duration_ms, 1000u),
        "coordinator begins generation-mismatch timeout case");
    result = imu_debug_arm_coordinator_step(
        &coordinator,
        9u,
        IMU_DEBUG_ARM_TX_COMPLETE,
        1499u,
        500u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_NONE,
        "generation mismatch waits for bounded acknowledgement window");
    result = imu_debug_arm_coordinator_step(
        &coordinator,
        11u,
        IMU_DEBUG_ARM_TX_COMPLETE,
        1500u,
        500u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_CANCEL,
        "generation mismatch cancels exactly at timeout");

    require_true(
        imu_debug_arm_coordinator_begin(
            &coordinator,
            0u,
            session_id,
            duration_ms,
            UINT32_MAX - 20u),
        "coordinator begins wrap-safe busy timeout case");
    result = imu_debug_arm_coordinator_step(
        &coordinator,
        1u,
        IMU_DEBUG_ARM_TX_BUSY,
        8u,
        30u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_NONE,
        "busy acknowledgement timeout is wrap-safe before boundary");
    result = imu_debug_arm_coordinator_step(
        &coordinator,
        1u,
        IMU_DEBUG_ARM_TX_BUSY,
        9u,
        30u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_CANCEL,
        "busy acknowledgement timeout is wrap-safe at boundary");

    require_true(
        imu_debug_arm_coordinator_begin(
            &coordinator,
            UINT32_MAX,
            session_id,
            duration_ms,
            2000u),
        "coordinator begins generation-wrap completion case");
    require_true(
        coordinator.expected_tx_generation == 1u,
        "coordinator expected generation skips zero");
    result = imu_debug_arm_coordinator_step(
        &coordinator,
        1u,
        IMU_DEBUG_ARM_TX_COMPLETE,
        2001u,
        500u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_COMMIT,
        "exact completed generation commits retained request");
    require_true(
        result.session_id == session_id &&
            result.duration_ms == duration_ms &&
            imu_debug_arm_coordinator_active(&coordinator) &&
            !imu_debug_arm_coordinator_waiting_ack(&coordinator),
        "commit carries payload and enters reset delay");
    result = imu_debug_arm_coordinator_step(
        &coordinator,
        2u,
        IMU_DEBUG_ARM_TX_ABORTED,
        2100u,
        500u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_NONE,
        "reset delay ignores later transfer state before boundary");
    result = imu_debug_arm_coordinator_step(
        &coordinator,
        2u,
        IMU_DEBUG_ARM_TX_ABORTED,
        2101u,
        500u,
        100u);
    require_action(
        result, IMU_DEBUG_ARM_ACTION_RESET,
        "reset becomes due exactly at configured delay");
    require_true(
        !imu_debug_arm_coordinator_active(&coordinator),
        "reset action is one-shot");
    require_action(
        imu_debug_arm_coordinator_step(
            NULL,
            0u,
            IMU_DEBUG_ARM_TX_IDLE,
            0u,
            1u,
            1u),
        IMU_DEBUG_ARM_ACTION_CANCEL,
        "null coordinator fails closed");
}

int main(void)
{
    imu_debug_arm_record_t record;
    uint32_t session = 0u;
    uint32_t duration = 0u;
    const uint32_t expected_session = UINT32_C(0x10203040);
    const uint32_t expected_duration = UINT32_C(60000);
    const uint32_t guard =
        expected_session ^ expected_duration ^ IMU_DEBUG_ARM_GUARD_XOR;

    require_true(
        imu_debug_arm_expected_tx_generation(0u) == 1u,
        "first accepted transfer generation is one");
    require_true(
        imu_debug_arm_expected_tx_generation(41u) == 42u,
        "ordinary transfer generation increments");
    require_true(
        imu_debug_arm_expected_tx_generation(UINT32_MAX) == 1u,
        "transfer generation wrap skips zero");

    require_true(
        imu_debug_arm_parameters_valid(
            expected_session,
            expected_duration,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "valid arm parameters");
    require_true(
        !imu_debug_arm_parameters_valid(
            0u, expected_duration, guard, IMU_DEBUG_ARM_COMMAND),
        "zero session rejected");
    require_true(
        !imu_debug_arm_parameters_valid(
            expected_session,
            IMU_DEBUG_ARM_MIN_DURATION_MS - 1u,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "short duration rejected");
    require_true(
        !imu_debug_arm_parameters_valid(
            expected_session,
            expected_duration,
            guard ^ 1u,
            IMU_DEBUG_ARM_COMMAND),
        "bad guard rejected");
    require_true(
        !imu_debug_arm_parameters_valid(
            expected_session,
            IMU_DEBUG_ARM_MAX_DURATION_MS + 1u,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "long duration rejected");
    require_true(
        !imu_debug_arm_parameters_valid(
            expected_session,
            expected_duration,
            guard,
            IMU_DEBUG_ARM_COMMAND ^ 1u),
        "bad command rejected");
    require_true(
        imu_debug_arm_dxl_request_valid(
            1u,
            1u,
            IMU_DEBUG_ARM_REQUIRED_STATUS_RETURN_LEVEL,
            IMU_DEBUG_ARM_REQUIRED_BAUD,
            0u,
            0u,
            expected_session,
            expected_duration,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "unicast request with WRITE acknowledgement accepted");
    require_true(
        !imu_debug_arm_dxl_request_valid(
            253u,
            253u,
            IMU_DEBUG_ARM_REQUIRED_STATUS_RETURN_LEVEL,
            IMU_DEBUG_ARM_REQUIRED_BAUD,
            0u,
            0u,
            expected_session,
            expected_duration,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "reserved device id rejected");
    require_true(
        !imu_debug_arm_dxl_request_valid(
            254u,
            1u,
            IMU_DEBUG_ARM_REQUIRED_STATUS_RETURN_LEVEL,
            IMU_DEBUG_ARM_REQUIRED_BAUD,
            0u,
            0u,
            expected_session,
            expected_duration,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "broadcast request rejected");
    require_true(
        !imu_debug_arm_dxl_request_valid(
            1u,
            1u,
            1u,
            IMU_DEBUG_ARM_REQUIRED_BAUD,
            0u,
            0u,
            expected_session,
            expected_duration,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "request without WRITE acknowledgement rejected");
    require_true(
        !imu_debug_arm_dxl_request_valid(
            1u,
            1u,
            IMU_DEBUG_ARM_REQUIRED_STATUS_RETURN_LEVEL,
            3000000u,
            0u,
            0u,
            expected_session,
            expected_duration,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "request at wrong baud rejected");
    require_true(
        !imu_debug_arm_dxl_request_valid(
            1u,
            1u,
            IMU_DEBUG_ARM_REQUIRED_STATUS_RETURN_LEVEL,
            IMU_DEBUG_ARM_REQUIRED_BAUD,
            2u,
            0u,
            expected_session,
            expected_duration,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "request with delayed acknowledgement rejected");
    require_true(
        !imu_debug_arm_dxl_request_valid(
            1u,
            1u,
            IMU_DEBUG_ARM_REQUIRED_STATUS_RETURN_LEVEL,
            IMU_DEBUG_ARM_REQUIRED_BAUD,
            0u,
            0x80u,
            expected_session,
            expected_duration,
            guard,
            IMU_DEBUG_ARM_COMMAND),
        "request with hardware alert rejected");

    test_ack_reset_coordinator();

    memset(&record, 0xa5, sizeof(record));
    imu_debug_arm_record_write(
        &record, expected_session, expected_duration);
    require_true(
        imu_debug_arm_record_consume(&record, &session, &duration),
        "valid retained record consumed");
    require_true(session == expected_session, "session retained");
    require_true(duration == expected_duration, "duration retained");
    require_true(record.magic == 0u, "record cleared on consume");
    require_true(
        !imu_debug_arm_record_consume(&record, &session, &duration),
        "record is one-shot");

    imu_debug_arm_record_write(NULL, expected_session, expected_duration);
    memset(&record, 0xa5, sizeof(record));
    imu_debug_arm_record_write(&record, 0u, expected_duration);
    require_true(
        record.magic == UINT32_C(0xa5a5a5a5),
        "zero-session record write is ignored");
    imu_debug_arm_record_write(
        &record, expected_session, IMU_DEBUG_ARM_MIN_DURATION_MS - 1u);
    require_true(
        record.magic == UINT32_C(0xa5a5a5a5),
        "short-duration record write is ignored");
    imu_debug_arm_record_write(
        &record, expected_session, IMU_DEBUG_ARM_MAX_DURATION_MS + 1u);
    require_true(
        record.magic == UINT32_C(0xa5a5a5a5),
        "long-duration record write is ignored");
    require_true(
        !imu_debug_arm_record_consume(NULL, &session, &duration) &&
            !imu_debug_arm_record_consume(&record, NULL, &duration) &&
            !imu_debug_arm_record_consume(&record, &session, NULL),
        "null retained-record arguments rejected");

    imu_debug_arm_record_write(
        &record, expected_session, expected_duration);
    record.duration_ms_inverse ^= 1u;
    require_true(
        !imu_debug_arm_record_consume(&record, &session, &duration),
        "torn record rejected");
    require_true(session == 0u && duration == 0u,
                 "rejected outputs cleared");

    imu_debug_arm_record_write(
        &record, expected_session, expected_duration);
    record.magic = IMU_DEBUG_ARM_MAGIC ^ 1u;
    record.magic_inverse = ~record.magic;
    require_true(
        !imu_debug_arm_record_consume(&record, &session, &duration),
        "wrong committed magic rejected");

    imu_debug_arm_record_write(
        &record, expected_session, expected_duration);
    record.command_inverse ^= 1u;
    require_true(
        !imu_debug_arm_record_consume(&record, &session, &duration),
        "torn command rejected");

    imu_debug_arm_record_write(
        &record, expected_session, expected_duration);
    record.command ^= 1u;
    record.command_inverse = ~record.command;
    require_true(
        !imu_debug_arm_record_consume(&record, &session, &duration),
        "wrong command rejected");

    imu_debug_arm_record_write(
        &record, expected_session, expected_duration);
    record.session_id_inverse ^= 1u;
    require_true(
        !imu_debug_arm_record_consume(&record, &session, &duration),
        "torn session rejected");

    imu_debug_arm_record_write(
        &record, expected_session, expected_duration);
    record.session_id = 0u;
    record.session_id_inverse = ~record.session_id;
    require_true(
        !imu_debug_arm_record_consume(&record, &session, &duration),
        "zero retained session rejected");

    imu_debug_arm_record_write(
        &record, expected_session, expected_duration);
    record.duration_ms = IMU_DEBUG_ARM_MIN_DURATION_MS - 1u;
    record.duration_ms_inverse = ~record.duration_ms;
    require_true(
        !imu_debug_arm_record_consume(&record, &session, &duration),
        "short retained duration rejected");

    imu_debug_arm_record_write(
        &record, expected_session, expected_duration);
    record.duration_ms = IMU_DEBUG_ARM_MAX_DURATION_MS + 1u;
    record.duration_ms_inverse = ~record.duration_ms;
    require_true(
        !imu_debug_arm_record_consume(&record, &session, &duration),
        "long retained duration rejected");

    imu_debug_arm_retained_write(expected_session, expected_duration);
    require_true(
        imu_debug_arm_retained_consume(&session, &duration) &&
            session == expected_session &&
            duration == expected_duration,
        "retained wrapper round trip");

    puts("imu debug arm tests passed");
    return 0;
}
