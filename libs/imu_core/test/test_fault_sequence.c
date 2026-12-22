/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Deterministic HAL-free backend/fault-sequence fixture.
 */

#include "imu_core.h"

#include <string.h>

#include "test_cases.h"
#include "test_support.h"

typedef enum {
    FAKE_EVENT_GOOD = 0,
    FAKE_EVENT_DUPLICATE,
    FAKE_EVENT_FIFO_GAP,
    FAKE_EVENT_SENSOR_RESET,
    FAKE_EVENT_TIMESTAMP_INVALID,
    FAKE_EVENT_REGISTER_CORRUPTION,
    FAKE_EVENT_DMA_ERROR,
    FAKE_EVENT_FIFO_OVERFLOW
} fake_event_t;

typedef struct {
    imu_tick_unwrapper_t unwrapper;
    imu_preintegrator_t integrator;
    imu_health_monitor_t health;
    uint32_t raw_tick;
    uint64_t mcu_time_us;
    uint32_t event_mask;
    uint32_t invalid_increment_count;
    uint32_t valid_increment_count;
} fake_backend_t;

static imu_sample_t fake_sample(const fake_backend_t *backend,
                                uint64_t unwrapped_tick)
{
    imu_sample_t sample;

    (void)memset(&sample, 0, sizeof(sample));
    sample.sequence = backend->raw_tick;
    sample.sensor_tick = backend->raw_tick;
    sample.sensor_time_ticks = unwrapped_tick;
    sample.mcu_time_us = backend->mcu_time_us;
    sample.gyro_rad_s = imu_vec3f(0.1f, -0.2f, 0.3f);
    sample.accel_m_s2 =
        imu_vec3f(0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2);
    sample.temperature_c = 25.0f;
    sample.valid = IMU_VALID_SEQUENCE |
                   IMU_VALID_SENSOR_TICK |
                   IMU_VALID_SENSOR_TIME |
                   IMU_VALID_MCU_TIME |
                   IMU_VALID_GYRO |
                   IMU_VALID_ACCEL |
                   IMU_VALID_TEMPERATURE;
    return sample;
}

static imu_health_input_t fake_health_input(uint64_t now_us)
{
    imu_health_input_t input;

    (void)memset(&input, 0, sizeof(input));
    input.now_us = now_us;
    input.validity = IMU_VALID_GYRO |
                     IMU_VALID_ACCEL |
                     IMU_VALID_SENSOR_TIME;
    input.self_test_started = true;
    input.self_test_passed = true;
    input.alignment_complete = true;
    input.recovery_complete = true;
    return input;
}

static void fake_backend_init(fake_backend_t *backend)
{
    const imu_preintegrator_config_t preintegrator_config = {
        0.001f,
        0.0005f,
        0.0025f,
        0.010f,
        8u
    };
    const imu_health_config_t health_config = {
        IMU_VALID_GYRO | IMU_VALID_ACCEL | IMU_VALID_SENSOR_TIME,
        UINT32_MAX,
        UINT32_MAX,
        0u,
        1u,
        1u,
        1u,
        0u,
        0u,
        0u,
        0u,
        0u,
        false
    };
    imu_health_input_t input;

    (void)memset(backend, 0, sizeof(*backend));
    backend->raw_tick = 100u;
    backend->mcu_time_us = 1000u;
    imu_tick_unwrapper_init(&backend->unwrapper, 2u);
    TEST_CHECK(imu_preintegrator_init(&backend->integrator,
                                      &preintegrator_config));
    TEST_CHECK(imu_health_init(&backend->health, &health_config, 0u));

    input = fake_health_input(1u);
    input.start_requested = true;
    TEST_CHECK(imu_health_update(&backend->health, &input) ==
               IMU_HEALTH_SELF_TEST);
    input = fake_health_input(2u);
    input.self_test_complete = true;
    TEST_CHECK(imu_health_update(&backend->health, &input) ==
               IMU_HEALTH_ALIGNING);
    input = fake_health_input(3u);
    TEST_CHECK(imu_health_update(&backend->health, &input) ==
               IMU_HEALTH_RUNNING);
}

static imu_health_state_t fake_backend_step(fake_backend_t *backend,
                                            fake_event_t event,
                                            imu_tick_update_t *tick_result)
{
    imu_sample_t sample;
    imu_increment_t increment;
    imu_health_input_t health_input;
    imu_tick_update_t update;
    imu_preintegrator_push_result_t push_result;
    uint64_t unwrapped_tick = 0u;
    bool deliver_sample = true;
    bool reset_after_event = false;

    backend->event_mask |= UINT32_C(1) << (uint32_t)event;
    backend->mcu_time_us += 1000u;
    health_input = fake_health_input(backend->mcu_time_us);

    switch (event) {
    case FAKE_EVENT_GOOD:
        backend->raw_tick++;
        break;
    case FAKE_EVENT_DUPLICATE:
        health_input.active_faults |= IMU_FAULT_TIMESTAMP;
        break;
    case FAKE_EVENT_FIFO_GAP:
        backend->raw_tick += 5u;
        health_input.active_faults |= IMU_FAULT_FIFO_GAP;
        break;
    case FAKE_EVENT_SENSOR_RESET:
        backend->raw_tick = 0u;
        health_input.active_faults |= IMU_FAULT_TIMESTAMP;
        reset_after_event = true;
        break;
    case FAKE_EVENT_TIMESTAMP_INVALID:
        backend->raw_tick++;
        health_input.active_faults |= IMU_FAULT_TIMESTAMP;
        health_input.validity &= ~IMU_VALID_SENSOR_TIME;
        break;
    case FAKE_EVENT_REGISTER_CORRUPTION:
        backend->raw_tick++;
        health_input.active_faults |= IMU_FAULT_INTERNAL;
        break;
    case FAKE_EVENT_DMA_ERROR:
        health_input.active_faults |= IMU_FAULT_COMMUNICATION;
        health_input.validity = 0u;
        deliver_sample = false;
        break;
    case FAKE_EVENT_FIFO_OVERFLOW:
        backend->raw_tick += 5u;
        health_input.active_faults |= IMU_FAULT_FIFO_OVERFLOW;
        break;
    default:
        health_input.active_faults |= IMU_FAULT_INTERNAL;
        deliver_sample = false;
        break;
    }

    update = imu_tick_unwrapper_update(&backend->unwrapper,
                                       backend->raw_tick,
                                       &unwrapped_tick);
    if (tick_result != NULL) {
        *tick_result = update;
    }

    sample = fake_sample(backend, unwrapped_tick);
    if (event == FAKE_EVENT_FIFO_GAP) {
        sample.flags |= IMU_SAMPLE_FLAG_FIFO_GAP;
    } else if (event == FAKE_EVENT_FIFO_OVERFLOW) {
        sample.flags |= IMU_SAMPLE_FLAG_FIFO_OVERFLOW;
    } else if (event == FAKE_EVENT_TIMESTAMP_INVALID) {
        sample.valid &= ~IMU_VALID_SENSOR_TIME;
    }

    if ((event == FAKE_EVENT_DUPLICATE) ||
        (event == FAKE_EVENT_SENSOR_RESET)) {
        /*
         * Feed the rejected endpoint to the pure preintegrator so the test
         * proves it cannot silently bridge either discontinuity.
         */
        sample.sensor_time_ticks =
            backend->unwrapper.unwrapped_tick;
        push_result = imu_preintegrator_push(&backend->integrator, &sample);
        TEST_CHECK(push_result == IMU_PREINTEGRATOR_GAP);
    } else if (deliver_sample && imu_tick_update_is_accepted(update)) {
        push_result = imu_preintegrator_push(&backend->integrator, &sample);
        if ((event == FAKE_EVENT_FIFO_GAP) ||
            (event == FAKE_EVENT_FIFO_OVERFLOW) ||
            (event == FAKE_EVENT_TIMESTAMP_INVALID)) {
            TEST_CHECK(push_result == IMU_PREINTEGRATOR_GAP);
        }
    } else if (!deliver_sample) {
        sample.valid = 0u;
        push_result = imu_preintegrator_push(&backend->integrator, &sample);
        TEST_CHECK(push_result == IMU_PREINTEGRATOR_GAP);
    }

    if (imu_preintegrator_take(&backend->integrator, &increment)) {
        if ((increment.valid &
             (IMU_VALID_DELTA_ANGLE | IMU_VALID_DELTA_VELOCITY)) ==
            (IMU_VALID_DELTA_ANGLE | IMU_VALID_DELTA_VELOCITY)) {
            backend->valid_increment_count++;
        } else {
            backend->invalid_increment_count++;
        }
    }

    if (reset_after_event) {
        imu_tick_unwrapper_init(&backend->unwrapper, 2u);
        (void)imu_tick_unwrapper_update(&backend->unwrapper,
                                         backend->raw_tick,
                                         NULL);
        imu_preintegrator_reset(&backend->integrator);
    }

    return imu_health_update(&backend->health, &health_input);
}

static void fake_recover(fake_backend_t *backend)
{
    imu_tick_update_t update;

    TEST_CHECK(fake_backend_step(backend,
                                 FAKE_EVENT_GOOD,
                                 &update) == IMU_HEALTH_RECOVERING);
    TEST_CHECK(imu_tick_update_is_accepted(update));
    TEST_CHECK(fake_backend_step(backend,
                                 FAKE_EVENT_GOOD,
                                 &update) == IMU_HEALTH_RUNNING);
    TEST_CHECK(imu_tick_update_is_accepted(update));
}

void test_fault_sequence(void)
{
    static const fake_event_t faults[] = {
        FAKE_EVENT_DUPLICATE,
        FAKE_EVENT_FIFO_GAP,
        FAKE_EVENT_SENSOR_RESET,
        FAKE_EVENT_TIMESTAMP_INVALID,
        FAKE_EVENT_REGISTER_CORRUPTION,
        FAKE_EVENT_DMA_ERROR,
        FAKE_EVENT_FIFO_OVERFLOW
    };
    fake_backend_t backend;
    imu_tick_update_t update;
    size_t index;

    fake_backend_init(&backend);
    TEST_CHECK(fake_backend_step(&backend,
                                 FAKE_EVENT_GOOD,
                                 &update) == IMU_HEALTH_RUNNING);
    TEST_CHECK(update == IMU_TICK_FIRST);
    TEST_CHECK(fake_backend_step(&backend,
                                 FAKE_EVENT_GOOD,
                                 &update) == IMU_HEALTH_RUNNING);
    TEST_CHECK(update == IMU_TICK_ADVANCED);

    for (index = 0u; index < (sizeof(faults) / sizeof(faults[0])); index++) {
        TEST_CHECK(fake_backend_step(&backend,
                                     faults[index],
                                     &update) == IMU_HEALTH_DEGRADED);
        if (faults[index] == FAKE_EVENT_DUPLICATE) {
            TEST_CHECK(update == IMU_TICK_DUPLICATE);
        } else if (faults[index] == FAKE_EVENT_FIFO_GAP) {
            TEST_CHECK(update == IMU_TICK_GAP);
        } else if (faults[index] == FAKE_EVENT_SENSOR_RESET) {
            TEST_CHECK(update == IMU_TICK_BACKWARD);
        } else if (faults[index] == FAKE_EVENT_FIFO_OVERFLOW) {
            TEST_CHECK(update == IMU_TICK_GAP);
        }
        fake_recover(&backend);
    }

    TEST_CHECK(backend.health.state == IMU_HEALTH_RUNNING);
    TEST_CHECK(backend.health.recovery_attempts ==
               (uint32_t)(sizeof(faults) / sizeof(faults[0])));
    TEST_CHECK(backend.invalid_increment_count >= 6u);
    TEST_CHECK(backend.valid_increment_count > 0u);
    TEST_CHECK((backend.health.latched_faults &
                (IMU_FAULT_TIMESTAMP |
                 IMU_FAULT_INTERNAL |
                 IMU_FAULT_COMMUNICATION |
                 IMU_FAULT_FIFO_OVERFLOW |
                 IMU_FAULT_FIFO_GAP)) ==
               (IMU_FAULT_TIMESTAMP |
                IMU_FAULT_INTERNAL |
                IMU_FAULT_COMMUNICATION |
                IMU_FAULT_FIFO_OVERFLOW |
                IMU_FAULT_FIFO_GAP));
    TEST_CHECK((backend.event_mask &
                (UINT32_C(1) << FAKE_EVENT_DUPLICATE)) != 0u);
    TEST_CHECK((backend.event_mask &
                (UINT32_C(1) << FAKE_EVENT_FIFO_GAP)) != 0u);
    TEST_CHECK((backend.event_mask &
                (UINT32_C(1) << FAKE_EVENT_SENSOR_RESET)) != 0u);
    TEST_CHECK((backend.event_mask &
                (UINT32_C(1) << FAKE_EVENT_TIMESTAMP_INVALID)) != 0u);
    TEST_CHECK((backend.event_mask &
                (UINT32_C(1) << FAKE_EVENT_REGISTER_CORRUPTION)) != 0u);
    TEST_CHECK((backend.event_mask &
                (UINT32_C(1) << FAKE_EVENT_DMA_ERROR)) != 0u);
    TEST_CHECK((backend.event_mask &
                (UINT32_C(1) << FAKE_EVENT_FIFO_OVERFLOW)) != 0u);
}
