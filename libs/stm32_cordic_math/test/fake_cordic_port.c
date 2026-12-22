/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "fake_cordic_port.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "stm32_cordic_math.h"
#include "stm32_cordic_math_port.h"

#define FAKE_PI 3.14159265358979323846264338327950288
#define FAKE_Q31_SCALE 2147483648.0

static fake_cordic_port_state_t fake_state;
static uint32_t active_csr;
static int32_t arguments[2];
static int32_t results[2];
static uint32_t argument_index;
static uint32_t result_index;
static bool result_ready;

static double q31_to_double(int32_t value)
{
    return (double)value / FAKE_Q31_SCALE;
}

static int32_t double_to_q31(double value)
{
    double scaled;

    if (value >= 1.0) {
        return INT32_MAX;
    }
    if (value <= -1.0) {
        return INT32_MIN;
    }
    scaled = nearbyint(value * FAKE_Q31_SCALE);
    if (scaled > (double)INT32_MAX) {
        return INT32_MAX;
    }
    if (scaled < (double)INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)scaled;
}

static void calculate_result(void)
{
    const uint32_t function = active_csr & UINT32_C(0x0f);
    const double first = q31_to_double(arguments[0]);
    const double second = q31_to_double(arguments[1]);

    if (function == STM32C5_CORDIC_CSR_FUNCTION_COSINE) {
        const double angle = first * FAKE_PI;

        results[0] = double_to_q31(cos(angle) * second);
        results[1] = double_to_q31(sin(angle) * second);
    } else if (function == STM32C5_CORDIC_CSR_FUNCTION_PHASE) {
        results[0] = double_to_q31(
            (fake_state.swap_phase_arguments ?
                atan2(first, second) :
                atan2(second, first)) /
            FAKE_PI);
        results[1] = double_to_q31(hypot(first, second));
    } else {
        ++fake_state.contract_violation_count;
        results[0] = 0;
        results[1] = 0;
    }

    if (fake_state.corrupt_result) {
        results[0] ^= INT32_C(0x10000000);
    }
    result_index = 0u;
    fake_state.poll_count = 0u;
    result_ready = false;
    ++fake_state.transaction_count;
}

void fake_cordic_port_reset(void)
{
    memset(&fake_state, 0, sizeof(fake_state));
    fake_state.init_ok = true;
    memset(arguments, 0, sizeof(arguments));
    memset(results, 0, sizeof(results));
    active_csr = 0u;
    argument_index = 0u;
    result_index = 0u;
    result_ready = false;
}

fake_cordic_port_state_t *fake_cordic_port_state(void)
{
    return &fake_state;
}

bool stm32_cordic_math_port_init(void)
{
    ++fake_state.init_count;
    return fake_state.init_ok;
}

bool stm32_cordic_math_port_in_isr(void)
{
    return fake_state.in_isr;
}

void stm32_cordic_math_port_write_csr(uint32_t value)
{
    const bool valid =
        value == STM32C5_CORDIC_CSR_Q31_COS_SIN ||
        value == STM32C5_CORDIC_CSR_Q31_PHASE_MODULUS;
    const uint32_t function = value & UINT32_C(0x0f);

    if (!valid || argument_index != 0u ||
        (result_index != 0u && result_index != 2u)) {
        ++fake_state.contract_violation_count;
    }
    if (fake_state.previous_function ==
            STM32C5_CORDIC_CSR_FUNCTION_PHASE &&
        function == STM32C5_CORDIC_CSR_FUNCTION_COSINE) {
        fake_state.saw_phase_to_cosine_transition = true;
    }
    fake_state.previous_function = function;
    active_csr = value;
    argument_index = 0u;
    result_index = 0u;
    result_ready = false;
    ++fake_state.csr_write_count;
}

void stm32_cordic_math_port_write_argument(int32_t value)
{
    if (argument_index >= 2u) {
        ++fake_state.contract_violation_count;
        return;
    }
    arguments[argument_index++] = value;
    ++fake_state.argument_write_count;
    if (argument_index == 2u) {
        fake_state.last_second_argument = value;
        argument_index = 0u;
        calculate_result();
    }
}

uint32_t stm32_cordic_math_port_read_csr(void)
{
    if (fake_state.reenter_on_csr_read &&
        !fake_state.reenter_attempted) {
        float sine;
        float cosine;

        fake_state.reenter_attempted = true;
        fake_state.reenter_result =
            stm32_cordic_math_sincosf(0.25f, &sine, &cosine);
    }
    if (fake_state.never_ready) {
        ++fake_state.poll_count;
        return active_csr;
    }
    if (fake_state.poll_count++ >= fake_state.ready_after_polls) {
        result_ready = true;
    }
    return active_csr |
        (result_ready ? STM32C5_CORDIC_CSR_RESULT_READY : 0u);
}

int32_t stm32_cordic_math_port_read_result(void)
{
    if (!result_ready || result_index >= 2u) {
        ++fake_state.contract_violation_count;
        return 0;
    }
    ++fake_state.result_read_count;
    return results[result_index++];
}
