/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Deterministic host model of the STM32C5 Q1.31 CORDIC interface.
 *
 * The ideal double-precision result is truncated to a 19-bit fractional grid.
 * This deliberately models the documented worst useful residual resolution
 * of the six-cycle peripheral, rather than the much more accurate host libm.
 */

#include "stm32_cordic_math_port.h"

#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define MODEL_PI 3.14159265358979323846264338327950288
#define MODEL_Q31_SCALE 2147483648.0
#define MODEL_RESIDUAL_BITS 12u
#define MODEL_RESIDUAL_MASK \
    ((UINT32_C(1) << MODEL_RESIDUAL_BITS) - UINT32_C(1))

static uint32_t model_csr;
static int32_t model_arguments[2];
static int32_t model_results[2];
static uint32_t model_argument_index;
static uint32_t model_result_index;
static bool model_ready;

static double q31_to_double(int32_t value)
{
    return (double)value / MODEL_Q31_SCALE;
}

static int32_t double_to_q31(double value)
{
    double scaled;
    int32_t raw;
    uint32_t quantized;

    if (value >= 1.0) {
        raw = INT32_MAX;
    } else if (value <= -1.0) {
        raw = INT32_MIN;
    } else {
        scaled = nearbyint(value * MODEL_Q31_SCALE);
        if (scaled >= (double)INT32_MAX) {
            raw = INT32_MAX;
        } else if (scaled <= (double)INT32_MIN) {
            raw = INT32_MIN;
        } else {
            raw = (int32_t)scaled;
        }
    }

    quantized = (uint32_t)raw & ~MODEL_RESIDUAL_MASK;
    return (int32_t)quantized;
}

static void calculate_result(void)
{
    const uint32_t function = model_csr & UINT32_C(0x0f);
    const double first = q31_to_double(model_arguments[0]);
    const double second = q31_to_double(model_arguments[1]);

    if (function == STM32C5_CORDIC_CSR_FUNCTION_COSINE) {
        const double angle = first * MODEL_PI;

        model_results[0] = double_to_q31(cos(angle) * second);
        model_results[1] = double_to_q31(sin(angle) * second);
    } else if (function == STM32C5_CORDIC_CSR_FUNCTION_PHASE) {
        model_results[0] =
            double_to_q31(atan2(second, first) / MODEL_PI);
        model_results[1] = double_to_q31(hypot(first, second));
    } else {
        model_results[0] = 0;
        model_results[1] = 0;
    }
    model_result_index = 0u;
    model_ready = true;
}

bool stm32_cordic_math_port_init(void)
{
    model_csr = 0u;
    model_arguments[0] = 0;
    model_arguments[1] = 0;
    model_results[0] = 0;
    model_results[1] = 0;
    model_argument_index = 0u;
    model_result_index = 0u;
    model_ready = false;
    return true;
}

bool stm32_cordic_math_port_in_isr(void)
{
    return false;
}

void stm32_cordic_math_port_write_csr(uint32_t value)
{
    model_csr = value;
    model_argument_index = 0u;
    model_result_index = 0u;
    model_ready = false;
}

void stm32_cordic_math_port_write_argument(int32_t value)
{
    if (model_argument_index >= 2u) {
        return;
    }
    model_arguments[model_argument_index++] = value;
    if (model_argument_index == 2u) {
        model_argument_index = 0u;
        calculate_result();
    }
}

uint32_t stm32_cordic_math_port_read_csr(void)
{
    return model_csr |
        (model_ready ? STM32C5_CORDIC_CSR_RESULT_READY : 0u);
}

int32_t stm32_cordic_math_port_read_result(void)
{
    if (!model_ready || model_result_index >= 2u) {
        return 0;
    }
    return model_results[model_result_index++];
}
