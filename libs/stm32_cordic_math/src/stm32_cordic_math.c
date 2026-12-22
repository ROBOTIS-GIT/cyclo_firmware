/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "stm32_cordic_math.h"

#include <float.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "stm32_cordic_math_port.h"

#define STM32C5_CORDIC_PI_F 3.14159265358979323846f
#define STM32C5_CORDIC_HALF_PI_F 1.57079632679489661923f
#define STM32C5_CORDIC_INV_PI_F 0.31830988618379067154f
#define STM32C5_CORDIC_Q31_SCALE_F 2147483648.0f
#define STM32C5_CORDIC_Q31_TO_FLOAT_F 4.656612873077392578125e-10f
#define STM32C5_CORDIC_SMALL_ANGLE_RAD 0.05f
#define STM32C5_CORDIC_PHASE_AXIS_RATIO_F 4.0e-6f
#define STM32C5_CORDIC_ACOS_ENDPOINT_U 0.0625f
#define STM32C5_CORDIC_SELF_TEST_TOLERANCE 8.0e-6f
#define STM32C5_CORDIC_POLL_LIMIT 128u

typedef struct {
    stm32_cordic_math_state_t state;
    stm32_cordic_math_fault_t first_fault;
    uint32_t fault_count;
    uint32_t request_count;
    uint32_t hardware_transaction_count;
    bool busy;
} stm32_cordic_math_context_t;

static stm32_cordic_math_context_t cordic_math;

static void saturating_increment(uint32_t *value)
{
    if (value != NULL && *value != UINT32_MAX) {
        ++(*value);
    }
}

static bool latch_fault(stm32_cordic_math_fault_t fault)
{
    if (cordic_math.first_fault == STM32C5_CORDIC_MATH_FAULT_NONE) {
        cordic_math.first_fault = fault;
    }
    saturating_increment(&cordic_math.fault_count);
    cordic_math.busy = false;
    cordic_math.state = STM32C5_CORDIC_MATH_FAILED;
    return false;
}

static bool begin_request(void)
{
    if (cordic_math.state == STM32C5_CORDIC_MATH_UNINITIALIZED) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_NOT_INITIALIZED);
    }
    if (cordic_math.state != STM32C5_CORDIC_MATH_READY) {
        return false;
    }
    if (stm32_cordic_math_port_in_isr()) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_ISR_CONTEXT);
    }
    if (cordic_math.busy) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_REENTRANT);
    }

    cordic_math.busy = true;
    saturating_increment(&cordic_math.request_count);
    return true;
}

static void finish_request(void)
{
    cordic_math.busy = false;
}

static int32_t unit_float_to_q31(float value)
{
    if (value >= 1.0f) {
        return INT32_MAX;
    }
    if (value <= -1.0f) {
        return INT32_MIN;
    }
    return (int32_t)(value * STM32C5_CORDIC_Q31_SCALE_F);
}

static float q31_to_float(int32_t value)
{
    return (float)value * STM32C5_CORDIC_Q31_TO_FLOAT_F;
}

static bool execute_pair(
    uint32_t csr,
    int32_t argument_1,
    int32_t argument_2,
    int32_t *result_1,
    int32_t *result_2)
{
    uint32_t poll;

    /*
     * Assign the complete CSR on every transaction. In particular, this
     * clears IEN/DMA and prevents state retained by a preceding function from
     * changing the number, width, or interpretation of arguments/results.
     */
    stm32_cordic_math_port_write_csr(csr);
    stm32_cordic_math_port_write_argument(argument_1);
    stm32_cordic_math_port_write_argument(argument_2);

    for (poll = 0u; poll < STM32C5_CORDIC_POLL_LIMIT; ++poll) {
        if ((stm32_cordic_math_port_read_csr() &
             STM32C5_CORDIC_CSR_RESULT_READY) != 0u) {
            /*
             * Fail closed if the single-owner state changed unexpectedly.
             * This is a misuse/consistency check, not synchronization; the API
             * contract forbids concurrent or preempting callers.
             */
            if (cordic_math.state != STM32C5_CORDIC_MATH_READY ||
                !cordic_math.busy) {
                return false;
            }
            *result_1 = stm32_cordic_math_port_read_result();
            *result_2 = stm32_cordic_math_port_read_result();
            saturating_increment(&cordic_math.hardware_transaction_count);
            return true;
        }
    }

    return latch_fault(STM32C5_CORDIC_MATH_FAULT_TIMEOUT);
}

static void small_angle_sincos(float angle_rad, float *sine, float *cosine)
{
    const float angle_squared = angle_rad * angle_rad;

    *sine = angle_rad *
        (1.0f + angle_squared *
         (-1.0f / 6.0f + angle_squared / 120.0f));
    *cosine = 1.0f + angle_squared *
        (-0.5f + angle_squared / 24.0f);
}

static bool phase_scaled(
    float x,
    float y,
    float *angle_rad,
    float *modulus)
{
    int32_t phase_q31;
    int32_t modulus_q31;

    if (!execute_pair(
            STM32C5_CORDIC_CSR_Q31_PHASE_MODULUS,
            unit_float_to_q31(x),
            unit_float_to_q31(y),
            &phase_q31,
            &modulus_q31)) {
        return false;
    }
    if (modulus_q31 < 0) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_INVALID_RESULT);
    }

    *angle_rad =
        q31_to_float(phase_q31) * STM32C5_CORDIC_PI_F;
    if (modulus != NULL) {
        *modulus = q31_to_float(modulus_q31);
    }
    if (!isfinite(*angle_rad) ||
        (modulus != NULL && !isfinite(*modulus))) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_INVALID_RESULT);
    }
    return true;
}

bool stm32_cordic_math_sincosf(
    float angle_rad,
    float *sine,
    float *cosine)
{
    int32_t cosine_q31;
    int32_t sine_q31;

    if (!begin_request()) {
        return false;
    }
    if (sine == NULL || cosine == NULL || sine == cosine) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_INVALID_ARGUMENT);
    }
    if (!isfinite(angle_rad)) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_NONFINITE);
    }
    if (angle_rad < -STM32C5_CORDIC_PI_F ||
        angle_rad > STM32C5_CORDIC_PI_F) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_DOMAIN);
    }

    if (fabsf(angle_rad) <= STM32C5_CORDIC_SMALL_ANGLE_RAD) {
        small_angle_sincos(angle_rad, sine, cosine);
        finish_request();
        return true;
    }

    /*
     * Cosine/sine is a two-argument STM32 CORDIC function. Always write the
     * documented +1 modulus, including immediately after PHASE; omitting it
     * reuses stale ARG2 and produces plausible but incorrect results.
     */
    if (!execute_pair(
            STM32C5_CORDIC_CSR_Q31_COS_SIN,
            unit_float_to_q31(
                angle_rad * STM32C5_CORDIC_INV_PI_F),
            STM32C5_CORDIC_Q31_POSITIVE_ONE,
            &cosine_q31,
            &sine_q31)) {
        return false;
    }

    *cosine = q31_to_float(cosine_q31);
    *sine = q31_to_float(sine_q31);
    if (!isfinite(*sine) || !isfinite(*cosine)) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_INVALID_RESULT);
    }
    finish_request();
    return true;
}

bool stm32_cordic_math_atan2f(
    float y,
    float x,
    float *angle_rad)
{
    float maximum;
    float y_ratio;
    float normalized_x;
    float normalized_y;
    bool result;

    if (!begin_request()) {
        return false;
    }
    if (angle_rad == NULL) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_INVALID_ARGUMENT);
    }
    if (!isfinite(x) || !isfinite(y)) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_NONFINITE);
    }
    maximum = fmaxf(fabsf(x), fabsf(y));
    if (maximum <= 0.0f) {
        if (signbit(x)) {
            *angle_rad = signbit(y) ?
                -STM32C5_CORDIC_PI_F : STM32C5_CORDIC_PI_F;
        } else {
            *angle_rad = y;
        }
        finish_request();
        return true;
    }
    if (y == 0.0f) {
        *angle_rad = signbit(x) ?
            (signbit(y) ?
                -STM32C5_CORDIC_PI_F : STM32C5_CORDIC_PI_F) :
            y;
        finish_request();
        return true;
    }
    if (x == 0.0f) {
        *angle_rad = copysignf(STM32C5_CORDIC_HALF_PI_F, y);
        finish_request();
        return true;
    }

    /*
     * Near an axis, Q1.31 input quantization plus the fixed-iteration PHASE
     * residual can cross zero and lose the required atan2 result sign. Return
     * the signed axis explicitly while |y / max(|x|, |y|)| is at most half
     * the qualified 8 urad angular-error limit. Because atan(r) <= r for
     * r >= 0, the positive-axis bound is 4 urad. At the negative axis the
     * float representation of pi raises the measured bound to about
     * 4.09 urad, still below the qualified 8 urad limit.
     */
    y_ratio = y / maximum;
    if (fabsf(y_ratio) <= STM32C5_CORDIC_PHASE_AXIS_RATIO_F) {
        *angle_rad = signbit(x) ?
            copysignf(STM32C5_CORDIC_PI_F, y) :
            copysignf(0.0f, y);
        finish_request();
        return true;
    }

    /*
     * Normalize via ratios first, so subnormal but nonzero inputs cannot make
     * a reciprocal overflow. The resulting modulus is at most sqrt(1/2).
     */
    normalized_x = 0.5f * (x / maximum);
    normalized_y = 0.5f * y_ratio;
    result = phase_scaled(normalized_x, normalized_y, angle_rad, NULL);
    if (result) {
        finish_request();
    }
    return result;
}

static float acos_endpoint_series(float u)
{
    const float u_squared = u * u;

    return sqrtf(2.0f * u) *
        (1.0f + u / 12.0f + (3.0f * u_squared) / 160.0f);
}

bool stm32_cordic_math_acosf(float value, float *angle_rad)
{
    float y;
    bool result;

    if (!begin_request()) {
        return false;
    }
    if (angle_rad == NULL) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_INVALID_ARGUMENT);
    }
    if (!isfinite(value)) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_NONFINITE);
    }
    if (value < -1.0f || value > 1.0f) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_DOMAIN);
    }

    if ((1.0f - value) <= STM32C5_CORDIC_ACOS_ENDPOINT_U) {
        *angle_rad = acos_endpoint_series(1.0f - value);
        finish_request();
        return true;
    }
    if ((1.0f + value) <= STM32C5_CORDIC_ACOS_ENDPOINT_U) {
        *angle_rad =
            STM32C5_CORDIC_PI_F - acos_endpoint_series(1.0f + value);
        finish_request();
        return true;
    }

    y = sqrtf(fmaxf(0.0f, 1.0f - value * value));
    /*
     * The ideal (value, y) vector has modulus 1. Scale both coordinates by a
     * fixed 0.5 before Q1.31 conversion so rounding cannot exceed the PHASE
     * modulus domain. PHASE is invariant to this positive scale.
     */
    result = phase_scaled(
        0.5f * value,
        0.5f * y,
        angle_rad,
        NULL);
    if (result) {
        finish_request();
    }
    return result;
}

bool stm32_cordic_math_asinf(float value, float *angle_rad)
{
    float acos_value;

    if (angle_rad == NULL) {
        /*
         * Let acosf perform the normal begin/latch path so failure semantics
         * stay identical across inverse functions.
         */
        return stm32_cordic_math_acosf(value, NULL);
    }
    /*
     * Preserve the ISO C signed-zero contract exactly and avoid sending an
     * ill-conditioned zero through acos followed by subtraction.
     */
    if (value == 0.0f) {
        if (!begin_request()) {
            return false;
        }
        *angle_rad = value;
        finish_request();
        return true;
    }
    if (!stm32_cordic_math_acosf(value, &acos_value)) {
        return false;
    }
    *angle_rad = STM32C5_CORDIC_HALF_PI_F - acos_value;
    if (!isfinite(*angle_rad)) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_INVALID_RESULT);
    }
    return true;
}

static bool self_test_close(float actual, float expected)
{
    return isfinite(actual) &&
           fabsf(actual - expected) <=
               STM32C5_CORDIC_SELF_TEST_TOLERANCE;
}

static bool run_self_test(void)
{
    float angle;
    float modulus;
    float sine;
    float cosine;

    /*
     * Use asymmetric PHASE coordinates so an ARG1/ARG2 swap cannot pass, and
     * exercise the signed third quadrant before switching immediately to
     * COS/SIN. The transition detects the STM32 retained-ARG2 trap if the +1
     * modulus write is ever removed.
     */
    if (!begin_request()) {
        return false;
    }
    if (!phase_scaled(0.3f, 0.4f, &angle, &modulus)) {
        return false;
    }
    finish_request();
    if (!self_test_close(angle, 0.92729521800161223243f) ||
        !self_test_close(modulus, 0.5f)) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_SELF_TEST);
    }

    if (!begin_request()) {
        return false;
    }
    if (!phase_scaled(-0.3f, -0.4f, &angle, &modulus)) {
        return false;
    }
    finish_request();
    if (!self_test_close(angle, -2.21429743558818100603f) ||
        !self_test_close(modulus, 0.5f)) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_SELF_TEST);
    }

    if (!stm32_cordic_math_sincosf(
            STM32C5_CORDIC_HALF_PI_F, &sine, &cosine) ||
        !self_test_close(sine, 1.0f) ||
        !self_test_close(cosine, 0.0f)) {
        if (cordic_math.state == STM32C5_CORDIC_MATH_READY) {
            return latch_fault(STM32C5_CORDIC_MATH_FAULT_SELF_TEST);
        }
        return false;
    }

    if (!stm32_cordic_math_sincosf(
            -0.25f * STM32C5_CORDIC_PI_F, &sine, &cosine) ||
        !self_test_close(sine, -0.70710678118654752440f) ||
        !self_test_close(cosine, 0.70710678118654752440f)) {
        if (cordic_math.state == STM32C5_CORDIC_MATH_READY) {
            return latch_fault(STM32C5_CORDIC_MATH_FAULT_SELF_TEST);
        }
        return false;
    }
    return true;
}

bool stm32_cordic_math_init(void)
{
    if (cordic_math.state == STM32C5_CORDIC_MATH_READY) {
        return true;
    }
    if (cordic_math.state == STM32C5_CORDIC_MATH_FAILED) {
        return false;
    }
    if (stm32_cordic_math_port_in_isr()) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_ISR_CONTEXT);
    }
    if (!stm32_cordic_math_port_init()) {
        return latch_fault(STM32C5_CORDIC_MATH_FAULT_PORT_INIT);
    }

    cordic_math.state = STM32C5_CORDIC_MATH_READY;
    if (!run_self_test()) {
        return false;
    }
    return cordic_math.state == STM32C5_CORDIC_MATH_READY;
}

stm32_cordic_math_state_t stm32_cordic_math_state(void)
{
    return cordic_math.state;
}

stm32_cordic_math_fault_t stm32_cordic_math_first_fault(void)
{
    return cordic_math.first_fault;
}

void stm32_cordic_math_get_diagnostics(
    stm32_cordic_math_diagnostics_t *diagnostics)
{
    if (diagnostics == NULL) {
        return;
    }
    diagnostics->state = cordic_math.state;
    diagnostics->first_fault = cordic_math.first_fault;
    diagnostics->fault_count = cordic_math.fault_count;
    diagnostics->request_count = cordic_math.request_count;
    diagnostics->hardware_transaction_count =
        cordic_math.hardware_transaction_count;
}

#if defined(STM32C5_CORDIC_MATH_TESTING)
void stm32_cordic_math_test_reset(void)
{
    memset(&cordic_math, 0, sizeof(cordic_math));
}
#endif
