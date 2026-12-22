/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "fake_cordic_port.h"
#include "stm32_cordic_math.h"
#include "stm32_cordic_math_port.h"

#define TEST_PI 3.14159265358979323846264338327950288
#define TEST_PI_F 3.14159265358979323846f

static void reset_backend(void)
{
    stm32_cordic_math_test_reset();
    fake_cordic_port_reset();
}

static void test_known_vectors_and_register_contract(void)
{
    static const struct {
        float angle;
        float expected_sine;
        float expected_cosine;
    } vectors[] = {
        {-TEST_PI_F, 0.0f, -1.0f},
        {-0.5f * TEST_PI_F, -1.0f, 0.0f},
        {-0.25f * TEST_PI_F, -0.7071067812f, 0.7071067812f},
        {0.0f, 0.0f, 1.0f},
        {0.25f * TEST_PI_F, 0.7071067812f, 0.7071067812f},
        {0.5f * TEST_PI_F, 1.0f, 0.0f},
        {TEST_PI_F, 0.0f, -1.0f},
    };
    fake_cordic_port_state_t *port;
    size_t index;

    reset_backend();
    assert(stm32_cordic_math_init());
    assert(stm32_cordic_math_state() ==
           STM32C5_CORDIC_MATH_READY);
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_NONE);

    port = fake_cordic_port_state();
    assert(port->init_count == 1u);
    assert(port->contract_violation_count == 0u);
    assert(port->saw_phase_to_cosine_transition);

    for (index = 0u; index < sizeof(vectors) / sizeof(vectors[0]);
         ++index) {
        float sine;
        float cosine;

        assert(stm32_cordic_math_sincosf(
            vectors[index].angle, &sine, &cosine));
        assert(fabsf(sine - vectors[index].expected_sine) < 2.0e-6f);
        assert(fabsf(cosine - vectors[index].expected_cosine) < 2.0e-6f);
    }

    assert(port->contract_violation_count == 0u);
    assert(port->argument_write_count ==
           2u * port->transaction_count);
    assert(port->result_read_count ==
           2u * port->transaction_count);
    assert(port->csr_write_count == port->transaction_count);
    assert(port->last_second_argument ==
           STM32C5_CORDIC_Q31_POSITIVE_ONE);
}

static void test_dense_accuracy(void)
{
    float max_sine_error = 0.0f;
    float max_cosine_error = 0.0f;
    double max_atan2_error = 0.0;
    float max_acos_error = 0.0f;
    float max_asin_error = 0.0f;
    float previous_acos = TEST_PI_F;
    uint32_t index;

    reset_backend();
    assert(stm32_cordic_math_init());

    for (index = 0u; index <= 65536u; ++index) {
        const float angle =
            -TEST_PI_F +
            (2.0f * TEST_PI_F * (float)index) / 65536.0f;
        float sine;
        float cosine;
        float error;

        assert(stm32_cordic_math_sincosf(angle, &sine, &cosine));
        error = fabsf(sine - sinf(angle));
        if (error > max_sine_error) {
            max_sine_error = error;
        }
        error = fabsf(cosine - cosf(angle));
        if (error > max_cosine_error) {
            max_cosine_error = error;
        }
    }

    for (index = 0u; index <= 32768u; ++index) {
        const float phase =
            -TEST_PI_F +
            (2.0f * TEST_PI_F * (float)index) / 32768.0f;
        const float radius =
            (index & 1u) != 0u ? FLT_MIN : 1000.0f;
        const float x = radius * cosf(phase);
        const float y = radius * sinf(phase);
        float angle;
        double error;

        assert(stm32_cordic_math_atan2f(y, x, &angle));
        /*
         * Use the double-precision oracle. Comparing two float libm
         * implementations made this gate host-libc-dependent by two ULPs
         * near pi even though the wrapper output was unchanged.
         */
        error = fabs((double)angle - atan2((double)y, (double)x));
        if (error > TEST_PI) {
            error = fabs(error - 2.0 * TEST_PI);
        }
        if (error > max_atan2_error) {
            max_atan2_error = error;
        }
    }

    for (index = 0u; index <= 65536u; ++index) {
        const float value =
            -1.0f + (2.0f * (float)index) / 65536.0f;
        float acos_value;
        float asin_value;
        float error;

        assert(stm32_cordic_math_acosf(value, &acos_value));
        assert(acos_value <= previous_acos + 8.0e-7f);
        previous_acos = acos_value;
        error = fabsf(acos_value - acosf(value));
        if (error > max_acos_error) {
            max_acos_error = error;
        }

        assert(stm32_cordic_math_asinf(value, &asin_value));
        error = fabsf(asin_value - asinf(value));
        if (error > max_asin_error) {
            max_asin_error = error;
        }
    }

    printf(
        "fake-Q31 max error: sin=%g cos=%g atan2=%g acos=%g asin=%g\n",
        (double)max_sine_error,
        (double)max_cosine_error,
        (double)max_atan2_error,
        (double)max_acos_error,
        (double)max_asin_error);
    /*
     * These are ideal host fake-Q31 limits. Actual six-cycle silicon has a
     * wider documented residual and is qualified with separate HIL limits.
     */
    assert(max_sine_error < 3.0e-7f);
    assert(max_cosine_error < 3.0e-7f);
    assert(max_atan2_error < 3.0e-7f);
    assert(max_acos_error < 8.0e-7f);
    assert(max_asin_error < 8.0e-7f);
    assert(fake_cordic_port_state()->contract_violation_count == 0u);
}

static void test_small_angle_does_not_use_low_resolution_hardware(void)
{
    fake_cordic_port_state_t *port;
    uint32_t before;
    uint32_t index;

    reset_backend();
    assert(stm32_cordic_math_init());
    port = fake_cordic_port_state();
    before = port->transaction_count;

    for (index = 0u; index <= 10000u; ++index) {
        const float angle =
            -0.05f + 0.1f * (float)index / 10000.0f;
        float sine;
        float cosine;

        assert(stm32_cordic_math_sincosf(angle, &sine, &cosine));
        assert(fabsf(sine - sinf(angle)) < 2.0e-7f);
        assert(fabsf(cosine - cosf(angle)) < 2.0e-7f);
    }
    assert(port->transaction_count == before);
}

static void test_fail_closed_faults(void)
{
    float output;
    float other_output;

    reset_backend();
    assert(!stm32_cordic_math_sincosf(0.0f, &output, &output));
    assert(stm32_cordic_math_state() ==
           STM32C5_CORDIC_MATH_FAILED);
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_NOT_INITIALIZED);
    assert(!stm32_cordic_math_init());

    reset_backend();
    fake_cordic_port_state()->init_ok = false;
    assert(!stm32_cordic_math_init());
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_PORT_INIT);

    reset_backend();
    fake_cordic_port_state()->in_isr = true;
    assert(!stm32_cordic_math_init());
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_ISR_CONTEXT);

    reset_backend();
    fake_cordic_port_state()->never_ready = true;
    assert(!stm32_cordic_math_init());
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_TIMEOUT);
    assert(fake_cordic_port_state()->poll_count == 128u);

    reset_backend();
    fake_cordic_port_state()->corrupt_result = true;
    assert(!stm32_cordic_math_init());
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_SELF_TEST);

    reset_backend();
    fake_cordic_port_state()->swap_phase_arguments = true;
    assert(!stm32_cordic_math_init());
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_SELF_TEST);

    reset_backend();
    assert(stm32_cordic_math_init());
    assert(!stm32_cordic_math_sincosf(
        0.25f, &output, &output));
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_INVALID_ARGUMENT);

    reset_backend();
    assert(stm32_cordic_math_init());
    fake_cordic_port_state()->reenter_on_csr_read = true;
    assert(!stm32_cordic_math_sincosf(
        0.25f * TEST_PI_F, &output, &other_output));
    assert(fake_cordic_port_state()->reenter_attempted);
    assert(!fake_cordic_port_state()->reenter_result);
    assert(stm32_cordic_math_state() ==
           STM32C5_CORDIC_MATH_FAILED);
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_REENTRANT);

    reset_backend();
    assert(stm32_cordic_math_init());
    assert(!stm32_cordic_math_acosf(NAN, &output));
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_NONFINITE);

    reset_backend();
    assert(stm32_cordic_math_init());
    assert(!stm32_cordic_math_acosf(1.001f, &output));
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_DOMAIN);

    reset_backend();
    assert(stm32_cordic_math_init());
    fake_cordic_port_state()->in_isr = true;
    assert(!stm32_cordic_math_acosf(0.0f, &output));
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_ISR_CONTEXT);
}

static void test_boundaries_axes_and_signed_zero_contract(void)
{
    const float near_axis[] = {
        FLT_TRUE_MIN,
        FLT_MIN,
        0x1.fffffep-31f,
        0x1p-30f,
        nextafterf(4.0e-6f, 0.0f),
        4.0e-6f,
    };
    float angle;
    float sine;
    float cosine;
    size_t index;
    uint32_t before;

    reset_backend();
    assert(stm32_cordic_math_init());
    assert(stm32_cordic_math_sincosf(
        TEST_PI_F, &sine, &cosine));
    assert(fabsf(sine) < 3.0e-7f);
    assert(fabsf(cosine + 1.0f) < 3.0e-7f);
    assert(stm32_cordic_math_sincosf(
        -TEST_PI_F, &sine, &cosine));
    assert(fabsf(sine) < 3.0e-7f);
    assert(fabsf(cosine + 1.0f) < 3.0e-7f);

    before = fake_cordic_port_state()->transaction_count;
    assert(stm32_cordic_math_sincosf(
        nextafterf(0.05f, 0.0f), &sine, &cosine));
    assert(fake_cordic_port_state()->transaction_count == before);
    assert(stm32_cordic_math_sincosf(
        nextafterf(0.05f, INFINITY), &sine, &cosine));
    assert(fake_cordic_port_state()->transaction_count == before + 1u);

    assert(stm32_cordic_math_atan2f(0.0f, 1.0f, &angle));
    assert(fabsf(angle) < 3.0e-7f);
    assert(stm32_cordic_math_atan2f(-0.0f, 1.0f, &angle));
    assert(fabsf(angle) < 3.0e-7f);
    assert(stm32_cordic_math_atan2f(1.0f, 0.0f, &angle));
    assert(fabsf(angle - 0.5f * TEST_PI_F) < 3.0e-7f);
    assert(stm32_cordic_math_atan2f(-1.0f, 0.0f, &angle));
    assert(fabsf(angle + 0.5f * TEST_PI_F) < 3.0e-7f);
    assert(stm32_cordic_math_atan2f(0.0f, -1.0f, &angle));
    assert(fabsf(angle - TEST_PI_F) < 3.0e-7f);
    assert(stm32_cordic_math_atan2f(-0.0f, -1.0f, &angle));
    assert(fabsf(angle + TEST_PI_F) < 3.0e-7f);

    before = fake_cordic_port_state()->transaction_count;
    for (index = 0u; index < sizeof(near_axis) / sizeof(near_axis[0]);
         ++index) {
        assert(stm32_cordic_math_atan2f(
            near_axis[index], -1.0f, &angle));
        assert(angle == TEST_PI_F);
        assert(stm32_cordic_math_atan2f(
            -near_axis[index], -1.0f, &angle));
        assert(angle == -TEST_PI_F);
        assert(stm32_cordic_math_atan2f(
            near_axis[index], 1.0f, &angle));
        assert(angle == 0.0f && !signbit(angle));
        assert(stm32_cordic_math_atan2f(
            -near_axis[index], 1.0f, &angle));
        assert(angle == 0.0f && signbit(angle));
    }
    assert(fake_cordic_port_state()->transaction_count == before);

    assert(stm32_cordic_math_atan2f(
        nextafterf(4.0e-6f, INFINITY), -1.0f, &angle));
    assert(fake_cordic_port_state()->transaction_count == before + 1u);
    assert(stm32_cordic_math_atan2f(
        -nextafterf(4.0e-6f, INFINITY), -1.0f, &angle));
    assert(fake_cordic_port_state()->transaction_count == before + 2u);

    before = fake_cordic_port_state()->transaction_count;
    assert(stm32_cordic_math_acosf(0.9375f, &angle));
    assert(fake_cordic_port_state()->transaction_count == before);
    assert(stm32_cordic_math_acosf(
        nextafterf(0.9375f, 0.0f), &angle));
    assert(fake_cordic_port_state()->transaction_count == before + 1u);

    reset_backend();
    assert(stm32_cordic_math_init());
    assert(stm32_cordic_math_atan2f(0.0f, 0.0f, &angle));
    assert(angle == 0.0f && !signbit(angle));
    assert(stm32_cordic_math_atan2f(-0.0f, 0.0f, &angle));
    assert(angle == 0.0f && signbit(angle));
    assert(stm32_cordic_math_atan2f(0.0f, -0.0f, &angle));
    assert(fabsf(angle - TEST_PI_F) < 3.0e-7f);
    assert(stm32_cordic_math_atan2f(-0.0f, -0.0f, &angle));
    assert(fabsf(angle + TEST_PI_F) < 3.0e-7f);
    before = fake_cordic_port_state()->transaction_count;
    assert(stm32_cordic_math_asinf(-0.0f, &angle));
    assert(angle == 0.0f && signbit(angle));
    assert(fake_cordic_port_state()->transaction_count == before);
    assert(stm32_cordic_math_asinf(0.0f, &angle));
    assert(angle == 0.0f && !signbit(angle));
    assert(fake_cordic_port_state()->transaction_count == before);

    reset_backend();
    assert(stm32_cordic_math_init());
    assert(!stm32_cordic_math_sincosf(
        nextafterf(TEST_PI_F, INFINITY), &sine, &cosine));
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_DOMAIN);

    reset_backend();
    assert(stm32_cordic_math_init());
    assert(!stm32_cordic_math_sincosf(
        nextafterf(-TEST_PI_F, -INFINITY), &sine, &cosine));
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_DOMAIN);
}

int main(void)
{
    test_known_vectors_and_register_contract();
    test_dense_accuracy();
    test_small_angle_does_not_use_low_resolution_hardware();
    test_fail_closed_faults();
    test_boundaries_axes_and_signed_zero_contract();
    puts("stm32_cordic_math tests passed");
    return 0;
}
