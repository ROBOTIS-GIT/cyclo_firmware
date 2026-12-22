/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Deterministic STM32C5 CORDIC-backed single-precision trigonometry.
 *
 * The target backend is deliberately explicit and fail-closed:
 * - it must be initialized and self-tested before use;
 * - it has one cooperative main-loop owner and is not thread-safe/reentrant;
 * - ISR rejection is a misuse detector, not synchronization;
 * - every operation is bounded;
 * - the first fault is latched and no software-trig fallback is permitted.
 *
 * Host IMU tests do not link this backend and continue to use libm as the
 * independent numerical oracle.
 */

#ifndef STM32C5_CORDIC_MATH_H
#define STM32C5_CORDIC_MATH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    STM32C5_CORDIC_MATH_UNINITIALIZED = 0,
    STM32C5_CORDIC_MATH_READY,
    STM32C5_CORDIC_MATH_FAILED,
} stm32_cordic_math_state_t;

typedef enum {
    STM32C5_CORDIC_MATH_FAULT_NONE = 0,
    STM32C5_CORDIC_MATH_FAULT_NOT_INITIALIZED,
    STM32C5_CORDIC_MATH_FAULT_PORT_INIT,
    STM32C5_CORDIC_MATH_FAULT_ISR_CONTEXT,
    STM32C5_CORDIC_MATH_FAULT_REENTRANT,
    STM32C5_CORDIC_MATH_FAULT_INVALID_ARGUMENT,
    STM32C5_CORDIC_MATH_FAULT_NONFINITE,
    STM32C5_CORDIC_MATH_FAULT_DOMAIN,
    STM32C5_CORDIC_MATH_FAULT_TIMEOUT,
    STM32C5_CORDIC_MATH_FAULT_INVALID_RESULT,
    STM32C5_CORDIC_MATH_FAULT_SELF_TEST,
} stm32_cordic_math_fault_t;

typedef struct {
    stm32_cordic_math_state_t state;
    stm32_cordic_math_fault_t first_fault;
    uint32_t fault_count;
    uint32_t request_count;
    uint32_t hardware_transaction_count;
} stm32_cordic_math_diagnostics_t;

/*
 * Concurrency contract: every API below is called by one cooperative
 * main-loop owner. Calls from an ISR, another task, or a preempting context are
 * outside the contract. The ISR/busy fault checks fail closed when such misuse
 * is observed; they are not a lock and do not make concurrent access safe.
 */

/*
 * Enable/reset the peripheral and run fixed known-vector tests. Calling this
 * more than once is idempotent only after a successful initialization. A
 * failed instance cannot be revived without an MCU reset.
 */
bool stm32_cordic_math_init(void);

stm32_cordic_math_state_t stm32_cordic_math_state(void);
stm32_cordic_math_fault_t stm32_cordic_math_first_fault(void);
void stm32_cordic_math_get_diagnostics(
    stm32_cordic_math_diagnostics_t *diagnostics);

/*
 * The sine/cosine input contract is the CORDIC circular convergence domain
 * [-pi, +pi]. Firmware call sites are bounded to this physical angle range;
 * an invariant violation is latched instead of silently range-reduced.
 */
bool stm32_cordic_math_sincosf(
    float angle_rad,
    float *sine,
    float *cosine);

/*
 * atan2 convention: angle of vector (x, y), returned in [-pi, +pi].
 * ISO-C signed-zero axis behavior is preserved, including all (±0, ±0)
 * combinations, without sending an unrepresentable signed zero to Q1.31.
 */
bool stm32_cordic_math_atan2f(
    float y,
    float x,
    float *angle_rad);

bool stm32_cordic_math_acosf(float value, float *angle_rad);
bool stm32_cordic_math_asinf(float value, float *angle_rad);

/*
 * Application fatal hook used when startup self-test cannot establish a
 * trustworthy hardware backend. The application supplies a debugger-visible
 * implementation and decides its board-level fail-safe behavior.
 */
void stm32_cordic_math_fatal(stm32_cordic_math_fault_t fault)
    __attribute__((noreturn));

#if defined(STM32C5_CORDIC_MATH_TESTING)
/* Unit-test process isolation helper; never compiled into target firmware. */
void stm32_cordic_math_test_reset(void);
#endif

#ifdef __cplusplus
}
#endif

#endif
