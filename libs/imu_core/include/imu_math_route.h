/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Explicit, fallible routing for the bounded trigonometry used by the IMU
 * estimator and frame code.
 *
 * This is deliberately not a replacement for the process-wide libm symbols.
 * Each caller must select one of the contracts below and handle failure.
 * Native host builds use libm as the independent numerical oracle.  The
 * STM32C5 production build routes only these audited calls to the fail-closed
 * CORDIC backend; it never falls back to software trigonometry at runtime.
 */

#ifndef IMU_MATH_ROUTE_H
#define IMU_MATH_ROUTE_H

#include <stdbool.h>
#include <math.h>
#include <stddef.h>

#ifndef STM32C5_CORDIC_MATH
#define STM32C5_CORDIC_MATH 0
#endif

#if STM32C5_CORDIC_MATH != 0 && STM32C5_CORDIC_MATH != 1
#error "STM32C5_CORDIC_MATH must be 0 or 1"
#endif

#if STM32C5_CORDIC_MATH
#include "stm32_cordic_math.h"
#endif

#define IMU_MATH_ROUTE_PI_F 3.14159265358979323846f

/*
 * Compute sine and cosine together for a finite angle in [-pi, +pi].
 * Separate outputs are required so target builds perform one unambiguous
 * two-result CORDIC transaction.
 */
static inline bool imu_math_sincos_pi(float angle_rad,
                                      float *sine,
                                      float *cosine)
{
    if (sine == NULL || cosine == NULL || sine == cosine ||
        !isfinite(angle_rad) ||
        angle_rad < -IMU_MATH_ROUTE_PI_F ||
        angle_rad > IMU_MATH_ROUTE_PI_F) {
        return false;
    }

#if STM32C5_CORDIC_MATH
    return stm32_cordic_math_sincosf(angle_rad, sine, cosine);
#else
    *sine = sinf(angle_rad);
    *cosine = cosf(angle_rad);
    return isfinite(*sine) && isfinite(*cosine);
#endif
}

/*
 * Finite atan2 with the ISO C signed-zero axis convention.  The (0, 0)
 * combinations are valid and intentionally preserve the signs of both
 * arguments; representable quaternion singularities must not become fatal
 * hardware-backend errors.
 */
static inline bool imu_math_atan2_finite(float y,
                                         float x,
                                         float *angle_rad)
{
    if (angle_rad == NULL || !isfinite(y) || !isfinite(x)) {
        return false;
    }

#if STM32C5_CORDIC_MATH
    return stm32_cordic_math_atan2f(y, x, angle_rad);
#else
    *angle_rad = atan2f(y, x);
    return isfinite(*angle_rad);
#endif
}

/* Principal inverse cosine for a finite input in the closed unit interval. */
static inline bool imu_math_acos_unit(float value, float *angle_rad)
{
    if (angle_rad == NULL || !isfinite(value) ||
        value < -1.0f || value > 1.0f) {
        return false;
    }

#if STM32C5_CORDIC_MATH
    return stm32_cordic_math_acosf(value, angle_rad);
#else
    *angle_rad = acosf(value);
    return isfinite(*angle_rad);
#endif
}

/* Principal inverse sine for a finite input in the closed unit interval. */
static inline bool imu_math_asin_unit(float value, float *angle_rad)
{
    if (angle_rad == NULL || !isfinite(value) ||
        value < -1.0f || value > 1.0f) {
        return false;
    }

#if STM32C5_CORDIC_MATH
    return stm32_cordic_math_asinf(value, angle_rad);
#else
    *angle_rad = asinf(value);
    return isfinite(*angle_rad);
#endif
}

#endif
