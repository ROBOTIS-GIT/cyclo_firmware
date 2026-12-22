/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "test_support.h"

#include <math.h>
#include <stdio.h>

uint32_t test_check_count = 0u;
uint32_t test_failure_count = 0u;

void test_check_impl(bool condition,
                     const char *expression,
                     const char *file,
                     int line)
{
    test_check_count++;
    if (!condition) {
        test_failure_count++;
        (void)fprintf(stderr,
                      "FAIL %s:%d: %s\n",
                      file,
                      line,
                      expression);
    }
}

void test_near_impl(double actual,
                    double expected,
                    double tolerance,
                    const char *expression,
                    const char *file,
                    int line)
{
    bool passes;

    passes = isfinite(actual) && isfinite(expected) &&
             isfinite(tolerance) && (tolerance >= 0.0) &&
             (fabs(actual - expected) <= tolerance);
    test_check_impl(passes, expression, file, line);
    if (!passes) {
        (void)fprintf(stderr,
                      "  actual=%.17g expected=%.17g tolerance=%.17g\n",
                      actual,
                      expected,
                      tolerance);
    }
}

void test_vec_near_impl(imu_vec3f_t actual,
                        imu_vec3f_t expected,
                        float tolerance,
                        const char *expression,
                        const char *file,
                        int line)
{
    bool passes;

    passes = isfinite(actual.x) && isfinite(actual.y) && isfinite(actual.z) &&
             isfinite(expected.x) && isfinite(expected.y) &&
             isfinite(expected.z) && isfinite(tolerance) &&
             (tolerance >= 0.0f) &&
             (fabsf(actual.x - expected.x) <= tolerance) &&
             (fabsf(actual.y - expected.y) <= tolerance) &&
             (fabsf(actual.z - expected.z) <= tolerance);
    test_check_impl(passes, expression, file, line);
    if (!passes) {
        (void)fprintf(stderr,
                      "  actual=(%.9g, %.9g, %.9g)"
                      " expected=(%.9g, %.9g, %.9g) tolerance=%.9g\n",
                      (double)actual.x,
                      (double)actual.y,
                      (double)actual.z,
                      (double)expected.x,
                      (double)expected.y,
                      (double)expected.z,
                      (double)tolerance);
    }
}
