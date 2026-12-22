/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef IMU_CORE_TEST_SUPPORT_H
#define IMU_CORE_TEST_SUPPORT_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_types.h"

extern uint32_t test_check_count;
extern uint32_t test_failure_count;

void test_check_impl(bool condition,
                     const char *expression,
                     const char *file,
                     int line);
void test_near_impl(double actual,
                    double expected,
                    double tolerance,
                    const char *expression,
                    const char *file,
                    int line);
void test_vec_near_impl(imu_vec3f_t actual,
                        imu_vec3f_t expected,
                        float tolerance,
                        const char *expression,
                        const char *file,
                        int line);

#define TEST_CHECK(expression) \
    test_check_impl((expression), #expression, __FILE__, __LINE__)

#define TEST_NEAR(actual, expected, tolerance) \
    test_near_impl((double)(actual), \
                   (double)(expected), \
                   (double)(tolerance), \
                   #actual " ~= " #expected, \
                   __FILE__, \
                   __LINE__)

#define TEST_VEC_NEAR(actual, expected, tolerance) \
    test_vec_near_impl((actual), \
                       (expected), \
                       (tolerance), \
                       #actual " ~= " #expected, \
                       __FILE__, \
                       __LINE__)

#endif
