/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_frame.h"

#include <math.h>
#include <stddef.h>
#include <float.h>

#include "imu_math_route.h"
#include "test_cases.h"
#include "test_support.h"

#define TEST_PI (3.14159265358979323846f)

static void test_frame_invalid_boundaries(void);
static void test_explicit_math_route_contract(void);

void test_frame(void)
{
    const imu_vec3f_t a = {1.0f, 2.0f, 3.0f};
    const imu_vec3f_t b = {-2.0f, 4.0f, 0.5f};
    const imu_quatf_t identity = {1.0f, 0.0f, 0.0f, 0.0f};
    const imu_quatf_t scaled_identity = {2.0f, 0.0f, 0.0f, 0.0f};
    const imu_quatf_t zero = {0.0f, 0.0f, 0.0f, 0.0f};
    imu_quatf_t q;
    imu_quatf_t q_inverse;
    imu_quatf_t q_product;
    imu_quatf_t q_roll;
    imu_quatf_t q_yaw;
    imu_quatf_t q_composed;
    imu_vec3f_t value;
    imu_vec3f_t rotated;
    imu_vec3f_t recovered;
    float roll;
    float pitch;
    float yaw;

    TEST_VEC_NEAR(imu_vec3f_add(a, b),
                  imu_vec3f(-1.0f, 6.0f, 3.5f),
                  1.0e-6f);
    TEST_VEC_NEAR(imu_vec3f_subtract(a, b),
                  imu_vec3f(3.0f, -2.0f, 2.5f),
                  1.0e-6f);
    TEST_VEC_NEAR(imu_vec3f_cross(a, b),
                  imu_vec3f(-11.0f, -6.5f, 8.0f),
                  1.0e-6f);
    TEST_NEAR(imu_vec3f_dot(a, b), 7.5f, 1.0e-6f);
    TEST_NEAR(imu_vec3f_norm(imu_vec3f(3.0f, 4.0f, 0.0f)),
              5.0f,
              1.0e-6f);

    TEST_CHECK(imu_quatf_normalize(&scaled_identity, &q));
    TEST_NEAR(q.w, 1.0f, 1.0e-6f);
    TEST_CHECK(!imu_quatf_normalize(&zero, &q));
    q = identity;
    q.x = NAN;
    TEST_CHECK(!imu_quatf_normalize(&q, &q));

    TEST_CHECK(imu_quatf_enu_from_flu_rpy(0.0f,
                                          0.0f,
                                          0.5f * TEST_PI,
                                          &q_yaw));
    value = imu_vec3f(1.0f, 0.0f, 0.0f);
    TEST_CHECK(imu_frame_flu_to_enu(&q_yaw, &value, &rotated));
    TEST_VEC_NEAR(rotated, imu_vec3f(0.0f, 1.0f, 0.0f), 2.0e-6f);
    value = imu_vec3f(0.0f, 1.0f, 0.0f);
    TEST_CHECK(imu_frame_flu_to_enu(&q_yaw, &value, &rotated));
    TEST_VEC_NEAR(rotated, imu_vec3f(-1.0f, 0.0f, 0.0f), 2.0e-6f);
    value = imu_vec3f(0.0f, 0.0f, 1.0f);
    TEST_CHECK(imu_frame_flu_to_enu(&q_yaw, &value, &rotated));
    TEST_VEC_NEAR(rotated, value, 2.0e-6f);
    TEST_CHECK(imu_frame_enu_to_flu(&q_yaw, &rotated, &recovered));
    TEST_VEC_NEAR(recovered, value, 2.0e-6f);
    TEST_NEAR(imu_vec3f_norm(rotated), imu_vec3f_norm(value), 1.0e-6f);

    TEST_CHECK(imu_quatf_inverse(&q_yaw, &q_inverse));
    q_product = imu_quatf_multiply(q_yaw, q_inverse);
    TEST_NEAR(q_product.w, 1.0f, 2.0e-6f);
    TEST_NEAR(q_product.x, 0.0f, 2.0e-6f);
    TEST_NEAR(q_product.y, 0.0f, 2.0e-6f);
    TEST_NEAR(q_product.z, 0.0f, 2.0e-6f);

    TEST_CHECK(imu_quatf_enu_from_flu_rpy(0.3f, -0.4f, 1.1f, &q));
    TEST_CHECK(imu_quatf_enu_from_flu_to_rpy(&q, &roll, &pitch, &yaw));
    TEST_NEAR(roll, 0.3f, 2.0e-6f);
    TEST_NEAR(pitch, -0.4f, 2.0e-6f);
    TEST_NEAR(yaw, 1.1f, 2.0e-6f);

    TEST_CHECK(imu_quatf_enu_from_flu_rpy(0.0f,
                                          0.5f * TEST_PI,
                                          0.0f,
                                          &q));
    TEST_CHECK(imu_quatf_enu_from_flu_to_rpy(&q, &roll, &pitch, &yaw));
    TEST_NEAR(pitch, 0.5f * TEST_PI, 2.0e-6f);
    value = imu_vec3f(1.0f, 0.0f, 0.0f);
    TEST_CHECK(imu_frame_flu_to_enu(&q, &value, &rotated));
    TEST_VEC_NEAR(rotated, imu_vec3f(0.0f, 0.0f, -1.0f), 2.0e-6f);

    TEST_CHECK(imu_quatf_enu_from_flu_rpy(0.5f * TEST_PI,
                                          0.0f,
                                          0.0f,
                                          &q_roll));
    q_composed = imu_quatf_multiply(q_yaw, q_roll);
    value = imu_vec3f(0.0f, 1.0f, 0.0f);
    TEST_CHECK(imu_quatf_rotate(&q_roll, &value, &rotated));
    TEST_CHECK(imu_quatf_rotate(&q_yaw, &rotated, &recovered));
    TEST_CHECK(imu_quatf_rotate(&q_composed, &value, &rotated));
    TEST_VEC_NEAR(rotated, recovered, 2.0e-6f);

    TEST_CHECK(imu_quatf_from_rotation_vector(
        imu_vec3f(0.0f, 0.0f, 0.5f * TEST_PI),
        &q));
    TEST_CHECK(imu_quatf_rotate(&q, &value, &rotated));
    TEST_VEC_NEAR(rotated, imu_vec3f(-1.0f, 0.0f, 0.0f), 2.0e-6f);

    TEST_CHECK(imu_quatf_from_rotation_vector(
        imu_vec3f(1.0e-8f, -2.0e-8f, 3.0e-8f),
        &q));
    TEST_NEAR((q.w * q.w) + (q.x * q.x) + (q.y * q.y) + (q.z * q.z),
              1.0f,
              2.0e-6f);

    TEST_CHECK(imu_quatf_apply_body_delta(
        &identity,
        imu_vec3f(0.0f, 0.0f, 0.5f * TEST_PI),
        &q));
    value = imu_vec3f(1.0f, 0.0f, 0.0f);
    TEST_CHECK(imu_quatf_rotate(&q, &value, &rotated));
    TEST_VEC_NEAR(rotated, imu_vec3f(0.0f, 1.0f, 0.0f), 2.0e-6f);

    TEST_CHECK(!imu_quatf_rotate(NULL, &value, &rotated));
    TEST_CHECK(!imu_quatf_enu_from_flu_to_rpy(&zero,
                                               &roll,
                                               &pitch,
                                               &yaw));

    test_explicit_math_route_contract();
    test_frame_invalid_boundaries();
}

static void test_explicit_math_route_contract(void)
{
    float sine;
    float cosine;
    float angle;

    TEST_CHECK(imu_math_sincos_pi(TEST_PI, &sine, &cosine));
    TEST_NEAR(sine, 0.0f, 2.0e-6f);
    TEST_NEAR(cosine, -1.0f, 2.0e-6f);
    TEST_CHECK(imu_math_sincos_pi(-TEST_PI, &sine, &cosine));
    TEST_NEAR(sine, 0.0f, 2.0e-6f);
    TEST_NEAR(cosine, -1.0f, 2.0e-6f);
    TEST_CHECK(!imu_math_sincos_pi(
        nextafterf(TEST_PI, INFINITY), &sine, &cosine));
    TEST_CHECK(!imu_math_sincos_pi(0.0f, &sine, &sine));
    TEST_CHECK(!imu_math_sincos_pi(NAN, &sine, &cosine));

    TEST_CHECK(imu_math_acos_unit(1.0f, &angle));
    TEST_NEAR(angle, 0.0f, 0.0f);
    TEST_CHECK(imu_math_acos_unit(-1.0f, &angle));
    TEST_NEAR(angle, TEST_PI, 2.0e-6f);
    TEST_CHECK(!imu_math_acos_unit(
        nextafterf(1.0f, INFINITY), &angle));
    TEST_CHECK(imu_math_asin_unit(1.0f, &angle));
    TEST_NEAR(angle, 0.5f * TEST_PI, 2.0e-6f);
    TEST_CHECK(imu_math_asin_unit(-1.0f, &angle));
    TEST_NEAR(angle, -0.5f * TEST_PI, 2.0e-6f);
    TEST_CHECK(!imu_math_asin_unit(
        nextafterf(-1.0f, -INFINITY), &angle));

    TEST_CHECK(imu_math_atan2_finite(0.0f, 0.0f, &angle));
    TEST_CHECK(angle == 0.0f && !signbit(angle));
    TEST_CHECK(imu_math_atan2_finite(-0.0f, 0.0f, &angle));
    TEST_CHECK(angle == 0.0f && signbit(angle));
    TEST_CHECK(imu_math_atan2_finite(0.0f, -0.0f, &angle));
    TEST_NEAR(angle, TEST_PI, 2.0e-6f);
    TEST_CHECK(!signbit(angle));
    TEST_CHECK(imu_math_atan2_finite(-0.0f, -0.0f, &angle));
    TEST_NEAR(angle, -TEST_PI, 2.0e-6f);
    TEST_CHECK(signbit(angle));
    TEST_CHECK(imu_math_atan2_finite(1.0f, 0.0f, &angle));
    TEST_NEAR(angle, 0.5f * TEST_PI, 2.0e-6f);
    TEST_CHECK(imu_math_atan2_finite(-1.0f, 0.0f, &angle));
    TEST_NEAR(angle, -0.5f * TEST_PI, 2.0e-6f);
    TEST_CHECK(!imu_math_atan2_finite(INFINITY, 1.0f, &angle));
    TEST_CHECK(!imu_math_atan2_finite(0.0f, 1.0f, NULL));
}

/* Exercise every public rejection path: attitude code must fail closed. */
static void test_frame_invalid_boundaries(void)
{
    const imu_quatf_t identity = {1.0f, 0.0f, 0.0f, 0.0f};
    const imu_quatf_t zero = {0.0f, 0.0f, 0.0f, 0.0f};
    const imu_quatf_t tiny = {1.0e-15f, 0.0f, 0.0f, 0.0f};
    imu_quatf_t q;
    imu_quatf_t inverse;
    imu_vec3f_t vector = imu_vec3f(1.0f, 2.0f, 3.0f);
    imu_vec3f_t output;
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;

    TEST_CHECK(imu_vec3f_is_finite(vector));
    vector.y = NAN;
    TEST_CHECK(!imu_vec3f_is_finite(vector));
    TEST_CHECK(!imu_quatf_is_finite((imu_quatf_t){NAN, 0.0f, 0.0f, 0.0f}));
    q = imu_quatf_identity();
    TEST_NEAR(q.w, 1.0f, 0.0f);
    q = imu_quatf_conjugate((imu_quatf_t){1.0f, 2.0f, -3.0f, 4.0f});
    TEST_NEAR(q.x, -2.0f, 0.0f);
    TEST_NEAR(q.y, 3.0f, 0.0f);
    TEST_NEAR(q.z, -4.0f, 0.0f);

    TEST_CHECK(!imu_quatf_normalize(NULL, &q));
    TEST_CHECK(!imu_quatf_normalize(&identity, NULL));
    TEST_CHECK(!imu_quatf_normalize(&tiny, &q));
    TEST_CHECK(!imu_quatf_inverse(NULL, &inverse));
    TEST_CHECK(!imu_quatf_inverse(&identity, NULL));
    TEST_CHECK(!imu_quatf_inverse(&zero, &inverse));
    q = (imu_quatf_t){INFINITY, 0.0f, 0.0f, 0.0f};
    TEST_CHECK(!imu_quatf_inverse(&q, &inverse));

    vector = imu_vec3f(1.0f, 2.0f, 3.0f);
    TEST_CHECK(!imu_quatf_rotate(&identity, NULL, &output));
    TEST_CHECK(!imu_quatf_rotate(&identity, &vector, NULL));
    vector.x = NAN;
    TEST_CHECK(!imu_quatf_rotate(&identity, &vector, &output));
    vector = imu_vec3f(1.0f, 2.0f, 3.0f);
    TEST_CHECK(!imu_quatf_rotate(&zero, &vector, &output));
    TEST_CHECK(!imu_quatf_inverse_rotate(&zero, &vector, &output));
    TEST_CHECK(imu_quatf_enu_from_flu_rpy(0.0f, 0.0f, 0.5f * TEST_PI, &q));
    vector = imu_vec3f(FLT_MAX, FLT_MAX, FLT_MAX);
    TEST_CHECK(!imu_quatf_rotate(&q, &vector, &output));

    TEST_CHECK(!imu_quatf_from_rotation_vector(vector, NULL));
    vector.z = NAN;
    TEST_CHECK(!imu_quatf_from_rotation_vector(vector, &q));
    vector = imu_vec3f(INFINITY, 0.0f, 0.0f);
    TEST_CHECK(!imu_quatf_from_rotation_vector(vector, &q));
    TEST_CHECK(!imu_quatf_apply_body_delta(NULL,
                                            imu_vec3f(0.0f, 0.0f, 0.0f),
                                            &q));
    TEST_CHECK(!imu_quatf_apply_body_delta(&identity,
                                            imu_vec3f(NAN, 0.0f, 0.0f),
                                            &q));
    TEST_CHECK(!imu_quatf_apply_body_delta(&identity,
                                            imu_vec3f(0.0f, 0.0f, 0.0f),
                                            NULL));

    TEST_CHECK(!imu_quatf_enu_from_flu_rpy(0.0f, 0.0f, 0.0f, NULL));
    TEST_CHECK(!imu_quatf_enu_from_flu_rpy(NAN, 0.0f, 0.0f, &q));
    TEST_CHECK(!imu_quatf_enu_from_flu_rpy(0.0f, INFINITY, 0.0f, &q));
    TEST_CHECK(!imu_quatf_enu_from_flu_rpy(0.0f, 0.0f, NAN, &q));
    TEST_CHECK(!imu_quatf_enu_from_flu_to_rpy(NULL, &roll, &pitch, &yaw));
    TEST_CHECK(!imu_quatf_enu_from_flu_to_rpy(&identity, NULL, &pitch, &yaw));
    TEST_CHECK(!imu_quatf_enu_from_flu_to_rpy(&identity, &roll, NULL, &yaw));
    TEST_CHECK(!imu_quatf_enu_from_flu_to_rpy(&identity, &roll, &pitch, NULL));
}
