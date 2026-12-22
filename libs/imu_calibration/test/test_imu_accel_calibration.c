/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_accel_calibration.h"

#include <float.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define TEST_EPSILON 0.0001f
#define CAL_SAMPLES 1024u
#define SAMPLE_PERIOD_1600HZ_US 625u
#define SAMPLE_PERIOD_8000HZ_US 125u
#define ACCEL_CAL_8000HZ_SAMPLES 4001u

static void require_true(int condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static void require_near(float actual, float expected, float epsilon, const char *message)
{
    if (fabsf(actual - expected) > epsilon) {
        fprintf(stderr, "FAIL: %s actual=%f expected=%f\n",
                message, (double)actual, (double)expected);
        exit(1);
    }
}

static void raw_for_pose(uint8_t pose,
                         const float bias[3],
                         const float scale[3],
                         float *ax,
                         float *ay,
                         float *az)
{
    float expected[3] = { 0.0f, 0.0f, 0.0f };

    switch (pose) {
    case IMU_ACCEL_CAL_POSE_POS_X:
        expected[0] = 1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_NEG_X:
        expected[0] = -1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_POS_Y:
        expected[1] = 1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_NEG_Y:
        expected[1] = -1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_POS_Z:
        expected[2] = 1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_NEG_Z:
        expected[2] = -1.0f;
        break;
    default:
        break;
    }

    *ax = (expected[0] / scale[0]) + bias[0];
    *ay = (expected[1] / scale[1]) + bias[1];
    *az = (expected[2] / scale[2]) + bias[2];
}

static void capture_pose(imu_accel_calibration_t *cal,
                         uint8_t pose,
                         const float bias[3],
                         const float scale[3])
{
    float ax;
    float ay;
    float az;
    uint8_t status = 0u;

    raw_for_pose(pose, bias, scale, &ax, &ay, &az);
    require_true(imu_accel_calibration_start_pose(cal, pose), "start pose");
    for (uint16_t i = 0u; i < CAL_SAMPLES; i++) {
        status = imu_accel_calibration_update(cal, ax, ay, az,
                                              0.0f, 0.0f, 0.0f,
                                              false, true,
                                              (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    require_true((status & IMU_ACCEL_CAL_STATUS_COLLECTING) == 0u, "pose capture finished");
    require_true((imu_accel_calibration_get_captured_pose_mask(cal) & (1u << pose)) != 0u,
                 "pose captured mask");
}

static void capture_auto_pose(imu_accel_calibration_t *cal,
                              uint8_t expected_pose,
                              const float bias[3],
                              const float scale[3])
{
    float ax;
    float ay;
    float az;
    uint8_t status = 0u;

    raw_for_pose(expected_pose, bias, scale, &ax, &ay, &az);
    require_true(imu_accel_calibration_start_pose(cal, IMU_ACCEL_CAL_POSE_NONE), "start auto pose");
    for (uint16_t i = 0u; i < CAL_SAMPLES; i++) {
        status = imu_accel_calibration_update(cal, ax, ay, az,
                                              0.0f, 0.0f, 0.0f,
                                              false, true,
                                              (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
        if (i == 0u) {
            require_true(imu_accel_calibration_get_current_pose(cal) == expected_pose,
                         "auto pose detected");
        }
    }

    require_true((status & IMU_ACCEL_CAL_STATUS_COLLECTING) == 0u, "auto pose capture finished");
    require_true((imu_accel_calibration_get_captured_pose_mask(cal) & (1u << expected_pose)) != 0u,
                 "auto pose captured mask");
}

static void capture_all(imu_accel_calibration_t *cal,
                        const float bias[3],
                        const float scale[3])
{
    for (uint8_t pose = IMU_ACCEL_CAL_POSE_POS_X; pose <= IMU_ACCEL_CAL_POSE_NEG_Z; pose++) {
        capture_pose(cal, pose, bias, scale);
    }
}

static void capture_all_auto(imu_accel_calibration_t *cal,
                             const float bias[3],
                             const float scale[3])
{
    for (uint8_t pose = IMU_ACCEL_CAL_POSE_POS_X; pose <= IMU_ACCEL_CAL_POSE_NEG_Z; pose++) {
        capture_auto_pose(cal, pose, bias, scale);
    }
}

static void test_ideal_solve(void)
{
    imu_accel_calibration_t cal;
    float bx;
    float by;
    float bz;
    float sx;
    float sy;
    float sz;
    const float bias[3] = { 0.0f, 0.0f, 0.0f };
    const float scale[3] = { 1.0f, 1.0f, 1.0f };

    imu_accel_calibration_init(&cal);
    capture_all(&cal, bias, scale);
    cal.status |= IMU_ACCEL_CAL_STATUS_EEP_SAVED;
    require_true(imu_accel_calibration_solve(&cal), "ideal solve");
    require_true(imu_accel_calibration_valid(&cal), "ideal valid");
    require_true((cal.status & IMU_ACCEL_CAL_STATUS_EEP_SAVED) == 0u,
                 "new solve is not falsely marked persisted");
    imu_accel_calibration_get_bias(&cal, &bx, &by, &bz);
    imu_accel_calibration_get_scale(&cal, &sx, &sy, &sz);
    require_near(bx, 0.0f, TEST_EPSILON, "ideal bias x");
    require_near(by, 0.0f, TEST_EPSILON, "ideal bias y");
    require_near(bz, 0.0f, TEST_EPSILON, "ideal bias z");
    require_near(sx, 1.0f, TEST_EPSILON, "ideal scale x");
    require_near(sy, 1.0f, TEST_EPSILON, "ideal scale y");
    require_near(sz, 1.0f, TEST_EPSILON, "ideal scale z");
}

static void test_auto_pose_solve(void)
{
    imu_accel_calibration_t cal;
    float bx;
    float by;
    float bz;
    float sx;
    float sy;
    float sz;
    const float bias[3] = { 0.01f, -0.02f, 0.03f };
    const float scale[3] = { 1.02f, 0.98f, 1.04f };

    imu_accel_calibration_init(&cal);
    capture_all_auto(&cal, bias, scale);
    require_true(imu_accel_calibration_solve(&cal), "auto solve");
    imu_accel_calibration_get_bias(&cal, &bx, &by, &bz);
    imu_accel_calibration_get_scale(&cal, &sx, &sy, &sz);
    require_near(bx, bias[0], TEST_EPSILON, "auto bias x");
    require_near(by, bias[1], TEST_EPSILON, "auto bias y");
    require_near(bz, bias[2], TEST_EPSILON, "auto bias z");
    require_near(sx, scale[0], TEST_EPSILON, "auto scale x");
    require_near(sy, scale[1], TEST_EPSILON, "auto scale y");
    require_near(sz, scale[2], TEST_EPSILON, "auto scale z");
}

static void test_sample_count_alone_does_not_capture_pose(void)
{
    imu_accel_calibration_t cal;
    uint8_t status = 0u;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z),
                 "start 8 kHz pose");

    for (uint16_t i = 0u; i < CAL_SAMPLES; i++) {
        status = imu_accel_calibration_update(&cal,
                                              0.0f, 0.0f, 1.0f,
                                              0.0f, 0.0f, 0.0f,
                                              false, true,
                                              (uint32_t)(i + 1u) * SAMPLE_PERIOD_8000HZ_US);
    }

    require_true((status & IMU_ACCEL_CAL_STATUS_COLLECTING) != 0u,
                 "1024 samples at 8 kHz do not capture before stable time");
    require_true((imu_accel_calibration_get_captured_pose_mask(&cal) &
                  (1u << IMU_ACCEL_CAL_POSE_POS_Z)) == 0u,
                 "pose not captured before stable time");

    for (uint16_t i = CAL_SAMPLES; i < ACCEL_CAL_8000HZ_SAMPLES; i++) {
        status = imu_accel_calibration_update(&cal,
                                              0.0f, 0.0f, 1.0f,
                                              0.0f, 0.0f, 0.0f,
                                              false, true,
                                              (uint32_t)(i + 1u) * SAMPLE_PERIOD_8000HZ_US);
    }

    require_true((status & IMU_ACCEL_CAL_STATUS_COLLECTING) == 0u,
                 "8 kHz pose captures after stable time");
    require_true((imu_accel_calibration_get_captured_pose_mask(&cal) &
                  (1u << IMU_ACCEL_CAL_POSE_POS_Z)) != 0u,
                 "pose captured after stable time");
}

static void test_bias_scale_solve(void)
{
    imu_accel_calibration_t cal;
    float bx;
    float by;
    float bz;
    float sx;
    float sy;
    float sz;
    float cx;
    float cy;
    float cz;
    const float bias[3] = { 0.04f, -0.03f, 0.02f };
    const float scale[3] = { 1.08f, 0.94f, 1.03f };

    imu_accel_calibration_init(&cal);
    capture_all(&cal, bias, scale);
    require_true(imu_accel_calibration_solve(&cal), "biased solve");
    imu_accel_calibration_get_bias(&cal, &bx, &by, &bz);
    imu_accel_calibration_get_scale(&cal, &sx, &sy, &sz);
    require_near(bx, bias[0], TEST_EPSILON, "bias x");
    require_near(by, bias[1], TEST_EPSILON, "bias y");
    require_near(bz, bias[2], TEST_EPSILON, "bias z");
    require_near(sx, scale[0], TEST_EPSILON, "scale x");
    require_near(sy, scale[1], TEST_EPSILON, "scale y");
    require_near(sz, scale[2], TEST_EPSILON, "scale z");

    imu_accel_calibration_correct(&cal, 0.25f + bias[0], -0.5f + bias[1], 0.75f + bias[2],
                                  &cx, &cy, &cz);
    require_near(cx, 0.25f * scale[0], TEST_EPSILON, "correct x");
    require_near(cy, -0.5f * scale[1], TEST_EPSILON, "correct y");
    require_near(cz, 0.75f * scale[2], TEST_EPSILON, "correct z");
}

static void test_motion_prevents_capture(void)
{
    imu_accel_calibration_t cal;
    uint8_t status = 0u;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z), "start moving pose");
    for (uint16_t i = 0u; i < CAL_SAMPLES * 2u; i++) {
        status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                              0.2f, 0.0f, 0.0f,
                                              false, true,
                                              (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u, "motion status");
    require_true(imu_accel_calibration_get_sample_count(&cal) == 0u, "motion clears samples");
}

static void test_bad_accel_prevents_capture(void)
{
    imu_accel_calibration_t cal;
    uint8_t status = 0u;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z), "start bad accel pose");
    for (uint16_t i = 0u; i < CAL_SAMPLES; i++) {
        status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.4f,
                                              0.0f, 0.0f, 0.0f,
                                              false, true,
                                              (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u, "bad accel status");
    require_true((imu_accel_calibration_get_captured_pose_mask(&cal) & (1u << IMU_ACCEL_CAL_POSE_POS_Z)) == 0u,
                 "bad accel not captured");
}

static void test_auto_ambiguous_pose_prevents_capture(void)
{
    imu_accel_calibration_t cal;
    uint8_t status = 0u;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_NONE),
                 "start ambiguous auto pose");
    for (uint16_t i = 0u; i < CAL_SAMPLES; i++) {
        status = imu_accel_calibration_update(&cal, 0.70f, 0.65f, 0.0f,
                                              0.0f, 0.0f, 0.0f,
                                              false, true,
                                              (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u, "ambiguous auto pose status");
    require_true(imu_accel_calibration_get_current_pose(&cal) == IMU_ACCEL_CAL_POSE_NONE,
                 "ambiguous auto pose remains none");
    require_true(imu_accel_calibration_get_captured_pose_mask(&cal) == 0u,
                 "ambiguous auto pose not captured");
}

static void test_missing_pose_prevents_solve(void)
{
    imu_accel_calibration_t cal;
    const float bias[3] = { 0.0f, 0.0f, 0.0f };
    const float scale[3] = { 1.0f, 1.0f, 1.0f };

    imu_accel_calibration_init(&cal);
    capture_pose(&cal, IMU_ACCEL_CAL_POSE_POS_X, bias, scale);
    require_true(!imu_accel_calibration_solve(&cal), "missing pose solve fails");
    require_true((imu_accel_calibration_get_status(&cal) & IMU_ACCEL_CAL_STATUS_SOLVE_ERROR) != 0u,
                 "missing pose solve error");
}

static void test_clear_returns_to_default(void)
{
    imu_accel_calibration_t cal;
    float bx;
    float sx;
    const float bias[3] = { 0.02f, 0.0f, 0.0f };
    const float scale[3] = { 1.02f, 1.0f, 1.0f };

    imu_accel_calibration_init(&cal);
    capture_all(&cal, bias, scale);
    require_true(imu_accel_calibration_solve(&cal), "solve before clear");
    imu_accel_calibration_clear(&cal);
    imu_accel_calibration_get_bias(&cal, &bx, NULL, NULL);
    imu_accel_calibration_get_scale(&cal, &sx, NULL, NULL);
    require_true(!imu_accel_calibration_valid(&cal), "clear invalid");
    require_near(bx, 0.0f, TEST_EPSILON, "clear bias");
    require_near(sx, 1.0f, TEST_EPSILON, "clear scale");
}

static void test_set_rejects_implausible_bias(void)
{
    imu_accel_calibration_t cal;
    const float scale[3] = { 1.0f, 1.0f, 1.0f };
    float bias[3] = {
        IMU_ACCEL_CAL_MAX_ABS_BIAS_G,
        -IMU_ACCEL_CAL_MAX_ABS_BIAS_G,
        0.0f
    };

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_set(&cal,
                                           bias,
                                           scale,
                                           IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "bias safety boundary accepted");

    bias[0] = nextafterf(IMU_ACCEL_CAL_MAX_ABS_BIAS_G, INFINITY);
    require_true(!imu_accel_calibration_set(&cal,
                                            bias,
                                            scale,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "positive bias beyond safety boundary rejected");

    bias[0] = 0.0f;
    bias[1] = nextafterf(-IMU_ACCEL_CAL_MAX_ABS_BIAS_G, -INFINITY);
    require_true(!imu_accel_calibration_set(&cal,
                                            bias,
                                            scale,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "negative bias beyond safety boundary rejected");
}

static void test_duplicate_timestamp_cannot_advance_capture(void)
{
    imu_accel_calibration_t cal;
    uint8_t status;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z),
                 "start duplicate timestamp pose");
    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          false, true, 1234u);
    require_true(imu_accel_calibration_get_sample_count(&cal) == 1u,
                 "first timestamp accepts one sample");

    for (uint32_t i = 0u; i < CAL_SAMPLES * 2u; i++) {
        status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                              0.0f, 0.0f, 0.0f,
                                              false, true, 1234u);
    }

    require_true((status & IMU_ACCEL_CAL_STATUS_COLLECTING) != 0u,
                 "duplicate timestamp leaves explicit collection active");
    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                 "duplicate timestamp rejects candidate window");
    require_true(imu_accel_calibration_get_sample_count(&cal) == 0u,
                 "duplicate timestamp cannot increase sample count");
    require_true(imu_accel_calibration_get_captured_pose_mask(&cal) == 0u,
                 "duplicate timestamp cannot capture a pose");
}

static void test_backward_timestamp_aborts_attempt(void)
{
    imu_accel_calibration_t cal;
    uint8_t status;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z),
                 "start backward timestamp pose");
    (void)imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                       0.0f, 0.0f, 0.0f,
                                       false, true, 1000000u);
    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          false, true, 999000u);

    require_true((status & IMU_ACCEL_CAL_STATUS_COLLECTING) == 0u,
                 "backward timestamp terminates unsafe attempt");
    require_true((status & IMU_ACCEL_CAL_STATUS_TIMEOUT) != 0u,
                 "backward timestamp reports timing failure");
    require_true(imu_accel_calibration_get_sample_count(&cal) == 0u,
                 "backward timestamp clears candidate window");
    require_true(imu_accel_calibration_get_captured_pose_mask(&cal) == 0u,
                 "backward timestamp cannot capture a pose");
}

static void test_timer_rollover_is_accepted(void)
{
    imu_accel_calibration_t cal;
    uint8_t status = 0u;
    uint32_t timestamp = UINT32_MAX - 300000u;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z),
                 "start rollover pose");
    for (uint16_t i = 0u; i < CAL_SAMPLES; i++) {
        status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                              0.0f, 0.0f, 0.0f,
                                              false, true, timestamp);
        timestamp += SAMPLE_PERIOD_1600HZ_US;
    }

    require_true((status & IMU_ACCEL_CAL_STATUS_COLLECTING) == 0u,
                 "modular timer rollover preserves collection");
    require_true((imu_accel_calibration_get_captured_pose_mask(&cal) &
                  (1u << IMU_ACCEL_CAL_POSE_POS_Z)) != 0u,
                 "rollover collection captures pose");
}

static void test_timeout_cannot_become_pose_capture(void)
{
    imu_accel_calibration_t cal;
    uint8_t status = 0u;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z),
                 "start timeout pose");
    for (uint16_t i = 0u; i < CAL_SAMPLES - 1u; i++) {
        status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                              0.0f, 0.0f, 0.0f,
                                              false, true, (uint32_t)i + 1u);
    }
    require_true((status & IMU_ACCEL_CAL_STATUS_COLLECTING) != 0u,
                 "pose remains active before timeout");

    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          false, true, 10000001u);
    require_true((status & IMU_ACCEL_CAL_STATUS_COLLECTING) == 0u,
                 "timeout terminates collection");
    require_true((status & IMU_ACCEL_CAL_STATUS_TIMEOUT) != 0u,
                 "timeout remains visible");
    require_true(imu_accel_calibration_get_captured_pose_mask(&cal) == 0u,
                 "timeout sample cannot capture pose");
}

static void test_accumulators_fail_closed(void)
{
    imu_accel_calibration_t cal;
    uint8_t status;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z),
                 "start saturated counters pose");
    cal.attempt_count = UINT32_MAX;
    (void)imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                       0.0f, 0.0f, 0.0f,
                                       false, true, 1u);
    require_true(cal.attempt_count == UINT32_MAX,
                 "attempt counter saturates");

    cal.sample_count = UINT16_MAX;
    cal.sum_g[0] = 0.0f;
    cal.sum_g[1] = 0.0f;
    cal.sum_g[2] = (float)UINT16_MAX;
    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          false, true, 2u);
    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                 "sample counter exhaustion fails closed");
    require_true(imu_accel_calibration_get_sample_count(&cal) == 0u,
                 "sample counter cannot wrap");

    cal.sample_count = 1u;
    cal.sum_g[0] = FLT_MAX;
    cal.sum_g[1] = 0.0f;
    cal.sum_g[2] = 1.0f;
    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          false, true, 3u);
    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                 "pathological sum fails closed");
    require_true(imu_accel_calibration_get_sample_count(&cal) == 0u,
                 "pathological sum is reset");
    require_true(imu_accel_calibration_get_captured_pose_mask(&cal) == 0u,
                 "pathological sum cannot capture pose");
}

static void test_set_is_atomic_and_alias_safe(void)
{
    imu_accel_calibration_t cal;
    imu_accel_calibration_t before;
    const float initial_bias[3] = { 0.1f, -0.2f, 0.05f };
    const float initial_scale[3] = { 0.8f, 1.1f, 1.2f };
    const float invalid_scale[3] = { 1.0f, NAN, 1.0f };

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_set(&cal, initial_bias, initial_scale,
                                           IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "install initial calibration");
    before = cal;
    require_true(!imu_accel_calibration_set(&cal, initial_bias, invalid_scale,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "reject invalid replacement");
    require_true(memcmp(&cal, &before, sizeof(cal)) == 0,
                 "rejected set leaves state unchanged");

    require_true(imu_accel_calibration_set(&cal, cal.bias_g, cal.scale,
                                           cal.captured_pose_mask),
                 "set accepts arrays aliased into destination");
    require_true(memcmp(cal.bias_g, initial_bias, sizeof(initial_bias)) == 0,
                 "aliased set preserves bias");
    require_true(memcmp(cal.scale, initial_scale, sizeof(initial_scale)) == 0,
                 "aliased set preserves scale");

    before = cal;
    require_true(!imu_accel_calibration_set(&cal, initial_bias, initial_scale,
                                            (uint8_t)(IMU_ACCEL_CAL_POSE_MASK_ALL | 0x80u)),
                 "set rejects unknown pose-mask bits");
    require_true(memcmp(&cal, &before, sizeof(cal)) == 0,
                 "bad pose mask leaves state unchanged");
}

static void test_failed_solve_preserves_last_valid_calibration(void)
{
    imu_accel_calibration_t cal;
    float bias_before[3];
    float scale_before[3];
    const float bias[3] = { 0.1f, -0.1f, 0.05f };
    const float scale[3] = { 0.9f, 1.1f, 1.2f };

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_set(&cal, bias, scale,
                                           IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "install solve fallback");
    memcpy(bias_before, cal.bias_g, sizeof(bias_before));
    memcpy(scale_before, cal.scale, sizeof(scale_before));

    for (uint8_t axis = 0u; axis < 3u; axis++) {
        cal.pose_avg_g[axis * 2u][axis] = 1.0f;
        cal.pose_avg_g[axis * 2u + 1u][axis] = -1.0f;
    }
    cal.pose_avg_g[0][0] = NAN;
    require_true(!imu_accel_calibration_solve(&cal),
                 "bad candidate solve fails");
    require_true(memcmp(cal.bias_g, bias_before, sizeof(bias_before)) == 0,
                 "failed solve preserves prior bias");
    require_true(memcmp(cal.scale, scale_before, sizeof(scale_before)) == 0,
                 "failed solve preserves prior scale");
    require_true(imu_accel_calibration_valid(&cal),
                 "failed solve retains independently valid prior calibration");
    require_true((cal.status & IMU_ACCEL_CAL_STATUS_SOLVE_ERROR) != 0u,
                 "failed solve reports solve error");
}

static void test_validity_rechecks_semantic_state(void)
{
    imu_accel_calibration_t cal;
    float corrected_x;
    const float bias[3] = { 0.1f, 0.0f, 0.0f };
    const float scale[3] = { 1.0f, 1.0f, 1.0f };

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_set(&cal, bias, scale,
                                           IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "install validity calibration");
    cal.scale[0] = NAN;
    require_true(!imu_accel_calibration_valid(&cal),
                 "valid status cannot hide nonfinite coefficients");
    imu_accel_calibration_correct(&cal, 0.25f, 0.0f, 0.0f,
                                  &corrected_x, NULL, NULL);
    require_near(corrected_x, 0.25f, TEST_EPSILON,
                 "invalid calibration is not applied");

    cal.scale[0] = 1.0f;
    cal.captured_pose_mask = (uint8_t)(IMU_ACCEL_CAL_POSE_MASK_ALL | 0x80u);
    require_true(!imu_accel_calibration_valid(&cal),
                 "valid status cannot hide unknown pose bits");
}

static void test_public_api_guards(void)
{
    imu_accel_calibration_t cal;
    float value;
    const float bias[3] = { 0.0f, 0.0f, 0.0f };
    const float scale[3] = { 1.0f, 1.0f, 1.0f };

    imu_accel_calibration_init(NULL);
    imu_accel_calibration_clear(NULL);
    require_true(!imu_accel_calibration_start_pose(NULL, IMU_ACCEL_CAL_POSE_POS_X),
                 "null start rejected");
    require_true(imu_accel_calibration_update(NULL, 0.0f, 0.0f, 1.0f,
                                              0.0f, 0.0f, 0.0f,
                                              false, true, 1u) == 0u,
                 "null update is inert");
    require_true(imu_accel_calibration_reject_sample(NULL, true, false) == 0u,
                 "null rejected sample is inert");
    require_true(!imu_accel_calibration_solve(NULL), "null solve rejected");
    require_true(!imu_accel_calibration_set(NULL, bias, scale,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "null set destination rejected");

    imu_accel_calibration_init(&cal);
    require_true(!imu_accel_calibration_start_pose(&cal, 7u),
                 "unknown explicit pose rejected");
    require_true(!imu_accel_calibration_set(&cal, NULL, scale,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "null bias rejected");
    require_true(!imu_accel_calibration_set(&cal, bias, NULL,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "null scale rejected");
    require_true(!imu_accel_calibration_valid(NULL), "null calibration invalid");
    require_true(imu_accel_calibration_get_status(NULL) == 0u,
                 "null status defaults to zero");
    require_true(imu_accel_calibration_get_sample_count(NULL) == 0u,
                 "null sample count defaults to zero");
    require_true(imu_accel_calibration_get_current_pose(NULL) ==
                     IMU_ACCEL_CAL_POSE_NONE,
                 "null pose defaults to none");
    require_true(imu_accel_calibration_get_captured_pose_mask(NULL) == 0u,
                 "null pose mask defaults to zero");

    value = 9.0f;
    imu_accel_calibration_get_bias(NULL, &value, NULL, NULL);
    require_near(value, 0.0f, TEST_EPSILON, "null bias defaults to zero");
    value = 9.0f;
    imu_accel_calibration_get_scale(NULL, &value, NULL, NULL);
    require_near(value, 1.0f, TEST_EPSILON, "null scale defaults to one");
    imu_accel_calibration_correct(NULL, 0.1f, 0.2f, 0.3f, NULL, NULL, NULL);
}

static void test_transport_fault_status_and_recovery(void)
{
    imu_accel_calibration_t cal;
    uint8_t status;

    imu_accel_calibration_init(&cal);
    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          true, false, 1u);
    require_true((status & IMU_ACCEL_CAL_STATUS_SATURATED) != 0u,
                 "idle saturation is visible");
    require_true((status & IMU_ACCEL_CAL_STATUS_IMU_OFFLINE) != 0u,
                 "idle offline state is visible");

    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z),
                 "start upstream-rejection pose");
    (void)imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                       0.0f, 0.0f, 0.0f,
                                       false, true, 2u);
    require_true(imu_accel_calibration_get_sample_count(&cal) == 1u,
                 "upstream-rejection test has evidence");
    status = imu_accel_calibration_reject_sample(&cal, true, false);
    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                 "upstream rejection resets active evidence");
    require_true((status & IMU_ACCEL_CAL_STATUS_SATURATED) != 0u,
                 "upstream saturation is stored");
    require_true((status & IMU_ACCEL_CAL_STATUS_IMU_OFFLINE) != 0u,
                 "upstream offline state is stored");
    require_true(imu_accel_calibration_get_status(&cal) == status,
                 "upstream rejection status is authoritative");
    require_true(imu_accel_calibration_get_sample_count(&cal) == 0u,
                 "upstream rejection clears active evidence");

    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z),
                 "start explicit fault pose");
    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          true, true, 2u);
    require_true((status & IMU_ACCEL_CAL_STATUS_SATURATED) != 0u,
                 "collecting saturation is visible");
    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                 "collecting saturation resets window");

    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_NONE),
                 "start auto offline pose");
    (void)imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                       0.0f, 0.0f, 0.0f,
                                       false, true, 3u);
    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          false, false, 4u);
    require_true((status & IMU_ACCEL_CAL_STATUS_IMU_OFFLINE) != 0u,
                 "collecting offline state is visible");
    require_true(imu_accel_calibration_get_current_pose(&cal) ==
                     IMU_ACCEL_CAL_POSE_NONE,
                 "offline input clears auto-detected pose");

    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_NONE),
                 "start auto duplicate pose");
    (void)imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                       0.0f, 0.0f, 0.0f,
                                       false, true, 10u);
    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          false, true, 10u);
    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                 "auto duplicate reports rejection");
    require_true(imu_accel_calibration_get_current_pose(&cal) ==
                     IMU_ACCEL_CAL_POSE_NONE,
                 "auto duplicate clears detected pose");
}

static void test_nonfinite_and_pose_change_rejection(void)
{
    static const float bad_inputs[6][6] = {
        { NAN, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f },
        { 0.0f, NAN, 1.0f, 0.0f, 0.0f, 0.0f },
        { 0.0f, 0.0f, NAN, 0.0f, 0.0f, 0.0f },
        { 0.0f, 0.0f, 1.0f, NAN, 0.0f, 0.0f },
        { 0.0f, 0.0f, 1.0f, 0.0f, NAN, 0.0f },
        { 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, NAN }
    };
    imu_accel_calibration_t cal;

    for (uint8_t i = 0u; i < 6u; i++) {
        uint8_t status;
        imu_accel_calibration_init(&cal);
        require_true(imu_accel_calibration_start_pose(&cal,
                                                       IMU_ACCEL_CAL_POSE_POS_Z),
                     "start explicit nonfinite pose");
        status = imu_accel_calibration_update(&cal,
                                              bad_inputs[i][0],
                                              bad_inputs[i][1],
                                              bad_inputs[i][2],
                                              bad_inputs[i][3],
                                              bad_inputs[i][4],
                                              bad_inputs[i][5],
                                              false, true, 1u);
        require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                     "explicit nonfinite input rejected");

        imu_accel_calibration_init(&cal);
        require_true(imu_accel_calibration_start_pose(&cal,
                                                       IMU_ACCEL_CAL_POSE_NONE),
                     "start auto nonfinite pose");
        status = imu_accel_calibration_update(&cal,
                                              bad_inputs[i][0],
                                              bad_inputs[i][1],
                                              bad_inputs[i][2],
                                              bad_inputs[i][3],
                                              bad_inputs[i][4],
                                              bad_inputs[i][5],
                                              false, true, 1u);
        require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                     "auto nonfinite input rejected");
    }

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_NONE),
                 "start auto pose-change test");
    (void)imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                       0.0f, 0.0f, 0.0f,
                                       false, true, 1u);
    require_true((imu_accel_calibration_update(&cal, 0.0f, 0.0f, -1.0f,
                                               0.0f, 0.0f, 0.0f,
                                               false, true, 2u) &
                  IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                 "pose change resets auto-detected window");
}

static void test_accumulator_nonfinite_and_time_saturation(void)
{
    imu_accel_calibration_t cal;
    uint8_t status;

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_NONE),
                 "start auto bad-sum pose");
    (void)imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                       0.0f, 0.0f, 0.0f,
                                       false, true, 1u);
    cal.sum_g[1] = NAN;
    status = imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                          0.0f, 0.0f, 0.0f,
                                          false, true, 2u);
    require_true((status & IMU_ACCEL_CAL_STATUS_MOTION) != 0u,
                 "nonfinite running sum rejected");
    require_true(imu_accel_calibration_get_current_pose(&cal) ==
                     IMU_ACCEL_CAL_POSE_NONE,
                 "bad auto sum clears detected pose");

    imu_accel_calibration_init(&cal);
    require_true(imu_accel_calibration_start_pose(&cal, IMU_ACCEL_CAL_POSE_POS_Z),
                 "start saturated stable-time pose");
    (void)imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                       0.0f, 0.0f, 0.0f,
                                       false, true, 1u);
    cal.stable_time_us = UINT32_MAX;
    (void)imu_accel_calibration_update(&cal, 0.0f, 0.0f, 1.0f,
                                       0.0f, 0.0f, 0.0f,
                                       false, true, 2u);
    require_true(cal.stable_time_us == UINT32_MAX,
                 "stable-time accumulation saturates");
}

static void test_invalid_coefficients_and_solve_envelopes(void)
{
    imu_accel_calibration_t cal;
    float bias[3] = { 0.0f, 0.0f, 0.0f };
    float scale[3] = { 1.0f, 1.0f, 1.0f };

    imu_accel_calibration_init(&cal);
    bias[0] = NAN;
    require_true(!imu_accel_calibration_set(&cal, bias, scale,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "nonfinite bias rejected");
    bias[0] = 0.0f;
    scale[0] = NAN;
    require_true(!imu_accel_calibration_set(&cal, bias, scale,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "nonfinite scale rejected");
    scale[0] = 0.49f;
    require_true(!imu_accel_calibration_set(&cal, bias, scale,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "low scale rejected");
    scale[0] = 1.51f;
    require_true(!imu_accel_calibration_set(&cal, bias, scale,
                                            IMU_ACCEL_CAL_POSE_MASK_ALL),
                 "high scale rejected");

    imu_accel_calibration_init(&cal);
    cal.captured_pose_mask = IMU_ACCEL_CAL_POSE_MASK_ALL;
    for (uint8_t axis = 0u; axis < 3u; axis++) {
        cal.pose_avg_g[axis * 2u][axis] = 1.0f;
        cal.pose_avg_g[axis * 2u + 1u][axis] = -1.0f;
    }
    cal.pose_avg_g[1][0] = NAN;
    require_true(!imu_accel_calibration_solve(&cal),
                 "nonfinite negative face rejected");

    cal.pose_avg_g[0][0] = 0.7f;
    cal.pose_avg_g[1][0] = -0.7f;
    require_true(!imu_accel_calibration_solve(&cal),
                 "too-small face separation rejected");

    cal.pose_avg_g[0][0] = 1.3f;
    cal.pose_avg_g[1][0] = -1.3f;
    require_true(!imu_accel_calibration_solve(&cal),
                 "too-large face separation rejected");

    cal.pose_avg_g[0][0] = 3.1f;
    cal.pose_avg_g[1][0] = 1.1f;
    require_true(!imu_accel_calibration_solve(&cal),
                 "derived bias outside semantic envelope rejected");
}

int main(void)
{
    test_ideal_solve();
    test_auto_pose_solve();
    test_sample_count_alone_does_not_capture_pose();
    test_bias_scale_solve();
    test_motion_prevents_capture();
    test_bad_accel_prevents_capture();
    test_auto_ambiguous_pose_prevents_capture();
    test_missing_pose_prevents_solve();
    test_clear_returns_to_default();
    test_set_rejects_implausible_bias();
    test_duplicate_timestamp_cannot_advance_capture();
    test_backward_timestamp_aborts_attempt();
    test_timer_rollover_is_accepted();
    test_timeout_cannot_become_pose_capture();
    test_accumulators_fail_closed();
    test_set_is_atomic_and_alias_safe();
    test_failed_solve_preserves_last_valid_calibration();
    test_validity_rechecks_semantic_state();
    test_public_api_guards();
    test_transport_fault_status_and_recovery();
    test_nonfinite_and_pose_change_rejection();
    test_accumulator_nonfinite_and_time_saturation();
    test_invalid_coefficients_and_solve_envelopes();
    printf("imu_accel_calibration tests passed\n");
    return 0;
}
