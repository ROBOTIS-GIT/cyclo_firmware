/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_time.h"

#include <float.h>
#include <math.h>
#include <string.h>

#include "test_cases.h"
#include "test_support.h"

static imu_clock_mapper_config_t test_clock_config(void)
{
    const imu_clock_mapper_config_t config = {
        1.0,
        1000.0,
        0.5,
        0.5,
        10.0,
        100.0,
        100u,
        1000u
    };
    return config;
}

static void test_tick_unwrap(void)
{
    imu_tick_unwrapper_t unwrapper;
    uint64_t tick = 0u;

    imu_tick_unwrapper_init(&unwrapper, 20u);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 100u, &tick) ==
               IMU_TICK_FIRST);
    TEST_CHECK(tick == 100u);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 110u, &tick) ==
               IMU_TICK_ADVANCED);
    TEST_CHECK(tick == 110u);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 140u, &tick) ==
               IMU_TICK_GAP);
    TEST_CHECK(tick == 140u);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 140u, &tick) ==
               IMU_TICK_DUPLICATE);
    TEST_CHECK(!imu_tick_update_is_accepted(IMU_TICK_DUPLICATE));
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 139u, &tick) ==
               IMU_TICK_BACKWARD);
    TEST_CHECK(tick == 140u);
    TEST_CHECK(unwrapper.accepted_count == 3u);
    TEST_CHECK(unwrapper.duplicate_count == 1u);
    TEST_CHECK(unwrapper.rejected_count == 1u);
    unwrapper.accepted_count = UINT32_MAX;
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 141u, &tick) ==
               IMU_TICK_ADVANCED);
    TEST_CHECK(unwrapper.accepted_count == UINT32_MAX);

    imu_tick_unwrapper_init(&unwrapper, 64u);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper,
                                          UINT32_C(0xfffffff0),
                                          &tick) == IMU_TICK_FIRST);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 0x10u, &tick) ==
               IMU_TICK_WRAPPED);
    TEST_CHECK(tick == UINT64_C(0x100000010));

    imu_tick_unwrapper_init(&unwrapper, 0u);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 5u, &tick) ==
               IMU_TICK_FIRST);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper,
                                          UINT32_C(0x80000005),
                                          &tick) == IMU_TICK_AMBIGUOUS);
    TEST_CHECK(tick == 5u);
    TEST_CHECK(imu_tick_update_is_accepted(IMU_TICK_GAP));
    TEST_CHECK(!imu_tick_update_is_accepted(IMU_TICK_BACKWARD));
}

static void test_clock_exact_and_reset(void)
{
    imu_clock_mapper_t mapper;
    imu_clock_mapper_config_t config = test_clock_config();
    uint64_t mapped = 0u;
    double residual = 123.0;

    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(!imu_clock_mapper_map(&mapper, 1000u, &mapped));
    TEST_CHECK(!imu_clock_mapper_predict(&mapper, 1000u, &mapped));
    TEST_CHECK(!imu_clock_mapper_is_synchronized(&mapper));
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 1000u, 5000u, &residual) ==
               IMU_CLOCK_ANCHOR_FIRST);
    TEST_NEAR(residual, 0.0, 1.0e-12);
    TEST_CHECK(imu_clock_mapper_map(&mapper, 1100u, &mapped));
    TEST_CHECK(mapped == 5100u);
    TEST_CHECK(!imu_clock_mapper_is_synchronized(&mapper));

    TEST_CHECK(imu_clock_mapper_observe(&mapper, 2000u, 6000u, &residual) ==
               IMU_CLOCK_ANCHOR_UPDATED);
    TEST_NEAR(residual, 0.0, 1.0e-12);
    TEST_CHECK(imu_clock_mapper_is_synchronized(&mapper));
    TEST_NEAR(imu_clock_mapper_rate_ppm(&mapper), 0.0, 1.0e-9);
    TEST_CHECK(imu_clock_mapper_map(&mapper, 1500u, &mapped));
    TEST_CHECK(mapped == 5500u);
    TEST_CHECK(!imu_clock_mapper_map(&mapper, 500u, &mapped));
    TEST_CHECK(!imu_clock_mapper_map(&mapper, 4000u, &mapped));

    imu_clock_mapper_reset(&mapper);
    TEST_CHECK(!imu_clock_mapper_is_synchronized(&mapper));
    TEST_NEAR(mapper.config.max_rate_error_ppm, 1000.0, 1.0e-12);
    TEST_CHECK(!imu_clock_mapper_map(&mapper, 0u, &mapped));
}

static void test_clock_stream_mapping_never_regresses(void)
{
    imu_clock_mapper_t mapper;
    imu_clock_mapper_config_t config = test_clock_config();
    uint64_t mapped = 0u;
    uint64_t predicted = 0u;
    double residual = 0.0;

    config.max_rate_error_ppm = 20000.0;
    config.offset_gain = 1.0;
    config.rate_gain = 1.0;
    config.max_offset_step_us = 10.0;
    config.max_anchor_residual_us = 20.0;
    config.min_rate_update_ticks = 1u;
    config.max_extrapolation_ticks = 2000u;
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u, 1000u, NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
    TEST_CHECK(imu_clock_mapper_map(&mapper, 999u, &mapped));
    TEST_CHECK(mapped == 1999u);
    TEST_CHECK(imu_clock_mapper_observe(&mapper,
                                        1000u,
                                        1990u,
                                        &residual) ==
               IMU_CLOCK_ANCHOR_UPDATED);
    TEST_NEAR(residual, -10.0, 1.0e-12);
    TEST_CHECK(imu_clock_mapper_predict(&mapper, 1001u, &predicted));
    TEST_CHECK(predicted == 1991u);
    TEST_CHECK(!imu_clock_mapper_map(&mapper, 1001u, &mapped));
    TEST_CHECK(mapped == 1999u);
    TEST_CHECK(imu_clock_mapper_map(&mapper, 1010u, &mapped));
    TEST_CHECK(mapped == 2000u);
    TEST_CHECK(imu_clock_mapper_map(&mapper, 1010u, &predicted));
    TEST_CHECK(predicted == 2000u);
    TEST_CHECK(!imu_clock_mapper_map(&mapper, 1009u, &mapped));
}

static void test_clock_drift_and_bounds(void)
{
    imu_clock_mapper_t mapper;
    imu_clock_mapper_config_t config = test_clock_config();
    uint64_t mapped = 0u;
    double residual = 0.0;

    config.max_rate_error_ppm = 200.0;
    config.offset_gain = 1.0;
    config.rate_gain = 1.0;
    config.max_offset_step_us = 10.0;
    config.max_anchor_residual_us = 20.0;
    config.max_extrapolation_ticks = 20000u;
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u, 0u, NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 10000u, 10001u, &residual) ==
               IMU_CLOCK_ANCHOR_UPDATED);
    TEST_NEAR(residual, 1.0, 1.0e-12);
    TEST_NEAR(imu_clock_mapper_rate_ppm(&mapper), 100.0, 1.0e-6);
    TEST_CHECK(imu_clock_mapper_map(&mapper, 20000u, &mapped));
    TEST_CHECK(mapped == 20002u);

    config.max_rate_error_ppm = 100.0;
    config.max_offset_step_us = 2.0;
    config.max_anchor_residual_us = 100.0;
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u, 0u, NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 1000u, 1010u, &residual) ==
               IMU_CLOCK_ANCHOR_RATE_CLAMPED);
    TEST_NEAR(residual, 10.0, 1.0e-12);
    TEST_NEAR(imu_clock_mapper_rate_ppm(&mapper), 0.0, 1.0e-6);
    TEST_CHECK(!imu_clock_mapper_is_synchronized(&mapper));
    TEST_CHECK(!mapper.rate_observed);
    TEST_CHECK(mapper.rate_anchor_sensor_tick == 0u);
    TEST_CHECK(mapper.rate_anchor_mcu_us == 0u);
    TEST_CHECK(imu_clock_mapper_map(&mapper, 2000u, &mapped));
    TEST_CHECK(mapped == 2002u);

    TEST_CHECK(imu_clock_mapper_observe(&mapper, 1100u, 5000u, &residual) ==
               IMU_CLOCK_ANCHOR_OUTLIER);
    TEST_CHECK(mapper.rejected_anchor_count == 1u);
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 1000u, 1011u, &residual) ==
               IMU_CLOCK_ANCHOR_NON_MONOTONIC);
    TEST_CHECK(mapper.rejected_anchor_count == 2u);

    TEST_CHECK(imu_clock_mapper_observe(&mapper, 2000u, 2000u, &residual) ==
               IMU_CLOCK_ANCHOR_UPDATED);
    TEST_CHECK(imu_clock_mapper_is_synchronized(&mapper));
    TEST_NEAR(imu_clock_mapper_rate_ppm(&mapper), 0.0, 1.0e-6);
}

static void test_clock_rate_interval_accumulates(void)
{
    imu_clock_mapper_t mapper;
    imu_clock_mapper_config_t config = test_clock_config();
    uint64_t tick;

    config.min_rate_update_ticks = 1000u;
    config.max_extrapolation_ticks = 2000u;
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u, 0u, NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
    for (tick = 100u; tick < 1000u; tick += 100u) {
        TEST_CHECK(imu_clock_mapper_observe(&mapper, tick, tick, NULL) ==
                   IMU_CLOCK_ANCHOR_UPDATED);
        TEST_CHECK(!imu_clock_mapper_is_synchronized(&mapper));
    }
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 1000u, 1000u, NULL) ==
               IMU_CLOCK_ANCHOR_UPDATED);
    TEST_CHECK(imu_clock_mapper_is_synchronized(&mapper));
    TEST_CHECK(mapper.rate_observed);
    TEST_CHECK(mapper.rate_anchor_sensor_tick == 1000u);
}

static void test_clock_clamp_requires_clean_rate_requalification(void)
{
    imu_clock_mapper_t mapper;
    imu_clock_mapper_config_t config = test_clock_config();

    config.max_rate_error_ppm = 1000.0;
    config.offset_gain = 0.0;
    config.rate_gain = 1.0;
    config.max_anchor_residual_us = 1000.0;
    config.min_rate_update_ticks = 1000u;
    config.max_extrapolation_ticks = 10000u;
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_observe(
                   &mapper, 0u, 100000u, NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
    TEST_CHECK(imu_clock_mapper_observe(
                   &mapper, 1000u, 101000u, NULL) ==
               IMU_CLOCK_ANCHOR_UPDATED);
    TEST_CHECK(imu_clock_mapper_has_trusted_rate(&mapper));
    TEST_CHECK(imu_clock_mapper_is_synchronized(&mapper));

    TEST_CHECK(imu_clock_mapper_observe(
                   &mapper, 2000u, 102100u, NULL) ==
               IMU_CLOCK_ANCHOR_RATE_CLAMPED);
    TEST_CHECK(imu_clock_mapper_has_trusted_rate(&mapper));
    TEST_CHECK(!imu_clock_mapper_is_synchronized(&mapper));
    TEST_NEAR(imu_clock_mapper_rate_ppm(&mapper), 0.0, 1.0e-9);

    TEST_CHECK(imu_clock_mapper_observe(
                   &mapper, 3000u, 103000u, NULL) ==
               IMU_CLOCK_ANCHOR_UPDATED);
    TEST_CHECK(imu_clock_mapper_has_trusted_rate(&mapper));
    TEST_CHECK(imu_clock_mapper_is_synchronized(&mapper));
}

static void test_clock_invalid_config(void)
{
    imu_clock_mapper_t mapper;
    imu_clock_mapper_config_t config = test_clock_config();

    config.nominal_us_per_tick = 0.0;
    TEST_CHECK(!imu_clock_mapper_init(&mapper, &config));
    config = test_clock_config();
    config.max_rate_error_ppm = 1000000.0;
    TEST_CHECK(!imu_clock_mapper_init(&mapper, &config));
    config = test_clock_config();
    config.offset_gain = 1.1;
    TEST_CHECK(!imu_clock_mapper_init(&mapper, &config));
    config = test_clock_config();
    config.rate_gain = NAN;
    TEST_CHECK(!imu_clock_mapper_init(&mapper, &config));
    config = test_clock_config();
    config.max_anchor_residual_us = 0.0;
    TEST_CHECK(!imu_clock_mapper_init(&mapper, &config));
    config = test_clock_config();
    config.nominal_us_per_tick = DBL_MAX;
    TEST_CHECK(!imu_clock_mapper_init(&mapper, &config));
    config = test_clock_config();
    config.nominal_us_per_tick = nextafter(0.0, 1.0);
    config.max_rate_error_ppm = 999000.0;
    TEST_CHECK(!imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(!imu_clock_mapper_init(NULL, &config));

    (void)memset(&mapper, 0, sizeof(mapper));
    TEST_CHECK(isnan(imu_clock_mapper_rate_ppm(&mapper)));
    TEST_CHECK(!imu_clock_mapper_has_trusted_rate(&mapper));
    TEST_CHECK(!imu_clock_mapper_has_trusted_rate(NULL));
}

static void test_time_api_boundaries(void)
{
    imu_tick_unwrapper_t unwrapper;
    imu_clock_mapper_t mapper;
    imu_clock_mapper_config_t config = test_clock_config();
    uint64_t tick = 0u;
    uint64_t mapped = 0u;

    imu_tick_unwrapper_init(NULL, 10u);
    TEST_CHECK(imu_tick_unwrapper_update(NULL, 1u, &tick) ==
               IMU_TICK_AMBIGUOUS);
    imu_tick_unwrapper_init(&unwrapper, 10u);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 1u, NULL) ==
               IMU_TICK_FIRST);
    TEST_CHECK(imu_tick_unwrapper_update(&unwrapper, 2u, NULL) ==
               IMU_TICK_ADVANCED);
    TEST_CHECK(!imu_tick_update_is_accepted(IMU_TICK_DUPLICATE));
    TEST_CHECK(!imu_tick_update_is_accepted(IMU_TICK_AMBIGUOUS));

    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    imu_clock_mapper_reset(NULL);
    TEST_CHECK(imu_clock_mapper_observe(NULL, 0u, 0u, NULL) ==
               IMU_CLOCK_ANCHOR_INVALID);
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u,
                                        UINT64_C(9007199254740992), NULL) ==
               IMU_CLOCK_ANCHOR_INVALID);
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 100u, 100u, NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
    TEST_CHECK(!imu_clock_mapper_predict(NULL, 100u, &mapped));
    TEST_CHECK(!imu_clock_mapper_predict(&mapper, 100u, NULL));
    TEST_CHECK(!imu_clock_mapper_map(NULL, 100u, &mapped));
    TEST_CHECK(!imu_clock_mapper_map(&mapper, 100u, NULL));

    /* Force the integer-range and negative predicted-time guards. */
    mapper.reference_mcu_us = -1.0;
    TEST_CHECK(!imu_clock_mapper_predict(&mapper, 100u, &mapped));
    mapper.reference_mcu_us = 9007199254740991.0;
    TEST_CHECK(!imu_clock_mapper_predict(&mapper, 100u, &mapped));
    TEST_CHECK(!imu_clock_mapper_predict(&mapper, 101u, &mapped));

    config.max_anchor_residual_us = 100.0;
    config.max_offset_step_us = 2.0;
    config.min_rate_update_ticks = 1000u;
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u, 0u, NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 10u, 1u, NULL) ==
               IMU_CLOCK_ANCHOR_UPDATED);
    TEST_NEAR(mapper.reference_mcu_us, 8.0, 1.0e-12);
}

static void test_rate_bounds_follow_configuration(void)
{
    imu_clock_mapper_t mapper;
    imu_clock_mapper_config_t config = test_clock_config();
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_rate_in_range(&mapper, &config, 1.0005));
    config.max_rate_error_ppm = 0.0;
    TEST_CHECK(!imu_clock_mapper_rate_in_range(&mapper, &config, 1.0005));
    TEST_CHECK(imu_clock_mapper_rate_in_range(&mapper, &config, 1.0));
    mapper.config = config;
    imu_clock_mapper_reset(&mapper);
    TEST_CHECK(!imu_clock_mapper_rate_in_range(&mapper, &mapper.config, 1.0005));
    config.nominal_us_per_tick = 2.0;
    TEST_CHECK(imu_clock_mapper_rate_in_range(&mapper, &config, 2.0));
    config.nominal_us_per_tick = NAN;
    TEST_CHECK(!imu_clock_mapper_rate_in_range(&mapper, &config, 2.0));
}

static void test_cached_rate_and_offset_boundaries(void)
{
    imu_clock_mapper_config_t config = test_clock_config();
    imu_clock_mapper_t mapper;
    const double limits[] = {0.0, -0.0, 1.5};
    const double invalid[] = {0.0, -0.0, -1.0, INFINITY, -INFINITY, NAN};

    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    const double lo = mapper.cached_rate_bounds.minimum;
    const double hi = mapper.cached_rate_bounds.maximum;
    TEST_CHECK(imu_clock_mapper_rate_in_range(&mapper, &config, lo));
    TEST_CHECK(imu_clock_mapper_rate_in_range(&mapper, &config, hi));
    TEST_CHECK(!imu_clock_mapper_rate_in_range(&mapper, &config,
                                              nextafter(lo, 0.0)));
    TEST_CHECK(!imu_clock_mapper_rate_in_range(&mapper, &config,
                                              nextafter(hi, DBL_MAX)));
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        TEST_CHECK(!imu_clock_mapper_rate_in_range(&mapper, &config, invalid[i]));
    }
    config.max_rate_error_ppm = -0.0;
    for (size_t i = 0; i < sizeof(limits) / sizeof(limits[0]); ++i) {
        config.max_offset_step_us = limits[i];
        TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
        mapper.config.max_rate_error_ppm = 0.0;
        TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u, 100u, NULL) ==
                   IMU_CLOCK_ANCHOR_FIRST);
        TEST_CHECK(imu_clock_mapper_observe(&mapper, 20u, 125u, NULL) ==
                   IMU_CLOCK_ANCHOR_UPDATED);
        TEST_CHECK(mapper.reference_mcu_us == 120.0 + limits[i]);
        TEST_CHECK(imu_clock_mapper_observe(&mapper, 40u, 135u, NULL) ==
                   IMU_CLOCK_ANCHOR_UPDATED);
        TEST_CHECK(mapper.reference_mcu_us == 140.0);
    }
}

static void test_clock_numeric_boundaries(void)
{
    imu_clock_mapper_config_t config = test_clock_config();
    imu_clock_mapper_t mapper;
    const double tiny = nextafter(0.0, 1.0);
    const double invalid[] = {
        -tiny, nextafter(1.0, 2.0), INFINITY, -INFINITY, NAN
    };
    uint64_t mapped = 42u;

    config.offset_gain = -0.0;
    config.rate_gain = 1.0;
    config.max_offset_step_us = -0.0;
    config.max_anchor_residual_us = tiny;
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u, 0u, NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 1u, 1u, NULL) ==
               IMU_CLOCK_ANCHOR_UPDATED);

    /* Public configuration can change between anchors. */
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        mapper.config.rate_gain = invalid[i];
        TEST_CHECK(imu_clock_mapper_observe(&mapper, 2u, 2u, NULL) ==
                   IMU_CLOCK_ANCHOR_INVALID);
        TEST_CHECK(mapper.accepted_anchor_count == 2u);
    }
    mapper.config = config;
    mapper.reference_mcu_us = -0.0;
    TEST_CHECK(imu_clock_mapper_predict(&mapper, 1u, &mapped) && mapped == 0u);
    mapper.reference_mcu_us = -tiny;
    TEST_CHECK(!imu_clock_mapper_predict(&mapper, 1u, &mapped));
    mapper.reference_mcu_us = INFINITY;
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 2u, 2u, NULL) ==
               IMU_CLOCK_ANCHOR_OUTLIER);

    config.max_anchor_residual_us = -0.0;
    TEST_CHECK(!imu_clock_mapper_init(&mapper, &config));
    config.max_anchor_residual_us = INFINITY;
    TEST_CHECK(!imu_clock_mapper_init(&mapper, &config));
    config.max_anchor_residual_us = DBL_MAX;
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u,
                                        UINT64_C(9007199254740991), NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
}

static void test_exact_anchor_rounding(void)
{
    imu_clock_mapper_t mapper;
    imu_clock_mapper_config_t config = test_clock_config();
    uint64_t time = 0u;
    TEST_CHECK(imu_clock_mapper_init(&mapper, &config));
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 0u, 1000u, NULL) ==
               IMU_CLOCK_ANCHOR_FIRST);
    TEST_CHECK(imu_clock_mapper_observe(&mapper, 1u, 1002u, NULL) ==
               IMU_CLOCK_ANCHOR_UPDATED);
    TEST_CHECK(mapper.reference_mcu_us == 1001.5);
    TEST_CHECK(imu_clock_mapper_map(&mapper, 1u, &time) && time == 1002u);
    TEST_CHECK(imu_clock_mapper_map(&mapper, 2u, &time) && time == 1003u);
    TEST_CHECK(!imu_clock_mapper_map(&mapper, 1u, &time) && time == 1003u);
    mapper.us_per_tick = NAN;
    TEST_CHECK(!imu_clock_mapper_predict(&mapper, 1u, &time) && time == 1003u);
}

void test_time(void)
{
    test_rate_bounds_follow_configuration();
    test_cached_rate_and_offset_boundaries();
    test_clock_numeric_boundaries();
    test_exact_anchor_rounding();
    test_tick_unwrap();
    test_clock_exact_and_reset();
    test_clock_drift_and_bounds();
    test_clock_stream_mapping_never_regresses();
    test_clock_rate_interval_accumulates();
    test_clock_clamp_requires_clean_rate_requalification();
    test_clock_invalid_config();
    test_time_api_boundaries();
}
