/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_time.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define IMU_TICK_HALF_RANGE UINT32_C(0x80000000)
#define IMU_CLOCK_EXACT_INTEGER_LIMIT UINT64_C(9007199254740991)

/* Cortex-M33 has no hardware double comparison. Nonnegative IEEE binary64
 * encodings sort in numeric order. Accept either zero sign for inclusive
 * bounds and exclude infinities/NaNs. All bounds are nonnegative and
 * finite. Use ordinary comparisons on other representations. */
#if defined(__DBL_IS_IEC_60559__) && __DBL_IS_IEC_60559__ && \
    defined(__SIZEOF_DOUBLE__) && __SIZEOF_DOUBLE__ == 8 && \
    defined(__FLOAT_WORD_ORDER__) && defined(__BYTE_ORDER__) && \
    __FLOAT_WORD_ORDER__ == __BYTE_ORDER__ && FLT_RADIX == 2 && \
    DBL_MANT_DIG == 53 && DBL_MAX_EXP == 1024
static uint64_t binary64(double value)
{
    uint64_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

/* A change of zero sign only forces a cache miss. The stored key is
 * finite whenever the derived bounds are valid. */
static bool same_rate_key(double a, double b)
{
    return binary64(a) == binary64(b);
}

static bool in_positive_range(double value, double lower, double upper)
{
    const uint64_t bits = binary64(value);
    return bits >= binary64(lower) && bits <= binary64(upper);
}

static bool in_zero_to_limit(double value, double upper)
{
    const uint64_t bits = binary64(value);
    return bits <= binary64(upper) || (bits << 1) == 0u;
}

static bool positive_finite(double value)
{
    const uint64_t bits = binary64(value);
    return bits != 0u && bits <= binary64(DBL_MAX);
}
#else
static bool same_rate_key(double a, double b)
{
    return a == b;
}

static bool in_positive_range(double value, double lower, double upper)
{
    return value >= lower && value <= upper;
}

static bool in_zero_to_limit(double value, double upper)
{
    return value >= 0.0 && value <= upper;
}

static bool positive_finite(double value)
{
    return value > 0.0 && isfinite(value);
}
#endif

static uint32_t saturating_increment(uint32_t value)
{
    return (value == UINT32_MAX) ? value : value + 1u;
}

static bool rate_bounds(const imu_clock_mapper_t *mapper,
                        const imu_clock_mapper_config_t *config,
                        double *minimum, double *maximum)
{
    if (mapper != NULL && positive_finite(mapper->cached_rate_bounds.minimum) &&
        same_rate_key(config->nominal_us_per_tick,
                      mapper->cached_rate_bounds.nominal_us_per_tick) &&
        same_rate_key(config->max_rate_error_ppm,
                      mapper->cached_rate_bounds.max_rate_error_ppm)) {
        *minimum = mapper->cached_rate_bounds.minimum;
        *maximum = mapper->cached_rate_bounds.maximum;
        return true;
    }
    if (!positive_finite(config->nominal_us_per_tick) ||
        !isfinite(config->max_rate_error_ppm) ||
        config->max_rate_error_ppm < 0.0 ||
        config->max_rate_error_ppm >= 1000000.0) {
        return false;
    }
    const double fraction = config->max_rate_error_ppm * 1.0e-6;
    *minimum = config->nominal_us_per_tick * (1.0 - fraction);
    *maximum = config->nominal_us_per_tick * (1.0 + fraction);
    return positive_finite(*minimum) &&
           isfinite(*maximum) && *maximum >= *minimum;
}

static bool clock_config_valid(const imu_clock_mapper_t *mapper,
                               const imu_clock_mapper_config_t *config,
                               double *minimum, double *maximum)
{
    return in_zero_to_limit(config->offset_gain, 1.0) &&
           in_zero_to_limit(config->rate_gain, 1.0) &&
           in_zero_to_limit(config->max_offset_step_us, DBL_MAX) &&
           positive_finite(config->max_anchor_residual_us) &&
           rate_bounds(mapper, config, minimum, maximum);
}

bool imu_clock_mapper_rate_in_range(const imu_clock_mapper_t *mapper,
                                    const imu_clock_mapper_config_t *config,
                                    double us_per_tick)
{
    double minimum, maximum;
    return config != NULL && rate_bounds(mapper, config, &minimum, &maximum) &&
           in_positive_range(us_per_tick, minimum, maximum);
}

static bool sensor_delta_as_double(uint64_t sensor_tick,
                                   uint64_t reference_tick,
                                   uint64_t maximum_delta,
                                   double *delta)
{
    uint64_t magnitude;

    if (delta == NULL) {
        return false;
    }

    if (sensor_tick >= reference_tick) {
        magnitude = sensor_tick - reference_tick;
        if ((maximum_delta != 0u) && (magnitude > maximum_delta)) {
            return false;
        }
        *delta = (double)magnitude;
    } else {
        magnitude = reference_tick - sensor_tick;
        if ((maximum_delta != 0u) && (magnitude > maximum_delta)) {
            return false;
        }
        *delta = -(double)magnitude;
    }

    return true; /* Every uint64_t magnitude fits in the range of double. */
}

void imu_tick_unwrapper_init(imu_tick_unwrapper_t *unwrapper,
                             uint32_t max_forward_step_ticks)
{
    if (unwrapper == NULL) {
        return;
    }

    memset(unwrapper, 0, sizeof(*unwrapper));
    unwrapper->max_forward_step_ticks = max_forward_step_ticks;
}

imu_tick_update_t imu_tick_unwrapper_update(imu_tick_unwrapper_t *unwrapper,
                                            uint32_t raw_tick,
                                            uint64_t *unwrapped_tick)
{
    uint32_t forward;
    imu_tick_update_t result;

    if (unwrapper == NULL) {
        return IMU_TICK_AMBIGUOUS;
    }

    if (!unwrapper->initialized) {
        unwrapper->unwrapped_tick = (uint64_t)raw_tick;
        unwrapper->last_raw_tick = raw_tick;
        unwrapper->accepted_count = 1u;
        unwrapper->initialized = true;
        if (unwrapped_tick != NULL) {
            *unwrapped_tick = unwrapper->unwrapped_tick;
        }
        return IMU_TICK_FIRST;
    }

    forward = raw_tick - unwrapper->last_raw_tick;
    if (forward == 0u) {
        unwrapper->duplicate_count =
            saturating_increment(unwrapper->duplicate_count);
        if (unwrapped_tick != NULL) {
            *unwrapped_tick = unwrapper->unwrapped_tick;
        }
        return IMU_TICK_DUPLICATE;
    }

    if (forward == IMU_TICK_HALF_RANGE) {
        unwrapper->rejected_count =
            saturating_increment(unwrapper->rejected_count);
        if (unwrapped_tick != NULL) {
            *unwrapped_tick = unwrapper->unwrapped_tick;
        }
        return IMU_TICK_AMBIGUOUS;
    }

    if (forward > IMU_TICK_HALF_RANGE) {
        unwrapper->rejected_count =
            saturating_increment(unwrapper->rejected_count);
        if (unwrapped_tick != NULL) {
            *unwrapped_tick = unwrapper->unwrapped_tick;
        }
        return IMU_TICK_BACKWARD;
    }

    if ((unwrapper->max_forward_step_ticks != 0u) &&
        (forward > unwrapper->max_forward_step_ticks)) {
        result = IMU_TICK_GAP;
    } else if (raw_tick < unwrapper->last_raw_tick) {
        result = IMU_TICK_WRAPPED;
    } else {
        result = IMU_TICK_ADVANCED;
    }

    unwrapper->unwrapped_tick += (uint64_t)forward;
    unwrapper->last_raw_tick = raw_tick;
    unwrapper->accepted_count =
        saturating_increment(unwrapper->accepted_count);
    if (unwrapped_tick != NULL) {
        *unwrapped_tick = unwrapper->unwrapped_tick;
    }
    return result;
}

bool imu_tick_update_is_accepted(imu_tick_update_t update)
{
    return (update == IMU_TICK_FIRST) ||
           (update == IMU_TICK_ADVANCED) ||
           (update == IMU_TICK_WRAPPED) ||
           (update == IMU_TICK_GAP);
}

static void reset_mapper(imu_clock_mapper_t *mapper,
                         imu_clock_mapper_config_t config,
                         double minimum, double maximum)
{
    memset(mapper, 0, sizeof(*mapper));
    mapper->config = config;
    mapper->us_per_tick = config.nominal_us_per_tick;
    mapper->cached_rate_bounds.nominal_us_per_tick = config.nominal_us_per_tick;
    mapper->cached_rate_bounds.max_rate_error_ppm = config.max_rate_error_ppm;
    mapper->cached_rate_bounds.minimum = minimum;
    mapper->cached_rate_bounds.maximum = maximum;
}

bool imu_clock_mapper_init(imu_clock_mapper_t *mapper,
                           const imu_clock_mapper_config_t *config)
{
    double minimum, maximum;
    if (mapper == NULL || config == NULL ||
        !clock_config_valid(NULL, config, &minimum, &maximum)) {
        return false;
    }
    reset_mapper(mapper, *config, minimum, maximum);
    return true;
}

void imu_clock_mapper_reset(imu_clock_mapper_t *mapper)
{
    double minimum = 0.0, maximum = 0.0;
    if (mapper == NULL) {
        return;
    }
    if (!rate_bounds(NULL, &mapper->config, &minimum, &maximum)) {
        minimum = maximum = 0.0;
    }
    reset_mapper(mapper, mapper->config, minimum, maximum);
}

imu_clock_anchor_result_t imu_clock_mapper_observe(
    imu_clock_mapper_t *mapper,
    uint64_t sensor_tick,
    uint64_t mcu_time_us,
    double *residual_us)
{
    double predicted_mcu_us;
    double residual;
    double tick_delta;
    double minimum_rate;
    double maximum_rate;
    double instantaneous_rate;
    double new_rate;
    double phase_correction;
    uint64_t anchor_tick_delta;
    uint64_t anchor_mcu_delta;
    bool rate_clamped = false;

    if ((mapper == NULL) ||
        !clock_config_valid(mapper, &mapper->config,
                            &minimum_rate, &maximum_rate) ||
        (mcu_time_us > IMU_CLOCK_EXACT_INTEGER_LIMIT)) {
        return IMU_CLOCK_ANCHOR_INVALID;
    }

    if (!mapper->initialized) {
        mapper->reference_sensor_tick = sensor_tick;
        mapper->reference_mcu_us = (double)mcu_time_us;
        mapper->last_anchor_sensor_tick = sensor_tick;
        mapper->last_anchor_mcu_us = mcu_time_us;
        mapper->rate_anchor_sensor_tick = sensor_tick;
        mapper->rate_anchor_mcu_us = mcu_time_us;
        mapper->us_per_tick = mapper->config.nominal_us_per_tick;
        mapper->last_residual_us = 0.0;
        mapper->accepted_anchor_count = 1u;
        mapper->initialized = true;
        if (residual_us != NULL) {
            *residual_us = 0.0;
        }
        return IMU_CLOCK_ANCHOR_FIRST;
    }

    if ((sensor_tick <= mapper->last_anchor_sensor_tick) ||
        (mcu_time_us <= mapper->last_anchor_mcu_us)) {
        mapper->rejected_anchor_count =
            saturating_increment(mapper->rejected_anchor_count);
        return IMU_CLOCK_ANCHOR_NON_MONOTONIC;
    }

    if (!sensor_delta_as_double(sensor_tick,
                                mapper->reference_sensor_tick,
                                0u,
                                &tick_delta)) {
        mapper->rejected_anchor_count =
            saturating_increment(mapper->rejected_anchor_count);
        return IMU_CLOCK_ANCHOR_INVALID;
    }

    predicted_mcu_us = mapper->reference_mcu_us +
                       (mapper->us_per_tick * tick_delta);
    residual = (double)mcu_time_us - predicted_mcu_us;
    if (residual_us != NULL) {
        *residual_us = residual;
    }
    mapper->last_residual_us = residual;

    /* A nonfinite prediction also gives a nonfinite residual. */
    if (!in_zero_to_limit(fabs(residual),
                          mapper->config.max_anchor_residual_us)) {
        mapper->rejected_anchor_count =
            saturating_increment(mapper->rejected_anchor_count);
        return IMU_CLOCK_ANCHOR_OUTLIER;
    }

    new_rate = mapper->us_per_tick;

    anchor_tick_delta = sensor_tick - mapper->rate_anchor_sensor_tick;
    anchor_mcu_delta = mcu_time_us - mapper->rate_anchor_mcu_us;
    if (anchor_tick_delta >= mapper->config.min_rate_update_ticks) {
        instantaneous_rate = (double)anchor_mcu_delta /
                             (double)anchor_tick_delta;
        if (!positive_finite(instantaneous_rate)) {
            mapper->rejected_anchor_count =
                saturating_increment(mapper->rejected_anchor_count);
            return IMU_CLOCK_ANCHOR_INVALID;
        }

        if (!in_positive_range(instantaneous_rate,
                               minimum_rate, maximum_rate)) {
            /*
             * The configured rate envelope is a trust boundary, not a
             * saturation target. A measurement outside it may be IRQ-latency
             * contamination, so retain the last trusted slope and rate
             * anchor. This also prevents the first clipped observation from
             * qualifying the mapper as synchronized.
             */
            rate_clamped = true;
            mapper->rate_sync_valid = false;
        } else {
            new_rate += mapper->config.rate_gain *
                        (instantaneous_rate - new_rate);
            if (!in_positive_range(new_rate, minimum_rate, maximum_rate)) {
                /* Guard the last bit of the rounded interpolation. */
                new_rate = new_rate < minimum_rate ? minimum_rate : maximum_rate;
            }
            mapper->rate_anchor_sensor_tick = sensor_tick;
            mapper->rate_anchor_mcu_us = mcu_time_us;
            mapper->rate_observed = true;
            mapper->rate_sync_valid = true;
        }
    }

    phase_correction = mapper->config.offset_gain * residual;
    const double step_limit = mapper->config.max_offset_step_us;
    if (!in_zero_to_limit(fabs(phase_correction), fabs(step_limit))) {
        phase_correction = signbit(phase_correction) ? -step_limit : step_limit;
    }

    mapper->reference_sensor_tick = sensor_tick;
    mapper->reference_mcu_us = predicted_mcu_us + phase_correction;
    mapper->last_anchor_sensor_tick = sensor_tick;
    mapper->last_anchor_mcu_us = mcu_time_us;
    mapper->us_per_tick = new_rate;
    mapper->accepted_anchor_count =
        saturating_increment(mapper->accepted_anchor_count);

    return rate_clamped ? IMU_CLOCK_ANCHOR_RATE_CLAMPED :
                          IMU_CLOCK_ANCHOR_UPDATED;
}

bool imu_clock_mapper_predict(const imu_clock_mapper_t *mapper,
                              uint64_t sensor_tick,
                              uint64_t *mcu_time_us)
{
    double tick_delta;
    double mapped;
    double rounded;

    if (mapper == NULL || mcu_time_us == NULL || !mapper->initialized) {
        return false;
    }
    if (sensor_tick == mapper->reference_sensor_tick) {
        /* An accepted anchor already holds its corrected MCU time. */
        if (!in_zero_to_limit(fabs(mapper->us_per_tick), DBL_MAX)) {
            return false;
        }
        mapped = mapper->reference_mcu_us;
    } else {
        if (!sensor_delta_as_double(sensor_tick, mapper->reference_sensor_tick,
                                    mapper->config.max_extrapolation_ticks,
                                    &tick_delta)) {
            return false;
        }
        mapped = mapper->reference_mcu_us + (mapper->us_per_tick * tick_delta);
    }
    if (!in_zero_to_limit(mapped, DBL_MAX)) {
        return false;
    }

    /*
     * mapped is finite and nonnegative, so the integer conversion below
     * performs the same truncation as floor(mapped + 0.5).
     */
    rounded = mapped + 0.5;
    if (!in_zero_to_limit(rounded, (double)IMU_CLOCK_EXACT_INTEGER_LIMIT)) {
        return false;
    }
    *mcu_time_us = (uint64_t)rounded;
    return true;
}

bool imu_clock_mapper_map(imu_clock_mapper_t *mapper,
                          uint64_t sensor_tick,
                          uint64_t *mcu_time_us)
{
    uint64_t predicted_mcu_time_us;

    if ((mapper == NULL) || (mcu_time_us == NULL) ||
        !imu_clock_mapper_predict(mapper,
                                  sensor_tick,
                                  &predicted_mcu_time_us)) {
        return false;
    }

    if (mapper->has_mapped_time) {
        if (sensor_tick < mapper->last_mapped_sensor_tick) {
            return false;
        }
        if (sensor_tick == mapper->last_mapped_sensor_tick) {
            *mcu_time_us = mapper->last_mapped_mcu_us;
            return true;
        }
        if (predicted_mcu_time_us <= mapper->last_mapped_mcu_us) {
            return false;
        }
    }

    mapper->last_mapped_sensor_tick = sensor_tick;
    mapper->last_mapped_mcu_us = predicted_mcu_time_us;
    mapper->has_mapped_time = true;
    *mcu_time_us = predicted_mcu_time_us;
    return true;
}

bool imu_clock_mapper_has_trusted_rate(
    const imu_clock_mapper_t *mapper)
{
    return (mapper != NULL) && mapper->initialized &&
           (mapper->accepted_anchor_count >= 2u) &&
           mapper->rate_observed;
}

bool imu_clock_mapper_is_synchronized(const imu_clock_mapper_t *mapper)
{
    return imu_clock_mapper_has_trusted_rate(mapper) &&
           mapper->rate_sync_valid;
}

double imu_clock_mapper_rate_ppm(const imu_clock_mapper_t *mapper)
{
    double minimum, maximum;
    if ((mapper == NULL) || !mapper->initialized ||
        !clock_config_valid(mapper, &mapper->config, &minimum, &maximum)) {
        return NAN;
    }

    return ((mapper->us_per_tick / mapper->config.nominal_us_per_tick) - 1.0) *
           1.0e6;
}
