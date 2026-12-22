/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm42688_fifo_codec.h"

#include <limits.h>
#include <math.h>
#include <string.h>

#define FIFO_HEADER_EMPTY       (1u << 7)
#define FIFO_HEADER_ACCEL       (1u << 6)
#define FIFO_HEADER_GYRO        (1u << 5)
#define FIFO_HEADER_20BIT       (1u << 4)
#define FIFO_HEADER_TIMESTAMP   ((1u << 3) | (1u << 2))
#define FIFO_HEADER_ODR_ACCEL   (1u << 1)
#define FIFO_HEADER_ODR_GYRO    (1u << 0)
#define ICM42688_EXTERNAL_RTC_MIN_HZ UINT32_C(31000)
#define ICM42688_EXTERNAL_RTC_MAX_HZ UINT32_C(50000)
#define ICM42688_TIMESTAMP_REFERENCE_HZ UINT32_C(32768)
#define ICM42688_MICROSECONDS_PER_SECOND UINT32_C(1000000)

static int32_t reassemble20(uint8_t msb, uint8_t lsb, uint8_t low_nibble)
{
    const uint32_t value = ((uint32_t)msb << 12) |
                           ((uint32_t)lsb << 4) |
                           ((uint32_t)low_nibble & 0x0fu);
    return icm42688_fifo_sign_extend20(value);
}

static int16_t read_i16_be(const uint8_t *bytes)
{
    return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

int32_t icm42688_fifo_sign_extend20(uint32_t value)
{
    value &= 0x000fffffu;
    if ((value & 0x00080000u) != 0u) {
        value |= 0xfff00000u;
    }
    return (int32_t)value;
}

bool icm42688_fifo_header_valid(uint8_t header)
{
    if ((header & FIFO_HEADER_EMPTY) != 0u) {
        return false;
    }
    if ((header & (FIFO_HEADER_ACCEL | FIFO_HEADER_GYRO | FIFO_HEADER_20BIT)) !=
        (FIFO_HEADER_ACCEL | FIFO_HEADER_GYRO | FIFO_HEADER_20BIT)) {
        return false;
    }
    if ((header & FIFO_HEADER_TIMESTAMP) != (1u << 3)) {
        return false;
    }
    if ((header & (FIFO_HEADER_ODR_ACCEL | FIFO_HEADER_ODR_GYRO)) != 0u) {
        return false;
    }
    return true;
}

icm42688_fifo_codec_status_t
icm42688_fifo_decode_packet(const uint8_t *packet,
                            size_t packet_length,
                            icm42688_fifo_packet_t *decoded)
{
    if (packet == NULL || decoded == NULL) {
        return ICM42688_FIFO_CODEC_NULL;
    }
    if (packet_length < ICM42688_FIFO_PACKET_SIZE) {
        return ICM42688_FIFO_CODEC_TRUNCATED;
    }
    if (!icm42688_fifo_header_valid(packet[0])) {
        return ICM42688_FIFO_CODEC_BAD_HEADER;
    }

    memset(decoded, 0, sizeof(*decoded));
    decoded->header = packet[0];
    decoded->accel[0] = reassemble20(packet[1], packet[2],
                                     (uint8_t)(packet[17] >> 4));
    decoded->accel[1] = reassemble20(packet[3], packet[4],
                                     (uint8_t)(packet[18] >> 4));
    decoded->accel[2] = reassemble20(packet[5], packet[6],
                                     (uint8_t)(packet[19] >> 4));
    decoded->gyro[0] = reassemble20(packet[7], packet[8],
                                    (uint8_t)(packet[17] & 0x0fu));
    decoded->gyro[1] = reassemble20(packet[9], packet[10],
                                    (uint8_t)(packet[18] & 0x0fu));
    decoded->gyro[2] = reassemble20(packet[11], packet[12],
                                    (uint8_t)(packet[19] & 0x0fu));
    decoded->temperature_raw = read_i16_be(&packet[13]);
    decoded->timestamp_raw = (uint16_t)(((uint16_t)packet[15] << 8) |
                                        packet[16]);
    decoded->accel_odr_changed = (packet[0] & FIFO_HEADER_ODR_ACCEL) != 0u;
    decoded->gyro_odr_changed = (packet[0] & FIFO_HEADER_ODR_GYRO) != 0u;

    for (size_t axis = 0u; axis < 3u; ++axis) {
        if (decoded->accel[axis] == ICM42688_FIFO_INVALID_20BIT ||
            decoded->gyro[axis] == ICM42688_FIFO_INVALID_20BIT) {
            return ICM42688_FIFO_CODEC_INVALID_SAMPLE;
        }
    }
    return ICM42688_FIFO_CODEC_OK;
}

bool icm42688_fifo_packet_to_physical(
    const icm42688_fifo_packet_t *decoded,
    icm42688_fifo_physical_t *physical)
{
    int32_t temperature_cdeg;

    if (decoded == NULL || physical == NULL) {
        return false;
    }

    memset(physical, 0, sizeof(*physical));
    for (size_t axis = 0u; axis < 3u; ++axis) {
        const uint8_t accel_clip =
            (uint8_t)(ICM42688_FIFO_CLIP_ACCEL_X << axis);
        const uint8_t gyro_clip =
            (uint8_t)(ICM42688_FIFO_CLIP_GYRO_X << axis);

        if (decoded->accel[axis] == ICM42688_FIFO_INVALID_20BIT ||
            decoded->gyro[axis] == ICM42688_FIFO_INVALID_20BIT) {
            return false;
        }
        physical->accel_g[axis] =
            (float)decoded->accel[axis] /
            ICM42688_FIFO_ACCEL_COUNTS_PER_G;
        physical->gyro_rad_s[axis] =
            (float)decoded->gyro[axis] *
            ICM42688_FIFO_GYRO_RAD_PER_COUNT;
        if (decoded->accel[axis] <= -524287 ||
            decoded->accel[axis] >= 524287) {
            physical->clip_flags |= accel_clip;
        }
        if (decoded->gyro[axis] <= -524287 ||
            decoded->gyro[axis] >= 524287) {
            physical->clip_flags |= gyro_clip;
        }
    }

    physical->timestamp_raw = decoded->timestamp_raw;
    if (decoded->temperature_raw != INT16_MIN) {
        temperature_cdeg =
            2500 + ((int32_t)decoded->temperature_raw * 10000) / 13248;
        if (temperature_cdeg > INT16_MAX) {
            temperature_cdeg = INT16_MAX;
        } else if (temperature_cdeg < INT16_MIN) {
            temperature_cdeg = INT16_MIN;
        }
        physical->temperature_cdeg = (int16_t)temperature_cdeg;
        physical->temperature_valid = true;
    }

    return isfinite(physical->accel_g[0]) &&
           isfinite(physical->accel_g[1]) &&
           isfinite(physical->accel_g[2]) &&
           isfinite(physical->gyro_rad_s[0]) &&
           isfinite(physical->gyro_rad_s[1]) &&
           isfinite(physical->gyro_rad_s[2]);
}

static uint32_t greatest_common_divisor(uint32_t left, uint32_t right)
{
    while (right != 0u) {
        const uint32_t remainder = left % right;

        left = right;
        right = remainder;
    }
    return left;
}

bool icm42688_fifo_timing_config_for_odr_and_clock(
    uint32_t odr_hz,
    icm42688_fifo_clock_source_t clock_source,
    icm42688_fifo_timestamp_resolution_t timestamp_resolution,
    uint32_t external_rtc_hz,
    icm42688_fifo_timing_config_t *config)
{
    uint32_t divisor;
    uint32_t nominal;
    uint32_t scale_denominator;
    uint32_t scale_numerator;

    if (config == NULL ||
        (odr_hz != 1000u && odr_hz != 2000u &&
         odr_hz != 4000u && odr_hz != 8000u)) {
        return false;
    }
    switch (clock_source) {
    case ICM42688_FIFO_CLOCK_INTERNAL:
        if (external_rtc_hz != 0u ||
            timestamp_resolution !=
                ICM42688_FIFO_TIMESTAMP_1US_DOMAIN) {
            return false;
        }
        scale_numerator = 32u;
        scale_denominator = 30u;
        break;
    case ICM42688_FIFO_CLOCK_EXTERNAL_RTC:
        if (external_rtc_hz < ICM42688_EXTERNAL_RTC_MIN_HZ ||
            external_rtc_hz > ICM42688_EXTERNAL_RTC_MAX_HZ) {
            return false;
        }
        if (timestamp_resolution ==
            ICM42688_FIFO_TIMESTAMP_1US_DOMAIN) {
            scale_numerator = ICM42688_TIMESTAMP_REFERENCE_HZ;
        } else if (timestamp_resolution ==
                   ICM42688_FIFO_TIMESTAMP_RTC_TICK) {
            scale_numerator = ICM42688_MICROSECONDS_PER_SECOND;
        } else {
            return false;
        }
        divisor = greatest_common_divisor(
            scale_numerator, external_rtc_hz);
        if (divisor == 0u) {
            return false;
        }
        scale_numerator /= divisor;
        scale_denominator = external_rtc_hz / divisor;
        if (scale_numerator > UINT16_MAX ||
            scale_denominator > UINT16_MAX) {
            return false;
        }
        break;
    default:
        return false;
    }
    nominal = 1000000u / odr_hz;
    if (clock_source == ICM42688_FIFO_CLOCK_EXTERNAL_RTC) {
        /* ODR register values refer to a 32 kHz clock. Preserve the actual
         * period when a supported external oscillator differs from 32 kHz. */
        const uint64_t period_denominator = (uint64_t)odr_hz * external_rtc_hz;
        nominal = (uint32_t)(((uint64_t)1000000u * 32000u + period_denominator / 2u) /
                             period_denominator);
    }
    config->nominal_delta_us = (uint16_t)nominal;
    config->minimum_delta_us = (uint16_t)((nominal * 2u) / 5u);
    config->maximum_delta_us = (uint16_t)(nominal * 2u);
    config->scale_numerator = (uint16_t)scale_numerator;
    config->scale_denominator = (uint16_t)scale_denominator;
    return true;
}

bool icm42688_fifo_timing_config_for_odr(
    uint32_t odr_hz,
    icm42688_fifo_timing_config_t *config)
{
    return icm42688_fifo_timing_config_for_odr_and_clock(
        odr_hz, ICM42688_FIFO_CLOCK_INTERNAL,
        ICM42688_FIFO_TIMESTAMP_1US_DOMAIN, 0u, config);
}

uint16_t icm42688_fifo_timestamp_delta_us(
    uint16_t raw_delta,
    const icm42688_fifo_timing_config_t *config,
    bool *timestamp_valid)
{
    uint32_t scaled_us;
    bool valid = false;

    if (config == NULL || config->scale_denominator == 0u ||
        config->nominal_delta_us == 0u) {
        if (timestamp_valid != NULL) {
            *timestamp_valid = false;
        }
        return 0u;
    }
    scaled_us =
        ((uint32_t)raw_delta * config->scale_numerator +
         (config->scale_denominator / 2u)) /
        config->scale_denominator;
    if (scaled_us >= config->minimum_delta_us &&
        scaled_us <= config->maximum_delta_us &&
        scaled_us <= UINT16_MAX) {
        valid = true;
    } else {
        scaled_us = config->nominal_delta_us;
    }
    if (timestamp_valid != NULL) {
        *timestamp_valid = valid;
    }
    return (uint16_t)scaled_us;
}

void icm42688_fifo_timestamp_accumulator_reset(
    icm42688_fifo_timestamp_accumulator_t *accumulator)
{
    if (accumulator != NULL) {
        memset(accumulator, 0, sizeof(*accumulator));
    }
}

bool icm42688_fifo_timestamp_accumulator_advance(
    icm42688_fifo_timestamp_accumulator_t *accumulator,
    uint16_t raw_delta,
    const icm42688_fifo_timing_config_t *config,
    uint64_t *timestamp_us,
    uint16_t *delta_us,
    bool *timestamp_valid)
{
    icm42688_fifo_timestamp_accumulator_t next;
    uint64_t independently_rounded_us;
    uint64_t scaled_numerator;
    uint64_t step_us;
    bool valid;

    if (delta_us != NULL) {
        *delta_us = 0u;
    }
    if (timestamp_valid != NULL) {
        *timestamp_valid = false;
    }
    if (accumulator == NULL || config == NULL || timestamp_us == NULL ||
        config->scale_numerator == 0u ||
        config->scale_denominator == 0u ||
        config->nominal_delta_us == 0u ||
        config->minimum_delta_us > config->nominal_delta_us ||
        config->nominal_delta_us > config->maximum_delta_us) {
        return false;
    }

    next = *accumulator;
    if (next.scale_denominator == 0u) {
        /*
         * A half-denominator seed implements round-to-nearest (ties upward)
         * once for the complete accepted raw-count sum. It must not be
         * reintroduced at a FIFO/DMA batch boundary.
         */
        if (next.remainder_numerator != 0u ||
            next.scale_numerator != 0u) {
            return false;
        }
        next.remainder_numerator =
            (uint16_t)(config->scale_denominator / 2u);
        next.scale_numerator = config->scale_numerator;
        next.scale_denominator = config->scale_denominator;
    } else if (next.scale_numerator != config->scale_numerator ||
               next.scale_denominator != config->scale_denominator ||
               next.remainder_numerator >= next.scale_denominator) {
        return false;
    }

    scaled_numerator =
        (uint64_t)raw_delta * config->scale_numerator;
    independently_rounded_us =
        (scaled_numerator + config->scale_denominator / 2u) /
        config->scale_denominator;
    valid =
        independently_rounded_us >= config->minimum_delta_us &&
        independently_rounded_us <= config->maximum_delta_us &&
        independently_rounded_us <= UINT16_MAX;

    if (valid) {
        scaled_numerator += next.remainder_numerator;
        step_us = scaled_numerator / config->scale_denominator;
        if (step_us > UINT16_MAX) {
            return false;
        }
        next.remainder_numerator =
            (uint16_t)(scaled_numerator %
                       config->scale_denominator);
    } else {
        /*
         * No trustworthy raw count was accepted. Advance by the explicit
         * integer fallback without fabricating or discarding fractional
         * sensor-clock phase.
         */
        step_us = config->nominal_delta_us;
    }

    if (*timestamp_us > UINT64_MAX - step_us) {
        return false;
    }

    *accumulator = next;
    *timestamp_us += step_us;
    if (delta_us != NULL) {
        *delta_us = (uint16_t)step_us;
    }
    if (timestamp_valid != NULL) {
        *timestamp_valid = valid;
    }
    return true;
}
