/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm42688_fifo_codec.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HEADER_VALID 0x78u

static void require_true(bool condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static void encode_axis(uint8_t *msb, uint8_t *lsb, uint8_t *nibbles,
                        bool upper, int32_t value)
{
    const uint32_t bits = (uint32_t)value & 0x000fffffu;
    *msb = (uint8_t)(bits >> 12);
    *lsb = (uint8_t)(bits >> 4);
    if (upper) {
        *nibbles = (uint8_t)((*nibbles & 0x0fu) |
                             ((uint8_t)bits & 0x0fu) << 4);
    } else {
        *nibbles = (uint8_t)((*nibbles & 0xf0u) |
                             ((uint8_t)bits & 0x0fu));
    }
}

static void make_packet(uint8_t packet[ICM42688_FIFO_PACKET_SIZE],
                        const int32_t accel[3],
                        const int32_t gyro[3])
{
    memset(packet, 0, ICM42688_FIFO_PACKET_SIZE);
    packet[0] = HEADER_VALID;
    for (size_t axis = 0u; axis < 3u; ++axis) {
        encode_axis(&packet[1u + axis * 2u],
                    &packet[2u + axis * 2u],
                    &packet[17u + axis],
                    true,
                    accel[axis]);
        encode_axis(&packet[7u + axis * 2u],
                    &packet[8u + axis * 2u],
                    &packet[17u + axis],
                    false,
                    gyro[axis]);
    }
    packet[13] = 0x12u;
    packet[14] = 0x34u;
    packet[15] = 0x01u;
    packet[16] = 0x2cu;
}

static void test_sign_extension(void)
{
    require_true(icm42688_fifo_sign_extend20(0u) == 0, "zero");
    require_true(icm42688_fifo_sign_extend20(0x7ffffu) == 524287,
                 "positive maximum");
    require_true(icm42688_fifo_sign_extend20(0x80000u) == -524288,
                 "negative minimum");
    require_true(icm42688_fifo_sign_extend20(0xfffffu) == -1,
                 "negative one");
}

static void test_decode_boundaries(void)
{
    const int32_t accel[3] = {524287, -524287, 17};
    const int32_t gyro[3] = {-1, 123456, -123456};
    uint8_t packet[ICM42688_FIFO_PACKET_SIZE];
    icm42688_fifo_packet_t decoded;

    make_packet(packet, accel, gyro);
    require_true(icm42688_fifo_decode_packet(packet, sizeof(packet), &decoded) ==
                     ICM42688_FIFO_CODEC_OK,
                 "valid packet");
    for (size_t axis = 0u; axis < 3u; ++axis) {
        require_true(decoded.accel[axis] == accel[axis], "accel round trip");
        require_true(decoded.gyro[axis] == gyro[axis], "gyro round trip");
    }
    require_true(decoded.temperature_raw == 0x1234, "temperature");
    require_true(decoded.timestamp_raw == 300u, "timestamp");
}

static void test_rejections(void)
{
    const int32_t good[3] = {0, 0, 0};
    const int32_t invalid[3] = {ICM42688_FIFO_INVALID_20BIT, 0, 0};
    uint8_t packet[ICM42688_FIFO_PACKET_SIZE];
    icm42688_fifo_packet_t decoded;

    make_packet(packet, good, good);
    require_true(icm42688_fifo_decode_packet(packet, sizeof(packet) - 1u,
                                             &decoded) ==
                     ICM42688_FIFO_CODEC_TRUNCATED,
                 "truncated packet");
    packet[0] = 0u;
    require_true(icm42688_fifo_decode_packet(packet, sizeof(packet), &decoded) ==
                     ICM42688_FIFO_CODEC_BAD_HEADER,
                 "bad header");
    make_packet(packet, invalid, good);
    require_true(icm42688_fifo_decode_packet(packet, sizeof(packet), &decoded) ==
                     ICM42688_FIFO_CODEC_INVALID_SAMPLE,
                 "invalid sentinel");
}

static void test_physical_conversion_and_timing(void)
{
    const int32_t accel[3] = {32768, 0, -32768};
    const int32_t gyro[3] = {15010, -15010, 0};
    uint8_t packet[ICM42688_FIFO_PACKET_SIZE];
    icm42688_fifo_packet_t decoded;
    icm42688_fifo_physical_t physical;
    icm42688_fifo_timing_config_t timing;
    bool valid = false;

    make_packet(packet, accel, gyro);
    packet[13] = 0u;
    packet[14] = 0u;
    require_true(icm42688_fifo_decode_packet(
                     packet, sizeof(packet), &decoded) ==
                     ICM42688_FIFO_CODEC_OK,
                 "physical decode");
    require_true(icm42688_fifo_packet_to_physical(&decoded, &physical),
                 "physical conversion");
    require_true(fabsf(physical.accel_g[0] - 1.0f) < 1.0e-7f,
                 "accel scale");
    require_true(physical.temperature_cdeg == 2500 &&
                     physical.temperature_valid,
                 "temperature scale");
    require_true(physical.clip_flags == 0u, "no clipping");

    require_true(icm42688_fifo_timing_config_for_odr(1000u, &timing),
                 "timing profile");
    require_true(icm42688_fifo_timestamp_delta_us(
                     938u, &timing, &valid) == 1001u &&
                     valid,
                 "internal-RC delta scaling");
    require_true(icm42688_fifo_timestamp_delta_us(
                     0u, &timing, &valid) == 1000u &&
                     !valid,
                 "invalid delta fallback");
    require_true(!icm42688_fifo_timing_config_for_odr(1234u, &timing),
                 "unsupported timing profile");
    require_true(
        icm42688_fifo_timing_config_for_odr_and_clock(
            1000u, ICM42688_FIFO_CLOCK_EXTERNAL_RTC,
            ICM42688_FIFO_TIMESTAMP_RTC_TICK,
            32000u, &timing) &&
            timing.scale_numerator == 125u &&
            timing.scale_denominator == 4u,
        "32.000 kHz RTC tick uses the exact 125/4 timestamp scale");
    require_true(icm42688_fifo_timestamp_delta_us(
                     32u, &timing, &valid) == 1000u &&
                     valid,
                 "external-RTC tick delta scaling");
    require_true(
        icm42688_fifo_timing_config_for_odr_and_clock(
            1000u, ICM42688_FIFO_CLOCK_EXTERNAL_RTC,
            ICM42688_FIFO_TIMESTAMP_RTC_TICK,
            32768u, &timing) &&
            timing.scale_numerator == 15625u &&
            timing.scale_denominator == 512u,
        "32.768 kHz RTC tick scale is exact");
    require_true(timing.nominal_delta_us == 977u,
                 "32.768 kHz: actual 1024 Hz nominal period rounds to 977 us");
    require_true(icm42688_fifo_timestamp_delta_us(32u, &timing, &valid) == 977u && valid,
                 "REV07 consecutive sample timing");
    require_true(
        icm42688_fifo_timing_config_for_odr_and_clock(
            1000u, ICM42688_FIFO_CLOCK_EXTERNAL_RTC,
            ICM42688_FIFO_TIMESTAMP_RTC_TICK,
            50000u, &timing) &&
            timing.scale_numerator == 20u &&
            timing.scale_denominator == 1u,
        "50 kHz characterized boundary has an exact reduced scale");
    require_true(
        icm42688_fifo_timing_config_for_odr_and_clock(
            1000u, ICM42688_FIFO_CLOCK_EXTERNAL_RTC,
            ICM42688_FIFO_TIMESTAMP_1US_DOMAIN,
            32000u, &timing) &&
            timing.scale_numerator == 128u &&
            timing.scale_denominator == 125u,
        "external 1-us timestamp mode remains explicit and exact");
    require_true(
        !icm42688_fifo_timing_config_for_odr_and_clock(
            1000u, ICM42688_FIFO_CLOCK_EXTERNAL_RTC,
            ICM42688_FIFO_TIMESTAMP_RTC_TICK,
            30000u, &timing) &&
        !icm42688_fifo_timing_config_for_odr_and_clock(
            1000u, ICM42688_FIFO_CLOCK_EXTERNAL_RTC,
            ICM42688_FIFO_TIMESTAMP_RTC_TICK,
            50001u, &timing) &&
        !icm42688_fifo_timing_config_for_odr_and_clock(
            1000u, ICM42688_FIFO_CLOCK_INTERNAL,
            ICM42688_FIFO_TIMESTAMP_1US_DOMAIN,
            32000u, &timing) &&
        !icm42688_fifo_timing_config_for_odr_and_clock(
            1000u, (icm42688_fifo_clock_source_t)2,
            ICM42688_FIFO_TIMESTAMP_1US_DOMAIN,
            0u, &timing),
        "uncharacterized or contradictory clock configurations fail closed");
    require_true(
        !icm42688_fifo_timing_config_for_odr_and_clock(
            1000u, ICM42688_FIFO_CLOCK_INTERNAL,
            ICM42688_FIFO_TIMESTAMP_RTC_TICK,
            0u, &timing),
        "unqualified internal RTC-tick mode fails closed");
    require_true(icm42688_fifo_timestamp_delta_us(
                     1u, NULL, &valid) == 0u &&
                     !valid,
                 "null timing rejected");
    require_true(!icm42688_fifo_packet_to_physical(NULL, &physical),
                 "null physical input rejected");
}

static uint64_t rounded_sensor_time_us(uint64_t raw_count_sum)
{
    return (raw_count_sum * UINT64_C(32) + UINT64_C(15)) /
           UINT64_C(30);
}

static void test_timestamp_accumulator_is_cumulative_at_every_odr(void)
{
    static const struct {
        uint32_t odr_hz;
        uint16_t raw_delta;
    } profiles[] = {
        {1000u, 938u},
        {2000u, 469u},
        {4000u, 234u},
        {8000u, 117u},
    };

    for (size_t profile = 0u;
         profile < sizeof(profiles) / sizeof(profiles[0]);
         ++profile) {
        icm42688_fifo_timestamp_accumulator_t accumulator;
        icm42688_fifo_timing_config_t timing;
        uint64_t timestamp_us = UINT64_C(17);
        uint64_t raw_count_sum = 0u;
        uint64_t independently_rounded_sum = UINT64_C(17);

        require_true(icm42688_fifo_timing_config_for_odr(
                         profiles[profile].odr_hz, &timing),
                     "all production ODR timing profiles exist");
        icm42688_fifo_timestamp_accumulator_reset(&accumulator);
        for (uint32_t sample = 0u; sample < 60u; ++sample) {
            uint64_t previous_timestamp_us = timestamp_us;
            uint16_t delta_us = 0u;
            bool valid = false;

            require_true(
                icm42688_fifo_timestamp_accumulator_advance(
                    &accumulator, profiles[profile].raw_delta,
                    &timing, &timestamp_us, &delta_us, &valid),
                "cumulative timestamp advance succeeds");
            raw_count_sum += profiles[profile].raw_delta;
            independently_rounded_sum +=
                ((uint64_t)profiles[profile].raw_delta *
                     timing.scale_numerator +
                 timing.scale_denominator / 2u) /
                timing.scale_denominator;
            require_true(valid,
                         "nominal production delta remains valid");
            require_true(
                timestamp_us ==
                    UINT64_C(17) +
                        rounded_sensor_time_us(raw_count_sum),
                "timeline equals one rounding of total raw counts");
            require_true(
                delta_us ==
                    (uint16_t)(timestamp_us -
                               previous_timestamp_us),
                "reported delta matches cumulative timeline");
            require_true(
                accumulator.remainder_numerator ==
                    (uint16_t)((UINT64_C(15) +
                                raw_count_sum * UINT64_C(32)) %
                               UINT64_C(30)),
                "fractional carry is retained exactly");
        }
        require_true(
            timestamp_us != independently_rounded_sum,
            "cumulative conversion removes per-packet rounding drift");
    }
}

static void test_timestamp_accumulator_has_zero_long_run_bias(void)
{
    static const uint32_t odrs_hz[] = {
        1000u, 2000u, 4000u, 8000u
    };
    const uint32_t exact_cycles = 10000u;

    /*
     * Each profile distributes 1875 raw ticks over 2/4/8/16 samples.
     * At 32/30 us per tick that is exactly 2000 us per pattern, matching
     * every production ODR without assuming independently rounded packets.
     */
    for (size_t profile = 0u;
         profile < sizeof(odrs_hz) / sizeof(odrs_hz[0]);
         ++profile) {
        const uint32_t pattern_length = 2u << profile;
        const uint16_t base_raw =
            (uint16_t)(1875u / pattern_length);
        const uint32_t extra_raw =
            1875u % pattern_length;
        icm42688_fifo_timestamp_accumulator_t accumulator;
        icm42688_fifo_timing_config_t timing;
        uint64_t timestamp_us = 0u;

        require_true(icm42688_fifo_timing_config_for_odr(
                         odrs_hz[profile], &timing),
                     "long-run ODR timing profile");
        icm42688_fifo_timestamp_accumulator_reset(&accumulator);
        for (uint32_t cycle = 0u; cycle < exact_cycles; ++cycle) {
            for (uint32_t sample = 0u;
                 sample < pattern_length;
                 ++sample) {
                const uint16_t raw_delta =
                    (uint16_t)(base_raw +
                               (sample < extra_raw ? 1u : 0u));
                bool valid = false;

                require_true(
                    icm42688_fifo_timestamp_accumulator_advance(
                        &accumulator, raw_delta, &timing,
                        &timestamp_us, NULL, &valid) &&
                        valid,
                    "long-run timestamp sample remains valid");
            }
        }
        require_true(
            timestamp_us ==
                (uint64_t)exact_cycles * UINT64_C(2000) &&
                accumulator.remainder_numerator == 15u,
            "32/30 conversion has zero long-run rounding bias");
    }
}

static void test_external_rtc_accumulator_has_zero_long_run_bias(void)
{
    static const uint32_t odrs_hz[] = {
        1000u, 2000u, 4000u, 8000u
    };
    const uint32_t exact_cycles = 1000u;

    /*
     * At 32.000 kHz with TMST_RES=1, 32/16/8/4 RTC ticks represent the
     * exact sample intervals at 1/2/4/8 kHz. A 16-ms pattern always contains
     * 512 raw ticks and converts exactly using the 125/4 scale.
     */
    for (size_t profile = 0u;
         profile < sizeof(odrs_hz) / sizeof(odrs_hz[0]);
         ++profile) {
        const uint32_t pattern_length = 16u << profile;
        const uint16_t base_raw =
            (uint16_t)(512u / pattern_length);
        const uint32_t extra_raw =
            512u % pattern_length;
        icm42688_fifo_timestamp_accumulator_t accumulator;
        icm42688_fifo_timing_config_t timing;
        uint64_t timestamp_us = 0u;

        require_true(
            icm42688_fifo_timing_config_for_odr_and_clock(
                odrs_hz[profile],
                ICM42688_FIFO_CLOCK_EXTERNAL_RTC,
                ICM42688_FIFO_TIMESTAMP_RTC_TICK,
                32000u, &timing),
            "external-RTC ODR timing profile");
        icm42688_fifo_timestamp_accumulator_reset(&accumulator);
        for (uint32_t cycle = 0u; cycle < exact_cycles; ++cycle) {
            for (uint32_t sample = 0u;
                 sample < pattern_length;
                 ++sample) {
                const uint16_t raw_delta =
                    (uint16_t)(base_raw +
                               (sample < extra_raw ? 1u : 0u));
                bool valid = false;

                require_true(
                    icm42688_fifo_timestamp_accumulator_advance(
                        &accumulator, raw_delta, &timing,
                        &timestamp_us, NULL, &valid) &&
                        valid,
                    "external-RTC timestamp sample remains valid");
            }
        }
        require_true(
            timestamp_us ==
                (uint64_t)exact_cycles * UINT64_C(16000) &&
                accumulator.remainder_numerator == 2u,
            "125/4 RTC-tick conversion has zero long-run rounding bias");
    }
}

static void test_timestamp_accumulator_fallback_reset_and_failures(void)
{
    icm42688_fifo_timestamp_accumulator_t accumulator;
    icm42688_fifo_timestamp_accumulator_t before;
    icm42688_fifo_timing_config_t timing;
    icm42688_fifo_timing_config_t changed_timing;
    uint64_t timestamp_us = UINT64_C(100);
    uint64_t before_timestamp_us;
    uint16_t delta_us = UINT16_MAX;
    uint16_t remainder_after_valid;
    bool valid = false;

    require_true(icm42688_fifo_timing_config_for_odr(
                     1000u, &timing),
                 "fallback timing profile");
    icm42688_fifo_timestamp_accumulator_reset(&accumulator);
    require_true(
        icm42688_fifo_timestamp_accumulator_advance(
            &accumulator, 938u, &timing, &timestamp_us,
            &delta_us, &valid) &&
            valid && delta_us == 1001u &&
            timestamp_us == UINT64_C(1101),
        "first valid delta establishes rounded phase");
    remainder_after_valid = accumulator.remainder_numerator;

    require_true(
        icm42688_fifo_timestamp_accumulator_advance(
            &accumulator, 0u, &timing, &timestamp_us,
            &delta_us, &valid) &&
            !valid && delta_us == timing.nominal_delta_us &&
            timestamp_us == UINT64_C(2101) &&
            accumulator.remainder_numerator ==
                remainder_after_valid,
        "invalid raw delta uses nominal fallback without losing carry");
    require_true(
        icm42688_fifo_timestamp_accumulator_advance(
            &accumulator, 938u, &timing, &timestamp_us,
            &delta_us, &valid) &&
            valid && timestamp_us ==
                UINT64_C(100) + UINT64_C(1000) +
                    rounded_sensor_time_us(UINT64_C(1876)),
        "valid conversion resumes from pre-fallback raw phase");

    icm42688_fifo_timestamp_accumulator_reset(&accumulator);
    require_true(
        accumulator.remainder_numerator == 0u &&
            accumulator.scale_numerator == 0u &&
            accumulator.scale_denominator == 0u,
        "explicit reset clears the timestamp domain");
    timestamp_us = 0u;
    require_true(
        icm42688_fifo_timestamp_accumulator_advance(
            &accumulator, 938u, &timing, &timestamp_us,
            &delta_us, &valid) &&
            timestamp_us == rounded_sensor_time_us(938u),
        "first conversion after reset starts a new rounded domain");

    before = accumulator;
    before_timestamp_us = timestamp_us;
    changed_timing = timing;
    changed_timing.scale_denominator++;
    delta_us = UINT16_MAX;
    valid = true;
    require_true(
        !icm42688_fifo_timestamp_accumulator_advance(
            &accumulator, 938u, &changed_timing,
            &timestamp_us, &delta_us, &valid) &&
            memcmp(&accumulator, &before, sizeof(before)) == 0 &&
            timestamp_us == before_timestamp_us &&
            delta_us == 0u && !valid,
        "scale change is rejected transactionally");

    before = accumulator;
    timestamp_us = UINT64_MAX;
    require_true(
        !icm42688_fifo_timestamp_accumulator_advance(
            &accumulator, 938u, &timing, &timestamp_us,
            &delta_us, &valid) &&
            memcmp(&accumulator, &before, sizeof(before)) == 0 &&
            timestamp_us == UINT64_MAX,
        "timestamp overflow is rejected transactionally");

    changed_timing = timing;
    changed_timing.minimum_delta_us =
        (uint16_t)(changed_timing.nominal_delta_us + 1u);
    timestamp_us = 0u;
    icm42688_fifo_timestamp_accumulator_reset(&accumulator);
    require_true(
        !icm42688_fifo_timestamp_accumulator_advance(
            &accumulator, 938u, &changed_timing,
            &timestamp_us, &delta_us, &valid) &&
            accumulator.scale_denominator == 0u &&
            timestamp_us == 0u,
        "incoherent fallback bounds are rejected");

    accumulator.remainder_numerator = 1u;
    require_true(
        !icm42688_fifo_timestamp_accumulator_advance(
            &accumulator, 938u, &timing, &timestamp_us,
            &delta_us, &valid),
        "corrupt uninitialized state is rejected");
    icm42688_fifo_timestamp_accumulator_reset(NULL);
}

int main(void)
{
    test_sign_extension();
    test_decode_boundaries();
    test_rejections();
    test_physical_conversion_and_timing();
    test_timestamp_accumulator_is_cumulative_at_every_odr();
    test_timestamp_accumulator_has_zero_long_run_bias();
    test_external_rtc_accumulator_has_zero_long_run_bias();
    test_timestamp_accumulator_fallback_reset_and_failures();
    puts("PASS: icm42688 FIFO codec");
    return 0;
}
