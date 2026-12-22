/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Platform-independent ICM-42688-P high-resolution FIFO packet decoder.
 */

#ifndef ICM42688_FIFO_CODEC_H
#define ICM42688_FIFO_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ICM42688_FIFO_PACKET_SIZE 20u
#define ICM42688_FIFO_INVALID_20BIT (-524288)
#define ICM42688_FIFO_ACCEL_COUNTS_PER_G 32768.0f
#define ICM42688_FIFO_GYRO_RAD_PER_COUNT 0.000066619793949482f

#define ICM42688_FIFO_CLIP_ACCEL_X (UINT8_C(1) << 0)
#define ICM42688_FIFO_CLIP_ACCEL_Y (UINT8_C(1) << 1)
#define ICM42688_FIFO_CLIP_ACCEL_Z (UINT8_C(1) << 2)
#define ICM42688_FIFO_CLIP_GYRO_X  (UINT8_C(1) << 3)
#define ICM42688_FIFO_CLIP_GYRO_Y  (UINT8_C(1) << 4)
#define ICM42688_FIFO_CLIP_GYRO_Z  (UINT8_C(1) << 5)
#define ICM42688_FIFO_CLIP_ACCEL_MASK UINT8_C(0x07)
#define ICM42688_FIFO_CLIP_GYRO_MASK  UINT8_C(0x38)

typedef enum {
    ICM42688_FIFO_CODEC_OK = 0,
    ICM42688_FIFO_CODEC_NULL,
    ICM42688_FIFO_CODEC_TRUNCATED,
    ICM42688_FIFO_CODEC_BAD_HEADER,
    ICM42688_FIFO_CODEC_INVALID_SAMPLE,
} icm42688_fifo_codec_status_t;

typedef struct {
    uint8_t header;
    int32_t accel[3];
    int32_t gyro[3];
    int16_t temperature_raw;
    uint16_t timestamp_raw;
    bool accel_odr_changed;
    bool gyro_odr_changed;
} icm42688_fifo_packet_t;

typedef struct {
    float accel_g[3];
    float gyro_rad_s[3];
    int16_t temperature_cdeg;
    uint16_t timestamp_raw;
    uint8_t clip_flags;
    bool temperature_valid;
} icm42688_fifo_physical_t;

typedef struct {
    uint16_t nominal_delta_us;
    uint16_t minimum_delta_us;
    uint16_t maximum_delta_us;
    uint16_t scale_numerator;
    uint16_t scale_denominator;
} icm42688_fifo_timing_config_t;

typedef enum {
    ICM42688_FIFO_CLOCK_INTERNAL = 0,
    ICM42688_FIFO_CLOCK_EXTERNAL_RTC = 1,
} icm42688_fifo_clock_source_t;

typedef enum {
    ICM42688_FIFO_TIMESTAMP_1US_DOMAIN = 0,
    ICM42688_FIFO_TIMESTAMP_RTC_TICK = 1,
} icm42688_fifo_timestamp_resolution_t;

/*
 * Fractional state for converting a sequence of FIFO timestamp deltas.
 *
 * Rounding each packet independently introduces a deterministic
 * rate-dependent drift for fractional timestamp scales. This state carries
 * the rational remainder so the public integer-microsecond timeline equals
 * one round-to-nearest conversion of the complete accepted raw-count sum.
 *
 * scale_denominator == 0 denotes reset/uninitialized state. Call reset after a
 * full sensor timestamp-domain reset. A FIFO flush does not by itself require
 * reset: keeping the remainder avoids adding an artificial sub-microsecond
 * phase step to the surviving logical timeline.
 */
typedef struct {
    uint16_t remainder_numerator;
    uint16_t scale_numerator;
    uint16_t scale_denominator;
} icm42688_fifo_timestamp_accumulator_t;

int32_t icm42688_fifo_sign_extend20(uint32_t value);
bool icm42688_fifo_header_valid(uint8_t header);
icm42688_fifo_codec_status_t
icm42688_fifo_decode_packet(const uint8_t *packet,
                            size_t packet_length,
                            icm42688_fifo_packet_t *decoded);
bool icm42688_fifo_packet_to_physical(
    const icm42688_fifo_packet_t *decoded,
    icm42688_fifo_physical_t *physical);
bool icm42688_fifo_timing_config_for_odr(
    uint32_t odr_hz,
    icm42688_fifo_timing_config_t *config);
/*
 * Builds the FIFO timestamp conversion required by DS-000347 section 12.7.
 *
 * The qualified internal-clock mode uses the documented 32/30 scale in the
 * 1-us timestamp domain and requires external_rtc_hz == 0.
 *
 * External RTC mode accepts only the documented 31-50 kHz input range.
 * The 1-us timestamp domain uses 32768/external_rtc_hz. RTC-tick resolution,
 * which is the mode used by TDK's reference CLKIN sequence, uses
 * 1000000/external_rtc_hz microseconds per raw count. Ratios are reduced
 * exactly before storage.
 */
bool icm42688_fifo_timing_config_for_odr_and_clock(
    uint32_t odr_hz,
    icm42688_fifo_clock_source_t clock_source,
    icm42688_fifo_timestamp_resolution_t timestamp_resolution,
    uint32_t external_rtc_hz,
    icm42688_fifo_timing_config_t *config);
uint16_t icm42688_fifo_timestamp_delta_us(
    uint16_t raw_delta,
    const icm42688_fifo_timing_config_t *config,
    bool *timestamp_valid);
void icm42688_fifo_timestamp_accumulator_reset(
    icm42688_fifo_timestamp_accumulator_t *accumulator);
/*
 * Advances timestamp_us on both valid raw deltas and invalid-delta nominal
 * fallback. timestamp_valid reports whether raw_delta was accepted. The
 * function returns false only for an invalid call/configuration, a scale
 * change without reset, or uint64_t timestamp overflow; those failures leave
 * the accumulator and timestamp unchanged.
 */
bool icm42688_fifo_timestamp_accumulator_advance(
    icm42688_fifo_timestamp_accumulator_t *accumulator,
    uint16_t raw_delta,
    const icm42688_fifo_timing_config_t *config,
    uint64_t *timestamp_us,
    uint16_t *delta_us,
    bool *timestamp_valid);

#ifdef __cplusplus
}
#endif

#endif
