/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Fixed-coefficient anti-alias filtering for the characterized IMU rates.
 */

#ifndef IMU_CORE_FILTER_H
#define IMU_CORE_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_ANTIALIAS_SECTION_COUNT 2u

typedef struct {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
} imu_biquad_coefficients_t;

typedef struct {
    imu_biquad_coefficients_t coefficients[IMU_ANTIALIAS_SECTION_COUNT];
    float z1[3][IMU_ANTIALIAS_SECTION_COUNT];
    float z2[3][IMU_ANTIALIAS_SECTION_COUNT];
    uint32_t sample_rate_hz;
    bool bypass;
    bool primed;
    bool initialized;
} imu_antialias_filter_t;

/*
 * The 1 kHz profile is a deliberate bypass. Higher-rate profiles use a
 * fourth-order 400 Hz Butterworth SOS cascade before reduction to 1 kHz.
 * Coefficients are generated offline and are part of each profile manifest.
 */
bool imu_antialias_filter_init(imu_antialias_filter_t *filter,
                               uint32_t sample_rate_hz);
void imu_antialias_filter_reset(imu_antialias_filter_t *filter);
/*
 * Re-express an initialized linear filter after adding a constant vector to
 * every future input. The state change is atomic and prevents a synthetic
 * low-pass transient. output_offset is the corresponding cascaded DC output
 * offset and may alias input_offset only through a separate object.
 */
bool imu_antialias_filter_rebase_input(
    imu_antialias_filter_t *filter,
    imu_vec3f_t input_offset,
    imu_vec3f_t *output_offset);
bool imu_antialias_filter_update(imu_antialias_filter_t *filter,
                                 imu_vec3f_t input,
                                 imu_vec3f_t *output);

#ifdef __cplusplus
}
#endif

#endif
