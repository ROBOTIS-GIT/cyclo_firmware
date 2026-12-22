/* SPDX-License-Identifier: Apache-2.0 */
#ifndef ICM_REALTIME_PACK_H
#define ICM_REALTIME_PACK_H

#include "icm_realtime_snapshot.h"
#include "icm42670p.h"
#include "imu_pipeline.h"

typedef struct {
  const float *bias_rad_s; /* Three axes, borrowed for the duration of the call. */
  uint32_t source_changes;
  uint16_t sample_count;
  uint8_t status;
  uint8_t result;
} icm_snapshot_calibration_t;

/* The caller owns an unpublished bank and sets sequence and hw_error.
 * All inputs must be valid. Every other public byte is written on every call. */
void icm_realtime_pack(icm_realtime_snapshot_t *snapshot,
                       const icm42670p_sample_t *sample,
                       const imu_pipeline_output_t *output,
                       const icm_snapshot_calibration_t *calibration);

#endif
