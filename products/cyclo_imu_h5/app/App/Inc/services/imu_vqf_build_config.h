/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Build-time VQF tuning applied at the application/pipeline boundary.
 */

#ifndef IMU_VQF_BUILD_CONFIG_H
#define IMU_VQF_BUILD_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu_pipeline.h"

#define IMU_VQF_CANONICAL_TAU_ACC_MS UINT32_C(3000)

/*
 * The fixed 1 kHz VQF initializer is deliberately bit-exact with the pinned
 * production defaults.  Do not overwrite its 3.0f tau with the rounded result
 * of a unit conversion.  Non-default builds use the generic initializer and
 * receive the requested value explicitly.
 */
static inline bool imu_vqf_apply_build_tau_acc(
    imu_pipeline_config_t *config,
    uint32_t tau_acc_ms,
    bool use_fixed_default_1khz)
{
  if (config == NULL || tau_acc_ms == 0u) {
    return false;
  }

  if (use_fixed_default_1khz) {
    return tau_acc_ms == IMU_VQF_CANONICAL_TAU_ACC_MS &&
           config->vqf.tau_acc_s == 3.0f;
  }

  config->vqf.tau_acc_s = (float)tau_acc_ms / 1000.0f;
  return config->vqf.tau_acc_s > 0.0f;
}

#endif /* IMU_VQF_BUILD_CONFIG_H */
