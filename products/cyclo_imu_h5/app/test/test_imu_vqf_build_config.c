/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_vqf_build_config.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static imu_pipeline_config_t config_with_tau(float tau_acc_s)
{
  imu_pipeline_config_t config;

  memset(&config, 0, sizeof(config));
  config.vqf.tau_acc_s = tau_acc_s;
  return config;
}

static void test_fixed_initializer_preserves_exact_default(void)
{
  imu_pipeline_config_t config = config_with_tau(3.0f);

  assert(imu_vqf_apply_build_tau_acc(
      &config, IMU_VQF_CANONICAL_TAU_ACC_MS, true));
  assert(config.vqf.tau_acc_s == 3.0f);
}

static void test_fixed_initializer_rejects_noncanonical_config(void)
{
  imu_pipeline_config_t config = config_with_tau(3.0f);

  assert(!imu_vqf_apply_build_tau_acc(&config, 2000u, true));
  assert(config.vqf.tau_acc_s == 3.0f);

  config.vqf.tau_acc_s = 3.0000002384185791015625f;
  assert(!imu_vqf_apply_build_tau_acc(
      &config, IMU_VQF_CANONICAL_TAU_ACC_MS, true));
}

static void test_generic_initializer_converts_supported_tuning_values(void)
{
  static const struct {
    uint32_t milliseconds;
    float seconds;
  } cases[] = {
      {500u, 0.5f},
      {1000u, 1.0f},
      {1500u, 1.5f},
      {2000u, 2.0f},
      {3000u, 3.0f},
  };
  size_t index;

  for (index = 0u; index < sizeof(cases) / sizeof(cases[0]); ++index) {
    imu_pipeline_config_t config = config_with_tau(99.0f);

    assert(imu_vqf_apply_build_tau_acc(
        &config, cases[index].milliseconds, false));
    assert(config.vqf.tau_acc_s == cases[index].seconds);
  }
}

static void test_invalid_input_fails_closed(void)
{
  imu_pipeline_config_t config = config_with_tau(3.0f);

  assert(!imu_vqf_apply_build_tau_acc(NULL, 3000u, true));
  assert(!imu_vqf_apply_build_tau_acc(&config, 0u, false));
}

int main(void)
{
  test_fixed_initializer_preserves_exact_default();
  test_fixed_initializer_rejects_noncanonical_config();
  test_generic_initializer_converts_supported_tuning_values();
  test_invalid_input_fails_closed();
  puts("imu VQF build config tests passed");
  return 0;
}
