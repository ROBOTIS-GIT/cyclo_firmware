/* SPDX-License-Identifier: Apache-2.0 */
#include "imu_profile.h"
#include "cyclo_stm32_timebase.h"
#include "imu_pipeline.h"
#include <string.h>

#define ICM_IMU_PROFILE_MAGIC 0x494d5550u
#define ICM_SCHED_PROFILE_MAGIC 0x53434850u
#define ICM_IMU_PROFILE_VERSION 1u
#define ICM_SCHED_PROFILE_VERSION 1u
#define ICM_IMU_PROFILE_HEADER_WORDS 4u
#define ICM_IMU_PROFILE_WORDS_PER_PHASE 6u
#define ICM_SCHED_PROFILE_WORDS_PER_PHASE 4u
#define ICM_IMU_PROFILE_WORDS \
  (ICM_IMU_PROFILE_HEADER_WORDS + \
   (ICM_IMU_PROFILE_PHASE_COUNT * ICM_IMU_PROFILE_WORDS_PER_PHASE))
#define ICM_SCHED_PROFILE_WORDS \
  (ICM_IMU_PROFILE_HEADER_WORDS + \
   (ICM_SCHED_PROFILE_PHASE_COUNT * ICM_SCHED_PROFILE_WORDS_PER_PHASE))

__attribute__((used)) volatile uint32_t icm_imu_profile_probe[ICM_IMU_PROFILE_WORDS];
__attribute__((used)) volatile uint32_t icm_sched_profile_probe[ICM_SCHED_PROFILE_WORDS];

void imu_profile_detail_init(void)
{
  uint32_t phase;

  memset((void *)icm_imu_profile_probe, 0, sizeof(icm_imu_profile_probe));
  memset((void *)icm_sched_profile_probe, 0, sizeof(icm_sched_profile_probe));
  icm_imu_profile_probe[0] = ICM_IMU_PROFILE_MAGIC;
  icm_imu_profile_probe[1] = ICM_IMU_PROFILE_VERSION;
  icm_imu_profile_probe[2] = cyclo_stm32_timebase_cycles_per_us();
  icm_imu_profile_probe[3] = ICM_IMU_PROFILE_PHASE_COUNT;
  for (phase = 0u; phase < ICM_IMU_PROFILE_PHASE_COUNT; phase++) {
    const uint32_t base =
        ICM_IMU_PROFILE_HEADER_WORDS +
        (phase * ICM_IMU_PROFILE_WORDS_PER_PHASE);
    icm_imu_profile_probe[base + 1u] = UINT32_MAX;
  }
  icm_sched_profile_probe[0] = ICM_SCHED_PROFILE_MAGIC;
  icm_sched_profile_probe[1] = ICM_SCHED_PROFILE_VERSION;
  icm_sched_profile_probe[2] = cyclo_stm32_timebase_cycles_per_us();
  icm_sched_profile_probe[3] = ICM_SCHED_PROFILE_PHASE_COUNT;
}

void imu_profile_detail_observe(uint32_t phase, uint32_t cycles)
{
  uint32_t base;
  uint32_t count;
  uint64_t sum;

  if (phase >= ICM_IMU_PROFILE_PHASE_COUNT) {
    return;
  }

  base = ICM_IMU_PROFILE_HEADER_WORDS + (phase * ICM_IMU_PROFILE_WORDS_PER_PHASE);
  icm_imu_profile_probe[base + 0u] = cycles;
  if (cycles < icm_imu_profile_probe[base + 1u]) {
    icm_imu_profile_probe[base + 1u] = cycles;
  }
  if (cycles > icm_imu_profile_probe[base + 2u]) {
    icm_imu_profile_probe[base + 2u] = cycles;
  }
  sum = ((uint64_t)icm_imu_profile_probe[base + 4u] << 32u) |
        icm_imu_profile_probe[base + 3u];
  if (UINT64_MAX - sum < cycles) {
    sum = UINT64_MAX;
  } else {
    sum += cycles;
  }
  icm_imu_profile_probe[base + 3u] = (uint32_t)sum;
  icm_imu_profile_probe[base + 4u] = (uint32_t)(sum >> 32u);
  count = icm_imu_profile_probe[base + 5u];
  if (count < UINT32_MAX) {
    icm_imu_profile_probe[base + 5u] = count + 1u;
  }
}

uint32_t imu_pipeline_profile_cycles_now(void)
{
  return cyclo_stm32_timebase_cycles_now();
}

void imu_pipeline_profile_observe(uint32_t phase, uint32_t cycles)
{
  imu_profile_detail_observe(
      ICM_IMU_PROFILE_INGEST_VALIDATE_FIFO + phase, cycles);
}

void sched_profile_observe(uint32_t phase, uint32_t cycles)
{
  uint32_t base;
  uint32_t count;

  if (phase >= ICM_SCHED_PROFILE_PHASE_COUNT) {
    return;
  }

  base = ICM_IMU_PROFILE_HEADER_WORDS + (phase * ICM_SCHED_PROFILE_WORDS_PER_PHASE);
  icm_sched_profile_probe[base + 0u] = cycles;
  if (cycles > icm_sched_profile_probe[base + 1u]) {
    icm_sched_profile_probe[base + 1u] = cycles;
  }
  icm_sched_profile_probe[base + 2u] += cycles;
  count = icm_sched_profile_probe[base + 3u];
  if (count < UINT32_MAX) {
    icm_sched_profile_probe[base + 3u] = count + 1u;
  }
}
