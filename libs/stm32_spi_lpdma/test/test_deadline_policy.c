#include "stm32_spi_lpdma_deadline_policy.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static stm32_spi_lpdma_deadline_observation_t
default_observation(void)
{
  const stm32_spi_lpdma_deadline_observation_t observation = {
    .transfer_done = true,
    .cycle_counter_available = true,
    .rx_done_cycle_valid = true,
    .start_cycle = UINT32_C(10000),
    .rx_done_cycle = UINT32_C(10050),
    .foreground_cycle = UINT32_C(10100),
    .timeout_cycles = UINT32_C(1000),
  };

  return observation;
}

static void test_on_time_rx_is_accepted_after_late_reap(void)
{
  stm32_spi_lpdma_deadline_observation_t observation =
      default_observation();

  observation.foreground_cycle =
      observation.start_cycle + UINT32_C(4000);
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_ACCEPT_LATE_REAP);
}

static void test_physical_late_completion_is_rejected(void)
{
  stm32_spi_lpdma_deadline_observation_t observation =
      default_observation();

  observation.rx_done_cycle =
      observation.start_cycle + observation.timeout_cycles + UINT32_C(1);
  observation.foreground_cycle = observation.rx_done_cycle;
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_FAIL_PHYSICAL_LATE);
}

static void test_invalid_capture_is_fail_closed_only_after_deadline(void)
{
  stm32_spi_lpdma_deadline_observation_t observation =
      default_observation();

  observation.rx_done_cycle_valid = false;
  observation.foreground_cycle =
      observation.start_cycle + observation.timeout_cycles;
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_ACCEPT);

  observation.foreground_cycle++;
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_FAIL_UNPROVEN_LATE);
}

static void test_strict_boundary_applies_to_wait_and_physical_rx(void)
{
  stm32_spi_lpdma_deadline_observation_t observation =
      default_observation();

  observation.transfer_done = false;
  observation.rx_done_cycle_valid = false;
  observation.foreground_cycle =
      observation.start_cycle + observation.timeout_cycles;
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_WAIT);

  observation.foreground_cycle++;
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_FAIL_TIMEOUT);

  observation = default_observation();
  observation.rx_done_cycle =
      observation.start_cycle + observation.timeout_cycles;
  observation.foreground_cycle =
      observation.rx_done_cycle + UINT32_C(2000);
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_ACCEPT_LATE_REAP);
}

static void test_unsigned_elapsed_handles_cycle_wrap(void)
{
  stm32_spi_lpdma_deadline_observation_t observation =
      default_observation();

  observation.start_cycle = UINT32_C(0xffffff00);
  observation.timeout_cycles = UINT32_C(1000);
  observation.rx_done_cycle =
      observation.start_cycle + UINT32_C(500);
  observation.foreground_cycle =
      observation.start_cycle + UINT32_C(1500);
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_ACCEPT_LATE_REAP);

  observation.rx_done_cycle =
      observation.start_cycle + UINT32_C(1001);
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_FAIL_PHYSICAL_LATE);
}

static void test_error_is_authoritative_at_every_interleaving_point(void)
{
  stm32_spi_lpdma_deadline_observation_t observation =
      default_observation();

  observation.error_observed = true;
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_FAIL_ERROR);

  observation.transfer_done = false;
  observation.rx_done_cycle_valid = false;
  observation.foreground_cycle =
      observation.start_cycle + observation.timeout_cycles;
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_FAIL_ERROR);
}

static void test_no_cycle_counter_retains_legacy_behavior(void)
{
  stm32_spi_lpdma_deadline_observation_t observation =
      default_observation();

  observation.cycle_counter_available = false;
  observation.rx_done_cycle_valid = false;
  observation.foreground_cycle = UINT32_MAX;
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_ACCEPT);

  observation.transfer_done = false;
  assert(stm32_spi_lpdma_deadline_classify(&observation) ==
         STM32_SPI_LPDMA_DEADLINE_WAIT);
}

static void test_null_observation_fails_closed(void)
{
  assert(stm32_spi_lpdma_deadline_classify(NULL) ==
         STM32_SPI_LPDMA_DEADLINE_FAIL_ERROR);
}

int main(void)
{
  test_on_time_rx_is_accepted_after_late_reap();
  test_physical_late_completion_is_rejected();
  test_invalid_capture_is_fail_closed_only_after_deadline();
  test_strict_boundary_applies_to_wait_and_physical_rx();
  test_unsigned_elapsed_handles_cycle_wrap();
  test_error_is_authoritative_at_every_interleaving_point();
  test_no_cycle_counter_retains_legacy_behavior();
  test_null_observation_fails_closed();
  puts("stm32c5 SPI LPDMA deadline policy tests passed");
  return 0;
}
