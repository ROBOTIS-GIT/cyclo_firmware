#ifndef STM32_SPI_LPDMA_DEADLINE_POLICY_H_
#define STM32_SPI_LPDMA_DEADLINE_POLICY_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Pure decision seam for the asynchronous transfer deadline.
 *
 * Unsigned subtraction intentionally provides the Cortex cycle-counter wrap
 * semantics. The configured transfer deadlines are many orders of magnitude
 * below UINT32_MAX cycles, so elapsed values remain unambiguous.
 */
typedef enum {
  STM32_SPI_LPDMA_DEADLINE_WAIT = 0,
  STM32_SPI_LPDMA_DEADLINE_ACCEPT,
  STM32_SPI_LPDMA_DEADLINE_ACCEPT_LATE_REAP,
  STM32_SPI_LPDMA_DEADLINE_FAIL_ERROR,
  STM32_SPI_LPDMA_DEADLINE_FAIL_TIMEOUT,
  STM32_SPI_LPDMA_DEADLINE_FAIL_PHYSICAL_LATE,
  STM32_SPI_LPDMA_DEADLINE_FAIL_UNPROVEN_LATE,
} stm32_spi_lpdma_deadline_result_t;

typedef struct {
  bool error_observed;
  bool transfer_done;
  bool cycle_counter_available;
  bool rx_done_cycle_valid;
  uint32_t start_cycle;
  uint32_t rx_done_cycle;
  uint32_t foreground_cycle;
  uint32_t timeout_cycles;
} stm32_spi_lpdma_deadline_observation_t;

static inline bool stm32_spi_lpdma_deadline_elapsed(
    uint32_t start_cycle,
    uint32_t observed_cycle,
    uint32_t timeout_cycles)
{
  /* Preserve the existing strict-'>' deadline boundary. */
  return (uint32_t)(observed_cycle - start_cycle) > timeout_cycles;
}

static inline stm32_spi_lpdma_deadline_result_t
stm32_spi_lpdma_deadline_classify(
    const stm32_spi_lpdma_deadline_observation_t *observation)
{
  bool foreground_late;

  if (observation == NULL || observation->error_observed) {
    return STM32_SPI_LPDMA_DEADLINE_FAIL_ERROR;
  }

  /*
   * Retain the library's legacy behavior on targets without a working cycle
   * counter. Both current STM32C5 applications prove CYCCNT before starting
   * their buses, but the shared driver does not impose that platform policy.
   */
  if (!observation->cycle_counter_available) {
    return observation->transfer_done ?
        STM32_SPI_LPDMA_DEADLINE_ACCEPT :
        STM32_SPI_LPDMA_DEADLINE_WAIT;
  }

  foreground_late = stm32_spi_lpdma_deadline_elapsed(
      observation->start_cycle,
      observation->foreground_cycle,
      observation->timeout_cycles);
  if (!observation->transfer_done) {
    return foreground_late ?
        STM32_SPI_LPDMA_DEADLINE_FAIL_TIMEOUT :
        STM32_SPI_LPDMA_DEADLINE_WAIT;
  }

  if (observation->rx_done_cycle_valid) {
    if (stm32_spi_lpdma_deadline_elapsed(
            observation->start_cycle,
            observation->rx_done_cycle,
            observation->timeout_cycles)) {
      return STM32_SPI_LPDMA_DEADLINE_FAIL_PHYSICAL_LATE;
    }
    return foreground_late ?
        STM32_SPI_LPDMA_DEADLINE_ACCEPT_LATE_REAP :
        STM32_SPI_LPDMA_DEADLINE_ACCEPT;
  }

  /*
   * Without a captured RX completion cycle, foreground observation before or
   * at the deadline proves the transfer completed on time. Observation after
   * the deadline cannot distinguish an on-time transfer from a late one.
   */
  return foreground_late ?
      STM32_SPI_LPDMA_DEADLINE_FAIL_UNPROVEN_LATE :
      STM32_SPI_LPDMA_DEADLINE_ACCEPT;
}

#endif /* STM32_SPI_LPDMA_DEADLINE_POLICY_H_ */
