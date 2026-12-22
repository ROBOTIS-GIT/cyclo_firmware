#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "services/c5_dxl_health.h"

static void update(c5_dxl_health_t *health,
                   c5_dxl_health_sample_t *sample,
                   uint32_t now_ms)
{
  c5_dxl_health_update(health, sample, now_ms);
}

static void test_repeated_errors_raise_and_clean_packets_clear_fault(void)
{
  c5_dxl_health_t health;
  c5_dxl_health_sample_t sample = {0};

  c5_dxl_health_init(&health);
  update(&health, &sample, 0u);

  sample.rx_error_count++;
  update(&health, &sample, 10u);
  assert(!c5_dxl_health_fault_active(&health));
  sample.rx_error_count++;
  update(&health, &sample, 20u);
  assert(!c5_dxl_health_fault_active(&health));
  sample.rx_error_count++;
  update(&health, &sample, 30u);
  assert(c5_dxl_health_fault_active(&health));

  sample.rx_packet_count += 2u;
  update(&health, &sample, 40u);
  assert(c5_dxl_health_fault_active(&health));
  sample.rx_error_count++;
  update(&health, &sample, 50u);
  sample.rx_packet_count += 2u;
  update(&health, &sample, 60u);
  assert(c5_dxl_health_fault_active(&health));
  sample.rx_packet_count++;
  update(&health, &sample, 70u);
  assert(!c5_dxl_health_fault_active(&health));
}

static void test_success_or_elapsed_window_breaks_error_streak(void)
{
  c5_dxl_health_t health;
  c5_dxl_health_sample_t sample = {0};

  c5_dxl_health_init(&health);
  update(&health, &sample, 0u);
  sample.tx_abort_count += 2u;
  update(&health, &sample, 10u);
  sample.rx_packet_count++;
  update(&health, &sample, 20u);
  sample.rx_overflow_count += 2u;
  update(&health, &sample, 30u);
  assert(!c5_dxl_health_fault_active(&health));

  sample.tx_patch_error_count++;
  update(&health, &sample, 1040u);
  assert(!c5_dxl_health_fault_active(&health));
  sample.tx_patch_error_count += 2u;
  update(&health, &sample, 1050u);
  assert(c5_dxl_health_fault_active(&health));
}

static void test_counter_wrap_is_counted(void)
{
  c5_dxl_health_t health;
  c5_dxl_health_sample_t sample = {
    .rx_error_count = UINT32_MAX - 1u,
  };

  c5_dxl_health_init(&health);
  update(&health, &sample, 0u);
  sample.rx_error_count = 1u;
  update(&health, &sample, 10u);
  assert(c5_dxl_health_fault_active(&health));
}

static void test_packets_do_not_hide_errors_in_same_sample(void)
{
  c5_dxl_health_t health;
  c5_dxl_health_sample_t sample = {0};

  c5_dxl_health_init(&health);
  update(&health, &sample, 0u);

  for (uint32_t now_ms = 10u; now_ms <= 30u; now_ms += 10u) {
    sample.rx_packet_count++;
    sample.rx_overflow_count++;
    update(&health, &sample, now_ms);
  }

  assert(c5_dxl_health_fault_active(&health));
}

static void test_mixed_sample_is_not_clean_recovery(void)
{
  c5_dxl_health_t health;
  c5_dxl_health_sample_t sample = {0};

  c5_dxl_health_init(&health);
  update(&health, &sample, 0u);

  sample.rx_error_count += C5_DXL_HEALTH_ERROR_THRESHOLD;
  update(&health, &sample, 10u);
  assert(c5_dxl_health_fault_active(&health));

  sample.rx_packet_count += C5_DXL_HEALTH_RECOVERY_PACKETS;
  sample.tx_abort_count++;
  update(&health, &sample, 20u);
  assert(c5_dxl_health_fault_active(&health));

  sample.rx_packet_count += C5_DXL_HEALTH_RECOVERY_PACKETS;
  update(&health, &sample, 30u);
  assert(!c5_dxl_health_fault_active(&health));
}

/* At 1 ms, clean packets between errors are visible to the detector. */
static void test_interleaved_errors_at_one_ms(void)
{
  c5_dxl_health_t health;
  c5_dxl_health_sample_t sample = {0};
  c5_dxl_health_init(&health);
  update(&health, &sample, 0u);

  for (uint32_t ms = 1u; ms <= 5u; ++ms) {
    if (ms % 2u == 1u) {
      ++sample.rx_error_count;
    } else {
      ++sample.rx_packet_count;
    }
    update(&health, &sample, ms);
    assert(!c5_dxl_health_fault_active(&health));
  }

  ++sample.rx_error_count;
  update(&health, &sample, 6u);
  assert(!c5_dxl_health_fault_active(&health));
  ++sample.rx_error_count;
  update(&health, &sample, 7u);
  assert(c5_dxl_health_fault_active(&health));

  for (uint32_t ms = 8u; ms <= 10u; ++ms) {
    ++sample.rx_packet_count;
    update(&health, &sample, ms);
    assert(c5_dxl_health_fault_active(&health) == (ms < 10u));
  }
}

int main(void)
{
  test_repeated_errors_raise_and_clean_packets_clear_fault();
  test_success_or_elapsed_window_breaks_error_streak();
  test_counter_wrap_is_counted();
  test_packets_do_not_hide_errors_in_same_sample();
  test_mixed_sample_is_not_clean_recovery();
  test_interleaved_errors_at_one_ms();
  puts("K1 C5 DXL health policy tests passed");
  return 0;
}
