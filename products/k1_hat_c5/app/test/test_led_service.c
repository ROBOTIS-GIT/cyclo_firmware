/* Host model of the timer registers. Exercise the production GRB encoder
 * and frame scheduler without assuming an electrical or DMA timing model. */
#include <assert.h>
#include <stdio.h>
#include "stm32_hal.h"
#include "services/bms_modbus_protocol.h"

uint32_t test_tick, test_dma_clocks, test_gpio_pins, test_gpio_af;
void (*test_dma_enable_hook)(DMA_Channel_TypeDef *);
static DMA_Channel_TypeDef led_dma;
static struct { uint32_t CR1, CR2, SMCR, DIER, CCER, PSC, ARR, CCR1, CCMR1,
                         BDTR, EGR, CNT, SR; } led_timer;
static struct { uint32_t BSRR; } led_gpio;
static struct { uint32_t APB2ENR; } led_rcc;
#define TIM1 (&led_timer)
#define GPIOA (&led_gpio)
#define RCC (&led_rcc)
#define TIM_CR1_CEN 1u
#define TIM_DIER_UDE 1u
#define TIM_CCER_CC1E 1u
#define TIM_CCMR1_OC1M_1 2u
#define TIM_CCMR1_OC1M_2 4u
#define TIM_CCMR1_OC1PE 8u
#define TIM_BDTR_MOE 1u
#define TIM_EGR_UG 1u
#define GPIO_BSRR_BR8 (1u << 24)
#define RCC_APB2ENR_TIM1EN 1u
#define LL_LPDMA1_CH2 (&led_dma)
#define LL_LPDMA1_REQUEST_TIM1_UPD 1u
#define LL_DMA_SRC_DATA_WIDTH_WORD 0u
#define LL_DMA_DEST_DATA_WIDTH_WORD 0u
#define HAL_GPIO_PULL_NO 0u
#define HAL_GPIO_SPEED_FREQ_VERY_HIGH 3u
#define HAL_GPIO_AF1_TIM1_CH1 1u
#define HAL_GPIO_PIN_RESET 0u
#define HAL_GPIOA 0u
#define HAL_GPIO_PIN_8 (1u << 8)
static inline void HAL_RCC_GPIOA_EnableClock(void) {}

#include "../App/Src/services/led_service.c"

/* Decode the outgoing PWM words in physical GRB order, returning 0xRRGGBB. */
static uint32_t pixel(unsigned index)
{
  const uint32_t *words = &s_pwm_words[24u * index];
  uint32_t grb = 0u;
  for (unsigned bit = 0; bit < 24; ++bit) {
    assert(words[bit] == 50u || words[bit] == 100u);
    grb = (grb << 1) | (words[bit] == 100u);
  }
  return ((grb & 0xff00u) << 8) | ((grb >> 8) & 0xff00u) | (grb & 0xffu);
}

static void show(uint16_t flags, uint8_t passthrough, uint32_t start)
{
  test_tick = start;
  led_service_set_system_status(0u, K1_PASSTHROUGH_STATE_DXL, 0u);
  led_service_set_system_status(flags, passthrough, 0u);
}

static void expect_pixels(uint32_t rgb)
{
  for (unsigned i = 0; i < K1_LED_COUNT_MAX; ++i) {
    assert(pixel(i) == (i < led_service_get_count() ? rgb : 0u));
  }
}

static void expect_solid(uint32_t now, uint32_t rgb)
{
  build_frame(now);
  expect_pixels(rgb);
}

static void test_alert(uint16_t flags, uint8_t stop, uint32_t half_ms,
                       uint32_t bright, uint32_t low)
{
  /* Exercise the real scheduler across tick wrap. A status refresh can happen
   * after app_run sampled the tick, or just before an edge. Neither should
   * restart the pattern or quantize it to the 40 ms refresh interval. */
  const uint32_t start = UINT32_MAX - 750u;
  show(flags, K1_PASSTHROUGH_STATE_DXL, start);
  for (uint32_t ms = 0; ms <= 6000u; ++ms) {
    test_tick = start + ms;
    if (ms == half_ms - 3u) flags |= K1_STATUS_FLAG_MASTER_SEEN;
    led_service_set_system_status(flags, K1_PASSTHROUGH_STATE_DXL, 0u);
    led_service_set_estop_active(stop);
    led_dma.flags |= LL_DMA_FLAG_TC;
    led_service_process(ms == 0u ? test_tick - 1u : test_tick);
    expect_pixels((ms / half_ms) % 2u ? low : bright);
  }
  led_dma.flags |= LL_DMA_FLAG_TC;
  led_service_process(test_tick);
  led_service_set_estop_active(0u);
}

static void test_delayed_dma(void)
{
  show(K1_STATUS_FLAG_DXL_TRANSPORT_FAULT, 0u, 4000u);
  led_service_process(test_tick);
  assert(led_dma.enabled);
  expect_pixels(0x8000ffu);

  /* A late transfer must leave the in-flight buffer intact and catch up
   * to the current half-cycle as soon as DMA releases it. */
  test_tick = 4257u;
  led_service_process(test_tick);
  expect_pixels(0x8000ffu);
  led_dma.flags |= LL_DMA_FLAG_TC;
  led_service_process(test_tick);
  expect_pixels(0x180030u);
  assert(led_dma.enabled);

  /* STOP wins on a retry, even when the failed frame was purple. */
  test_tick = 4258u;
  led_service_set_estop_active(1u);
  led_dma.flags |= LL_DMA_FLAG_DTE;
  led_service_process(test_tick);
  assert(led_dma.enabled);
  expect_pixels(0xff0000u);
  test_tick = 4508u;
  led_dma.flags |= LL_DMA_FLAG_TC;
  led_service_process(test_tick);
  expect_pixels(0x300000u);
  led_dma.flags |= LL_DMA_FLAG_TC;
  led_service_process(test_tick);
  led_service_set_estop_active(0u);
}

static void test_patterns(void)
{
  expect_solid(0u, 0x005050u);
  expect_solid(80u, 0x00ffffu);
  expect_solid(460u, 0x00bebeu);
  expect_solid(2000u, 0x005050u);
  for (unsigned mode = 0; mode < 3; ++mode) {
    show(mode == 0 ? K1_STATUS_FLAG_BOOTLOADER_PENDING : K1_STATUS_FLAG_PASSTHROUGH,
         mode == 1 ? K1_PASSTHROUGH_STATE_PENDING : K1_PASSTHROUGH_STATE_ACTIVE, 0u);
    expect_solid(0u, 0x000018u);
    expect_solid(350u, 0x00008bu);
    expect_solid(700u, 0x0000ffu);
    expect_solid(1050u, 0x00008bu);
    expect_solid(1400u, 0x000018u);
  }
  for (unsigned seen = 0; seen <= 1; ++seen) {
    show(K1_STATUS_FLAG_MASTER_TIMEOUT | (seen ? K1_STATUS_FLAG_MASTER_SEEN : 0u), 0u, 0u);
    for (unsigned i = 0; i <= K1_LED_COUNT_MAX; ++i) {
      build_frame(100u * i);
      assert(pixel(i % K1_LED_COUNT_MAX) == 0xffffffu);
      assert(pixel((i + 1u) % K1_LED_COUNT_MAX) == 0xd8d8d8u);
    }
  }
}

static void test_priority(void)
{
  /* test_k1_dxl_table independently checks policy selection for every mask.
   * Verify the actual first frame for that selection, with and without STOP. */
  static const uint32_t first[] = {
    [K1_SYSTEM_STATUS_NORMAL] = 0x005050u,
    [K1_SYSTEM_STATUS_MASTER_TIMEOUT] = 0xffffffu,
    [K1_SYSTEM_STATUS_ELRS_NO_SIGNAL] = 0xff00ffu,
    [K1_SYSTEM_STATUS_ELRS_FAILSAFE] = 0xff00ffu,
    [K1_SYSTEM_STATUS_PASSTHROUGH_PENDING] = 0x000018u,
    [K1_SYSTEM_STATUS_PASSTHROUGH_ACTIVE] = 0x000018u,
    [K1_SYSTEM_STATUS_BOOTLOADER_PENDING] = 0x000018u,
    [K1_SYSTEM_STATUS_FAULT] = 0x8000ffu,
    [K1_SYSTEM_STATUS_BMS_FAULT] = 0xffff00u,
    [K1_SYSTEM_STATUS_BMS_COMM_ERROR] = 0xffff00u,
  };
  for (uint16_t flags = 0; flags < 1024u; ++flags) {
    for (uint8_t pass = K1_PASSTHROUGH_STATE_PENDING;
         pass <= K1_PASSTHROUGH_STATE_ACTIVE; ++pass) {
      const uint8_t expected = k1_status_policy_select(flags, pass);
      show(flags, pass, 0u);
      build_frame(0u);
      assert(s_system_state == expected);
      assert(pixel(0) == first[expected]);
      led_service_set_estop_active(1u);
      expect_solid(0u, 0xff0000u);
      expect_solid(250u, 0x300000u);
      led_service_set_estop_active(0u);
    }
  }
  /* The overcurrent dwell suppresses the battery fault for the first second. */
  const uint16_t both = K1_STATUS_FLAG_BMS_FAULT | K1_STATUS_FLAG_DXL_TRANSPORT_FAULT;
  show(0u, 0u, 0u);
  led_service_set_system_status(both, 0u, K1_BMS_FAULT_CODE_OVERCURRENT);
  expect_solid(0u, 0x8000ffu);
  test_tick = 999u;
  led_service_set_system_status(both, 0u, K1_BMS_FAULT_CODE_OVERCURRENT);
  expect_solid(999u, 0x180030u);
  test_tick = 1000u;
  led_service_set_system_status(both, 0u, K1_BMS_FAULT_CODE_OVERCURRENT);
  expect_solid(1000u, 0xffff00u);
}

static void test_stop_and_user_modes(void)
{
  /* Changing the underlying status while stopped must not restart red. */
  show(K1_STATUS_FLAG_MASTER_TIMEOUT, 0u, 100u);
  test_tick = 812u;
  led_service_set_estop_active(1u);
  expect_solid(812u, 0xff0000u);
  show(K1_STATUS_FLAG_BMS_FAULT, 0u, 1080u);
  expect_solid(1080u, 0x300000u);
  led_service_set_estop_active(0u);
  expect_solid(1080u, 0xffff00u);

  led_service_set_count(5u);
  led_service_set_mode(K1_LED_MODE_USER_SOLID);
  led_service_set_user_rgb(21u, 50u, 30u);
  led_service_set_policy(K1_STATUS_LED_POLICY_USER_ONLY);
  expect_solid(1330u, 0x303000u);
  show(K1_STATUS_FLAG_BMS_COMM_ERROR, 0u, 1350u);
  expect_solid(1350u, 0x15321eu);
  led_service_set_policy(K1_STATUS_LED_POLICY_STATUS_ONLY);
  expect_solid(1350u, 0xffff00u);
  expect_solid(2350u, 0u);

  /* Safety indications retain the brightness floor even in OFF mode. */
  led_service_set_mode(K1_LED_MODE_OFF);
  led_service_set_policy(K1_STATUS_LED_POLICY_USER_ONLY);
  led_service_set_user_brightness(0u);
  show(K1_STATUS_FLAG_DXL_TRANSPORT_FAULT, 0u, 2400u);
  expect_solid(2400u, 0x100020u);
  expect_solid(2650u, 0x030006u);
  test_tick = 2660u;
  led_service_set_estop_active(1u);
  expect_solid(2660u, 0x200000u);
  expect_solid(2910u, 0x060000u);
  led_service_set_estop_active(0u);
  show(0u, 0u, 3000u);
  expect_solid(3000u, 0u);
}

int main(void)
{
  led_service_init();
  test_patterns();
  test_alert(0u, 1u, 250u, 0xff0000u, 0x300000u);
  test_alert(K1_STATUS_FLAG_DXL_TRANSPORT_FAULT, 0u, 250u, 0x8000ffu, 0x180030u);
  test_alert(K1_STATUS_FLAG_BMS_FAULT, 0u, 250u, 0xffff00u, 0x303000u);
  test_alert(K1_STATUS_FLAG_BMS_COMM_ERROR, 0u, 1000u, 0xffff00u, 0u);
  test_alert(K1_STATUS_FLAG_ELRS_NO_SIGNAL, 0u, 1000u, 0xff00ffu, 0u);
  test_alert(K1_STATUS_FLAG_CRSF_FAILSAFE, 0u, 250u, 0xff00ffu, 0x300030u);
  test_delayed_dma();
  test_priority();
  test_stop_and_user_modes();
  puts("C5 chest LED colors, PWM, cadence and priority passed");
  return 0;
}
