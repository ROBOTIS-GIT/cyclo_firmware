#include "services/led_service.h"

#include "dxl/k1_dxl_ct.h"
#include "services/k1_status_policy.h"
#include "stm32_hal.h"
#include "stm32c5xx.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_dma.h"

#include <stdint.h>
#include <string.h>

#define K1_LED_FRAME_PERIOD_MS 40u
#define K1_LED_NORMAL_HEARTBEAT_PERIOD_MS 2000u
#define K1_LED_NORMAL_HEARTBEAT_BASE 80u
#define K1_LED_MASTER_WAVE_STEP_MS 100u
#define K1_LED_ESTOP_WAVE_STEP_MS 90u

#define NEOPIXEL_DMA_CHANNEL LL_LPDMA1_CH2
#define NEOPIXEL_DMA_REQUEST LL_LPDMA1_REQUEST_TIM1_UPD
#define NEOPIXEL_TIMER TIM1
#define NEOPIXEL_TIMER_PERIOD_TICKS 180u
#define NEOPIXEL_T0H_TICKS 50u
#define NEOPIXEL_T1H_TICKS 100u
#define NEOPIXEL_RESET_SLOTS 64u
#define NEOPIXEL_BITS_PER_LED 24u
#define NEOPIXEL_WORD_COUNT \
  ((K1_LED_COUNT_MAX * NEOPIXEL_BITS_PER_LED) + NEOPIXEL_RESET_SLOTS)

typedef struct {
  uint8_t r;
  uint8_t g;
  uint8_t b;
} rgb_t;

static uint32_t s_pwm_words[NEOPIXEL_WORD_COUNT] __attribute__((aligned(32)));
static uint32_t s_last_frame_ms;
static uint8_t s_active_count = K1_LED_COUNT_MAX;
static uint8_t s_mode = K1_LED_MODE_STATUS_AUTO;
static uint8_t s_brightness = 255u;
static uint8_t s_user_red = 255u;
static uint8_t s_user_green = 255u;
static uint8_t s_user_blue = 255u;
static uint8_t s_policy = K1_STATUS_LED_POLICY_AUTO;
static uint8_t s_system_state = K1_SYSTEM_STATUS_NORMAL;
static uint16_t s_system_flags;
static k1_status_display_t s_status_display;
static k1_bms_fault_led_gate_t s_bms_fault_led_gate;
static uint8_t s_estop_active;
static uint8_t s_dirty = 1u;
static uint8_t s_initialized;
static volatile uint8_t s_dma_active;

static uint8_t scale_u8(uint8_t value, uint8_t scale)
{
  return (uint8_t)(((uint16_t)value * scale) / 255u);
}

static uint8_t sanitize_count(uint8_t count)
{
  if (count == 0u) {
    return 1u;
  }
  if (count > K1_LED_COUNT_MAX) {
    return K1_LED_COUNT_MAX;
  }
  return count;
}

static uint8_t breathe(uint32_t now_ms,
                       uint16_t period_ms,
                       uint8_t min_value,
                       uint8_t max_value)
{
  const uint16_t phase = (uint16_t)(now_ms % period_ms);
  const uint16_t half = (uint16_t)(period_ms / 2u);
  const uint16_t level = (phase < half) ? phase : (uint16_t)(period_ms - phase);

  if (half == 0u) {
    return max_value;
  }

  return (uint8_t)(min_value +
                   (((uint16_t)(max_value - min_value) * level) / half));
}

static uint8_t blink(uint32_t now_ms, uint16_t period_ms, uint16_t on_ms)
{
  return (uint8_t)((now_ms % period_ms) < on_ms);
}

static uint8_t double_blink(uint32_t now_ms)
{
  const uint16_t phase = (uint16_t)(now_ms % 1000u);
  return (uint8_t)((phase < 90u) || ((phase >= 190u) && (phase < 280u)));
}

static uint8_t pulse_scale(uint16_t phase,
                           uint16_t start,
                           uint16_t rise_ms,
                           uint16_t hold_ms,
                           uint16_t fall_ms,
                           uint8_t base,
                           uint8_t peak)
{
  if ((phase < start) ||
      (phase >= (uint16_t)(start + rise_ms + hold_ms + fall_ms))) {
    return base;
  }

  if (phase < (uint16_t)(start + rise_ms)) {
    return (uint8_t)(base +
                     (((uint16_t)(peak - base) * (phase - start)) / rise_ms));
  }

  if (phase < (uint16_t)(start + rise_ms + hold_ms)) {
    return peak;
  }

  return (uint8_t)(peak -
                   (((uint16_t)(peak - base) *
                     (phase - start - rise_ms - hold_ms)) / fall_ms));
}

static rgb_t color_scaled(uint8_t r, uint8_t g, uint8_t b, uint8_t scale)
{
  const rgb_t color = {
    .r = scale_u8(r, scale),
    .g = scale_u8(g, scale),
    .b = scale_u8(b, scale),
  };
  return color;
}

static rgb_t dxl_transport_fault_color(uint32_t elapsed_ms)
{
  const uint16_t phase = (uint16_t)(elapsed_ms % 1000u);

  if (phase < 100u) {
    return (rgb_t){ 0u, 255u, 255u };
  }
  if (phase < 180u) {
    return (rgb_t){ 0u, 0u, 0u };
  }
  if (phase < 280u) {
    return (rgb_t){ 0u, 255u, 255u };
  }
  if (phase < 360u) {
    return (rgb_t){ 0u, 0u, 0u };
  }
  if (phase < 460u) {
    return (rgb_t){ 0u, 255u, 255u };
  }
  return (rgb_t){ 0u, 0u, 0u };
}

static rgb_t normal_heartbeat_color(uint32_t elapsed_ms)
{
  const uint16_t phase =
    (uint16_t)(elapsed_ms % K1_LED_NORMAL_HEARTBEAT_PERIOD_MS);
  uint8_t scale =
    pulse_scale(phase, 0u, 80u, 80u, 120u,
                K1_LED_NORMAL_HEARTBEAT_BASE, 255u);
  const uint8_t second =
    pulse_scale(phase, 360u, 100u, 80u, 160u,
                K1_LED_NORMAL_HEARTBEAT_BASE, 190u);

  if (second > scale) {
    scale = second;
  }
  return color_scaled(0u, 255u, 255u, scale);
}

static rgb_t master_timeout_color(uint32_t elapsed_ms, uint8_t index)
{
  static const uint8_t tail_scale[K1_LED_COUNT_MAX] = {
    255u, 216u, 178u, 142u, 110u, 84u, 64u,
    48u, 36u, 28u, 22u, 18u, 16u, 14u,
  };
  const uint8_t count = sanitize_count(s_active_count);
  const uint8_t head =
    (uint8_t)((elapsed_ms / K1_LED_MASTER_WAVE_STEP_MS) % count);
  const uint8_t distance = (uint8_t)((index + count - head) % count);

  return color_scaled(255u, 120u, 0u, tail_scale[distance]);
}

static rgb_t estop_color(uint32_t elapsed_ms, uint8_t index)
{
  static const uint8_t tail_scale[K1_LED_COUNT_MAX] = {
    255u, 220u, 185u, 150u, 118u, 90u, 65u,
    44u, 28u, 16u, 8u, 4u, 1u, 0u,
  };
  const uint8_t count = sanitize_count(s_active_count);
  const uint8_t head =
    (uint8_t)((elapsed_ms / K1_LED_ESTOP_WAVE_STEP_MS) % count);
  const uint8_t distance = (uint8_t)((index + count - head) % count);

  return color_scaled(255u, 0u, 0u, tail_scale[distance]);
}

static rgb_t status_color(uint32_t elapsed_ms, uint8_t state)
{
  switch (state) {
  case K1_SYSTEM_STATUS_BMS_FAULT:
    return color_scaled(255u, 255u, 0u,
                        (elapsed_ms % 1000u) < 700u ? 255u : 80u);
  case K1_SYSTEM_STATUS_BMS_COMM_ERROR:
    return double_blink(elapsed_ms) ?
             (rgb_t){ 255u, 255u, 0u } :
             (rgb_t){ 0u, 0u, 0u };
  case K1_SYSTEM_STATUS_FAULT:
    return dxl_transport_fault_color(elapsed_ms);
  case K1_SYSTEM_STATUS_BOOTLOADER_PENDING:
    return blink(elapsed_ms, 160u, 80u) ?
             (rgb_t){ 255u, 255u, 255u } :
             (rgb_t){ 0u, 0u, 0u };
  case K1_SYSTEM_STATUS_PASSTHROUGH_PENDING:
    return blink(elapsed_ms, 180u, 90u) ?
             (rgb_t){ 255u, 255u, 255u } :
             (rgb_t){ 0u, 0u, 0u };
  case K1_SYSTEM_STATUS_PASSTHROUGH_ACTIVE:
    return color_scaled(255u, 255u, 255u,
                        breathe(elapsed_ms, 1400u, 24u, 255u));
  case K1_SYSTEM_STATUS_ELRS_FAILSAFE:
    return double_blink(elapsed_ms) ?
             (rgb_t){ 255u, 0u, 255u } :
             (rgb_t){ 0u, 0u, 0u };
  case K1_SYSTEM_STATUS_MASTER_TIMEOUT:
    return (rgb_t){ 255u, 120u, 0u };
  case K1_SYSTEM_STATUS_ELRS_NO_SIGNAL:
    return blink(elapsed_ms, 1000u, 300u) ?
             (rgb_t){ 255u, 0u, 255u } :
             (rgb_t){ 0u, 0u, 0u };
  case K1_SYSTEM_STATUS_NORMAL:
  default:
    return normal_heartbeat_color(elapsed_ms);
  }
}

static rgb_t status_pixel_color(uint32_t elapsed_ms,
                                uint8_t state,
                                uint8_t index)
{
  if (state == K1_SYSTEM_STATUS_MASTER_TIMEOUT) {
    return master_timeout_color(elapsed_ms, index);
  }
  return status_color(elapsed_ms, state);
}

static uint8_t is_critical_status(uint8_t state)
{
  return (uint8_t)((state == K1_SYSTEM_STATUS_FAULT) ||
                   (state == K1_SYSTEM_STATUS_BMS_FAULT) ||
                   (state == K1_SYSTEM_STATUS_BMS_COMM_ERROR) ||
                   (state == K1_SYSTEM_STATUS_BOOTLOADER_PENDING) ||
                   (state == K1_SYSTEM_STATUS_PASSTHROUGH_PENDING) ||
                   (state == K1_SYSTEM_STATUS_PASSTHROUGH_ACTIVE) ||
                   (state == K1_SYSTEM_STATUS_ELRS_FAILSAFE));
}

static rgb_t pixel_color(uint32_t now_ms, uint32_t status_elapsed_ms, uint8_t index)
{

  if (s_estop_active) {
    return estop_color(now_ms, index);
  }

  if ((s_mode == K1_LED_MODE_OFF) &&
      !k1_status_policy_is_safety(s_system_state)) {
    return (rgb_t){ 0u, 0u, 0u };
  }

  if (is_critical_status(s_system_state)) {
    if ((s_policy == K1_STATUS_LED_POLICY_USER_ONLY) &&
        !k1_status_policy_overrides_user(s_system_state)) {
      return (s_mode == K1_LED_MODE_USER_SOLID) ?
               (rgb_t){ s_user_red, s_user_green, s_user_blue } :
               (rgb_t){ 0u, 0u, 0u };
    }
    return status_pixel_color(status_elapsed_ms, s_system_state, index);
  }

  if (s_policy == K1_STATUS_LED_POLICY_STATUS_ONLY) {
    return status_pixel_color(status_elapsed_ms, s_system_state, index);
  }

  if (s_mode == K1_LED_MODE_STATUS_AUTO) {
    return status_pixel_color(status_elapsed_ms, s_system_state, index);
  }

  if (s_mode == K1_LED_MODE_USER_SOLID) {
    return (rgb_t){ s_user_red, s_user_green, s_user_blue };
  }

  return (rgb_t){ 0u, 0u, 0u };
}

/* Each nibble becomes four consecutive timer compare values, MSB first. */
#define PWM_NIBBLE(n) { \
  ((n) & 8u) ? NEOPIXEL_T1H_TICKS : NEOPIXEL_T0H_TICKS, \
  ((n) & 4u) ? NEOPIXEL_T1H_TICKS : NEOPIXEL_T0H_TICKS, \
  ((n) & 2u) ? NEOPIXEL_T1H_TICKS : NEOPIXEL_T0H_TICKS, \
  ((n) & 1u) ? NEOPIXEL_T1H_TICKS : NEOPIXEL_T0H_TICKS }
static const uint32_t s_nibble_pwm[16][4] = {
  PWM_NIBBLE(0), PWM_NIBBLE(1), PWM_NIBBLE(2), PWM_NIBBLE(3),
  PWM_NIBBLE(4), PWM_NIBBLE(5), PWM_NIBBLE(6), PWM_NIBBLE(7),
  PWM_NIBBLE(8), PWM_NIBBLE(9), PWM_NIBBLE(10), PWM_NIBBLE(11),
  PWM_NIBBLE(12), PWM_NIBBLE(13), PWM_NIBBLE(14), PWM_NIBBLE(15),
};
#undef PWM_NIBBLE

static void encode_channel(uint32_t *out, uint8_t value)
{
  memcpy(out, s_nibble_pwm[value >> 4], sizeof(s_nibble_pwm[0]));
  memcpy(out + 4, s_nibble_pwm[value & 15u], sizeof(s_nibble_pwm[0]));
}

/* Packed colors describe the waveform currently in the persistent DMA buffer. */
static uint32_t s_encoded_grb[K1_LED_COUNT_MAX];
static uint8_t s_frame_valid;

static uint32_t scaled_grb(rgb_t color, uint8_t brightness)
{
  return ((uint32_t)scale_u8(color.g, brightness) << 16) |
         ((uint32_t)scale_u8(color.r, brightness) << 8) |
         scale_u8(color.b, brightness);
}

static void build_frame(uint32_t now_ms)
{
  uint32_t grb[K1_LED_COUNT_MAX];
  const uint32_t elapsed = k1_status_display_elapsed_ms(&s_status_display, now_ms);
  const uint8_t brightness =
    k1_status_policy_brightness(s_system_state, s_estop_active, s_brightness);
  /* The stop and master-timeout waves depend on pixel position. */
  const uint8_t distinct = (s_estop_active || s_system_state == K1_SYSTEM_STATUS_MASTER_TIMEOUT)
                           ? s_active_count : 1u;
  for (uint8_t i = 0u; i < distinct; ++i) {
    grb[i] = scaled_grb(pixel_color(now_ms, elapsed, i), brightness);
  }

  for (uint8_t i = 0u; i < K1_LED_COUNT_MAX; ++i) {
    const uint32_t value = i < s_active_count ? grb[distinct == 1u ? 0u : i] : 0u;
    if (!s_frame_valid || s_encoded_grb[i] != value) {
      uint32_t *out = &s_pwm_words[i * NEOPIXEL_BITS_PER_LED];
      encode_channel(out,      (uint8_t)(value >> 16));
      encode_channel(out + 8,  (uint8_t)(value >> 8));
      encode_channel(out + 16, (uint8_t)value);
      s_encoded_grb[i] = value;
    }
  }
  s_frame_valid = 1u;
  /* The reset slots are zeroed at init; DMA only reads this buffer. */
}

static uint32_t dma_ctr1(void)
{
  return LL_DMA_SRC_ADDR_INCREMENTED |
         LL_DMA_SRC_DATA_WIDTH_WORD |
         LL_DMA_DEST_ADDR_FIXED |
         LL_DMA_DEST_DATA_WIDTH_WORD;
}

static uint32_t dma_ctr2(void)
{
  return NEOPIXEL_DMA_REQUEST |
         LL_DMA_DIRECT_XFER_EVENT_BLOCK |
         LL_DMA_HARDWARE_REQUEST_BURST |
         LL_DMA_TRIGGER_POLARITY_MASKED |
         LL_DMA_TRIGGER_BLOCK_TRANSFER |
         LL_DMA_DIRECTION_MEMORY_TO_PERIPH;
}

static void dma_stop(void)
{
  NEOPIXEL_TIMER->DIER &= ~TIM_DIER_UDE;
  LL_DMA_DisableChannel(NEOPIXEL_DMA_CHANNEL);
  LL_DMA_ResetChannel(NEOPIXEL_DMA_CHANNEL);
  LL_DMA_ClearFlag(NEOPIXEL_DMA_CHANNEL, LL_DMA_FLAG_ALL);
  s_dma_active = 0u;
}

static void timer_stop_low(void)
{
  NEOPIXEL_TIMER->CR1 &= ~TIM_CR1_CEN;
  NEOPIXEL_TIMER->CCER &= ~TIM_CCER_CC1E;
  NEOPIXEL_TIMER->CCR1 = 0u;
  NEOPIXEL_TIMER->CNT = 0u;
  GPIOA->BSRR = GPIO_BSRR_BR8;
}

static void timer_configure(void)
{
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
  (void)RCC->APB2ENR;

  NEOPIXEL_TIMER->CR1 = 0u;
  NEOPIXEL_TIMER->CR2 = 0u;
  NEOPIXEL_TIMER->SMCR = 0u;
  NEOPIXEL_TIMER->DIER = 0u;
  NEOPIXEL_TIMER->CCER = 0u;
  NEOPIXEL_TIMER->PSC = 0u;
  NEOPIXEL_TIMER->ARR = NEOPIXEL_TIMER_PERIOD_TICKS - 1u;
  NEOPIXEL_TIMER->CCR1 = 0u;
  NEOPIXEL_TIMER->CCMR1 =
    TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE;
  NEOPIXEL_TIMER->BDTR = TIM_BDTR_MOE;
  NEOPIXEL_TIMER->EGR = TIM_EGR_UG;
}

static void gpio_configure_timer_output(void)
{
  hal_gpio_config_t gpio_config = {
    .mode = HAL_GPIO_MODE_ALTERNATE,
    .pull = HAL_GPIO_PULL_NO,
    .speed = HAL_GPIO_SPEED_FREQ_VERY_HIGH,
    .output_type = HAL_GPIO_OUTPUT_PUSHPULL,
    .alternate = HAL_GPIO_AF1_TIM1_CH1,
    .init_state = HAL_GPIO_PIN_RESET,
  };

  HAL_RCC_GPIOA_EnableClock();
  (void)HAL_GPIO_Init(HAL_GPIOA, HAL_GPIO_PIN_8, &gpio_config);
  GPIOA->BSRR = GPIO_BSRR_BR8;
}

static void dma_configure_transfer(uint32_t source, uint32_t word_count)
{
  const uint32_t byte_count = word_count * (uint32_t)sizeof(s_pwm_words[0]);

  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_LPDMA1);
  dma_stop();

  LL_DMA_ConfigControl(NEOPIXEL_DMA_CHANNEL, LL_DMA_PRIORITY_HIGH);
  LL_DMA_ConfigTransfer(NEOPIXEL_DMA_CHANNEL, dma_ctr1());
  LL_DMA_ConfigChannelTransfer(NEOPIXEL_DMA_CHANNEL, dma_ctr2());
  LL_DMA_SetBlkDataLength(NEOPIXEL_DMA_CHANNEL, byte_count);
  LL_DMA_ConfigAddresses(NEOPIXEL_DMA_CHANNEL,
                         source,
                         (uint32_t)&NEOPIXEL_TIMER->CCR1);
  LL_DMA_ClearFlag(NEOPIXEL_DMA_CHANNEL, LL_DMA_FLAG_ALL);
}

static void start_frame_dma(void)
{
  const uint32_t first_word = s_pwm_words[0];
  const uint32_t remaining_words = NEOPIXEL_WORD_COUNT - 1u;

  timer_stop_low();
  NEOPIXEL_TIMER->CCR1 = first_word;
  dma_configure_transfer((uint32_t)&s_pwm_words[1], remaining_words);

  LL_DMA_EnableChannel(NEOPIXEL_DMA_CHANNEL);
  s_dma_active = 1u;
  NEOPIXEL_TIMER->SR = 0u;
  NEOPIXEL_TIMER->DIER |= TIM_DIER_UDE;
  NEOPIXEL_TIMER->CCER |= TIM_CCER_CC1E;
  NEOPIXEL_TIMER->CR1 |= TIM_CR1_CEN;
}

static void finish_dma_if_done(void)
{
  if (s_dma_active == 0u) {
    return;
  }

  if (LL_DMA_IsActiveFlag_DTE(NEOPIXEL_DMA_CHANNEL) ||
      LL_DMA_IsActiveFlag_ULE(NEOPIXEL_DMA_CHANNEL) ||
      LL_DMA_IsActiveFlag_USE(NEOPIXEL_DMA_CHANNEL) ||
      LL_DMA_IsActiveFlag_TO(NEOPIXEL_DMA_CHANNEL)) {
    dma_stop();
    timer_stop_low();
    s_dirty = 1u;
    return;
  }

  if (LL_DMA_IsActiveFlag_TC(NEOPIXEL_DMA_CHANNEL)) {
    dma_stop();
    timer_stop_low();
  }
}

static void request_frame(void)
{
  s_dirty = 1u;
}

void led_service_init(void)
{
  k1_bms_fault_led_gate_reset(&s_bms_fault_led_gate);
  if (s_status_display.initialized == 0u) {
    k1_status_display_init(&s_status_display, s_system_state, HAL_GetTick());
  }
  s_active_count = sanitize_count(s_active_count);
  gpio_configure_timer_output();
  timer_configure();
  memset(s_pwm_words, 0, sizeof(s_pwm_words));
  s_frame_valid = 0u;
  s_initialized = 1u;
  s_dirty = 1u;
  s_last_frame_ms = HAL_GetTick();
}

void led_service_process(uint32_t now_ms)
{
  finish_dma_if_done();

  if (s_initialized == 0u || s_dma_active != 0u) {
    return;
  }

  if (!s_dirty && ((uint32_t)(now_ms - s_last_frame_ms) < K1_LED_FRAME_PERIOD_MS)) {
    return;
  }

  s_dirty = 0u;
  s_last_frame_ms = now_ms;
  build_frame(now_ms);
  start_frame_dma();
}

void led_service_set_mode(uint8_t new_mode)
{
  if (new_mode > K1_LED_MODE_STATUS_AUTO) {
    new_mode = K1_LED_MODE_STATUS_AUTO;
  }
  if (s_mode != new_mode) {
    s_mode = new_mode;
    request_frame();
  }
}

void led_service_set_user_brightness(uint8_t brightness)
{
  if (s_brightness != brightness) {
    s_brightness = brightness;
    request_frame();
  }
}

void led_service_set_user_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
  if ((s_user_red != red) || (s_user_green != green) || (s_user_blue != blue)) {
    s_user_red = red;
    s_user_green = green;
    s_user_blue = blue;
    request_frame();
  }
}

void led_service_set_policy(uint8_t new_policy)
{
  if (new_policy > K1_STATUS_LED_POLICY_STATUS_ONLY) {
    new_policy = K1_STATUS_LED_POLICY_AUTO;
  }
  if (s_policy != new_policy) {
    s_policy = new_policy;
    request_frame();
  }
}

void led_service_set_count(uint8_t count)
{
  count = sanitize_count(count);
  if (s_active_count != count) {
    s_active_count = count;
    request_frame();
  }
}

void led_service_set_system_status(uint16_t flags,
                                   uint8_t passthrough_state,
                                   uint8_t bms_fault_code)
{
  const uint32_t now_ms = HAL_GetTick();
  uint8_t state = k1_status_policy_select_led(&s_bms_fault_led_gate,
                                               flags,
                                               passthrough_state,
                                               bms_fault_code,
                                               now_ms);
  uint8_t display_changed;

  if (state > K1_SYSTEM_STATUS_BMS_COMM_ERROR) {
    state = K1_SYSTEM_STATUS_FAULT;
  }
  display_changed = k1_status_display_update(&s_status_display,
                                              state,
                                              now_ms) ? 1u : 0u;
  if (display_changed != 0u) {
    s_system_state = k1_status_display_state(&s_status_display);
  }
  if ((display_changed != 0u) || (s_system_flags != flags)) {
    s_system_flags = flags;
    request_frame();
  }
}

void led_service_set_estop_active(uint8_t active)
{
  active = active ? 1u : 0u;
  if (s_estop_active != active) {
    s_estop_active = active;
    request_frame();
  }
}

uint8_t led_service_get_mode(void)
{
  return s_mode;
}

uint8_t led_service_get_user_brightness(void)
{
  return s_brightness;
}

uint8_t led_service_get_user_red(void)
{
  return s_user_red;
}

uint8_t led_service_get_user_green(void)
{
  return s_user_green;
}

uint8_t led_service_get_user_blue(void)
{
  return s_user_blue;
}

uint8_t led_service_get_policy(void)
{
  return s_policy;
}

uint8_t led_service_get_count(void)
{
  return s_active_count;
}
