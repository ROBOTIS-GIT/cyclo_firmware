#include "platform/board.h"

#include "mx_gpio_default.h"
#include "mx_uart4.h"
#include "mx_usart1.h"
#include "mx_usart2.h"
#include "platform/clock.h"
#include "stm32_hal.h"
#include "stm32c5xx.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_pwr.h"

/* BKP0..3 belong to boot entry. Only a cleared BKP4 means released. */
uint8_t board_remote_stop_read(void)
{
  LL_APB3_GRP1_EnableClock(LL_APB3_GRP1_PERIPH_RTCAPB);
  return TAMP->BKP4R != 0u;
}

void board_remote_stop_store(uint8_t active)
{
  const uint32_t protected = LL_PWR_IsEnabledRTCDomainWriteProtection();
  if (protected) LL_PWR_DisableRTCDomainWriteProtection();
  if (!LL_PWR_IsEnabledRTCDomainWriteProtection()) {
    TAMP->BKP4R = active ? 1u : 0u;
    __DSB();
  }
  if (protected) LL_PWR_EnableRTCDomainWriteProtection();
}

static void board_enable_uart(USART_TypeDef *uart)
{
  uart->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

static void board_enable_cycle_counter(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void board_hold_neopixel_data_low(void)
{
  HAL_RCC_GPIOA_EnableClock();

  GPIOA->BSRR = GPIO_BSRR_BR8;
  GPIOA->MODER &= ~GPIO_MODER_MODE8_Msk;
  GPIOA->MODER |= (1u << GPIO_MODER_MODE8_Pos);
  GPIOA->OTYPER &= ~GPIO_OTYPER_OT8;
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD8_Msk;
  GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED8_Msk;
  GPIOA->OSPEEDR |= (3u << GPIO_OSPEEDR_OSPEED8_Pos);
}

static board_init_result_t map_clock_result(platform_clock_result_t result)
{
  switch (result) {
    case PLATFORM_CLOCK_OK:
      return BOARD_INIT_OK;
    case PLATFORM_CLOCK_HSE_TIMEOUT:
      return BOARD_INIT_CLOCK_HSE;
    case PLATFORM_CLOCK_PSIS_TIMEOUT:
      return BOARD_INIT_CLOCK_PSIS;
    case PLATFORM_CLOCK_SYSCLK_TIMEOUT:
      return BOARD_INIT_CLOCK_SYSCLK;
    default:
      return BOARD_INIT_CLOCK_UNKNOWN;
  }
}

board_init_result_t board_init(void)
{
  board_init_result_t result;

  board_hold_neopixel_data_low();

  result = map_clock_result(platform_clock_config());
  if (result != BOARD_INIT_OK) {
    return result;
  }

  board_enable_cycle_counter();

  if (mx_gpio_default_init() != SYSTEM_OK)
  {
    return BOARD_INIT_GPIO;
  }

  if (mx_usart1_uart_init() == NULL)
  {
    return BOARD_INIT_USART1;
  }
  board_enable_uart(USART1);

  if (mx_usart2_uart_init() == NULL)
  {
    return BOARD_INIT_USART2;
  }
  board_enable_uart(USART2);

  if (mx_uart4_uart_init() == NULL)
  {
    return BOARD_INIT_UART4;
  }
  board_enable_uart(UART4);

  return BOARD_INIT_OK;
}

void board_idle(void)
{
  static uint32_t last_toggle_ms;
  const uint32_t now_ms = HAL_GetTick();

  if ((now_ms - last_toggle_ms) >= 500U)
  {
    last_toggle_ms = now_ms;
    board_led_toggle();
  }
}

void board_status_set_active(int active)
{
  HAL_GPIO_WritePin(STS_LED_PORT, STS_LED_PIN, active ? STS_LED_ACTIVE_STATE : STS_LED_INACTIVE_STATE);
}

void board_led_set_active(int active)
{
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, active ? LED_ACTIVE_STATE : LED_INACTIVE_STATE);
}

void board_led_toggle(void)
{
  HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
}

uint32_t board_estop1_read(void)
{
  return (uint32_t)HAL_GPIO_ReadPin(ESTOP1_PORT, ESTOP1_PIN);
}

uint32_t board_estop2_read(void)
{
  return (uint32_t)HAL_GPIO_ReadPin(ESTOP2_PORT, ESTOP2_PIN);
}

void board_rc_estop_set_pulse(uint32_t pulse)
{
  /* PB15 stays a GPIO: partial/invalid duty commands fail closed. */
  GPIOB->BSRR = pulse == UINT16_MAX ? GPIO_BSRR_BS15 : GPIO_BSRR_BR15;
}

void SysTick_Handler(void)
{
  HAL_IncTick();
  HAL_CORTEX_SYSTICK_IRQHandler();
}
