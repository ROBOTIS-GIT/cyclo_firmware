#include "platform/remote_uart5.h"
#include "dxl/k1_dxl_ct.h"
static hal_uart_handle_t s_uart5;
hal_uart_handle_t *remote_uart5_init(void)
{
  HAL_RCC_UART5_EnableClock();
  if (HAL_RCC_UART5_SetKernelClkSource(HAL_RCC_UART5_CLK_SRC_PCLK1) != HAL_OK ||
      HAL_UART_Init(&s_uart5, HAL_UART5) != HAL_OK) return NULL;
  const hal_uart_config_t config = {
    .baud_rate = K1_CRSF_DEFAULT_BAUD,
    .clock_prescaler = HAL_UART_PRESCALER_DIV1,
    .word_length = HAL_UART_WORD_LENGTH_8_BIT,
    .stop_bits = HAL_UART_STOP_BIT_1,
    .parity = HAL_UART_PARITY_NONE,
    .direction = HAL_UART_DIRECTION_RX,
    .hw_flow_ctl = HAL_UART_HW_CONTROL_NONE,
    .oversampling = HAL_UART_OVERSAMPLING_16,
    .one_bit_sampling = HAL_UART_ONE_BIT_SAMPLE_DISABLE,
  };
  if (HAL_UART_SetConfig(&s_uart5, &config) != HAL_OK) return NULL;
  HAL_RCC_GPIOB_EnableClock();
  const hal_gpio_config_t gpio = {
    .mode = HAL_GPIO_MODE_ALTERNATE,
    .output_type = HAL_GPIO_OUTPUT_PUSHPULL,
    .pull = HAL_GPIO_PULL_UP,
    .speed = HAL_GPIO_SPEED_FREQ_LOW,
    .alternate = HAL_GPIO_AF_14,
  };
  /* Pin ownership is fixed by the board build profile; normal mode is RX-only. */
  if (HAL_GPIO_Init(HAL_GPIOB, K1_REMOTE2_GPIO_PINS, &gpio) != HAL_OK) return NULL;
  return &s_uart5;
}

hal_uart_handle_t *remote_uart5_gethandle(void)
{
  return &s_uart5;
}
