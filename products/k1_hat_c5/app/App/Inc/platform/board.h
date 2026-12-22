#ifndef K1_HAT_BOARD_H
#define K1_HAT_BOARD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  BOARD_INIT_OK = 0,
  BOARD_INIT_CLOCK_HSE,
  BOARD_INIT_CLOCK_PSIS,
  BOARD_INIT_CLOCK_SYSCLK,
  BOARD_INIT_CLOCK_UNKNOWN,
  BOARD_INIT_GPIO,
  BOARD_INIT_USART1,
  BOARD_INIT_USART2,
  BOARD_INIT_UART4,
  BOARD_INIT_TIM12,
  BOARD_INIT_TIM12_START,
  BOARD_INIT_TIM12_OC_START,
} board_init_result_t;

board_init_result_t board_init(void);
void board_idle(void);

void board_status_set_active(int active);
void board_led_set_active(int active);
void board_led_toggle(void);

uint32_t board_estop1_read(void);
uint8_t board_remote_stop_read(void);
void board_remote_stop_store(uint8_t active);
uint32_t board_estop2_read(void);
/* Legacy counts API: only 65535 enables static HIGH; all other values drive LOW. */
void board_rc_estop_set_pulse(uint32_t pulse);

#ifdef __cplusplus
}
#endif

#endif /* K1_HAT_BOARD_H */
