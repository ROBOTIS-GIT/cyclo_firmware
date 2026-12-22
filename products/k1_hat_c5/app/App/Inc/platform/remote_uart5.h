#ifndef REMOTE_UART5_H
#define REMOTE_UART5_H
#include "stm32_hal.h"
hal_uart_handle_t *remote_uart5_init(void);
hal_uart_handle_t *remote_uart5_gethandle(void);
#endif
