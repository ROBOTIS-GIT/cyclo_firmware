#ifndef HAT_BOOT_UART_H_
#define HAT_BOOT_UART_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void hat_boot_uart_set_baud(uint32_t baudrate);
void hat_boot_uart_init(void);
void hat_boot_uart_deinit(void);
void hat_boot_uart_irq_handler(void);
size_t hat_boot_uart_read(uint8_t *out, size_t max_len);
size_t hat_boot_uart_write(const uint8_t *data, size_t len);
void hat_boot_uart_flush_rx(void);

#ifdef __cplusplus
}
#endif

#endif
