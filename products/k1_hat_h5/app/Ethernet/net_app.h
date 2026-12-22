#ifndef NET_APP_H
#define NET_APP_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize UART/USB backends once and schedule W5300 startup.
 *
 * Call once after CTBL initialization. Foreground net_app_run() owns
 * bounded reset, self-test and retries; initialization never resets active
 * transports. USB control-table and data backends remain available on
 * exhaustion; W5300 socket access stays gated until verified readiness.
 */
void net_app_init(void);
/* Read the MCU UID before enabling ICACHE. */
void net_app_capture_mac(void);

/**
 * @brief Progress startup, UART housekeeping and the configured network
 *        services from the main super-loop. Startup never busy-waits.
 */
void net_app_run(void);
void net_app_set_usb_debug_mode(uint8_t active);
uint8_t net_app_usb_debug_mode(void);
bool net_app_startup_read(uint16_t address, uint8_t *data, uint16_t length);
bool net_app_hardware_ready(void);

/**
 * @brief 1 ms tick handler. Must be called from SysTick_Handler(). It performs
 *        time accounting only and schedules bridge watchdog work for the
 *        foreground net_app_run().
 */
void net_app_1ms_tick(void);

#ifdef __cplusplus
}
#endif

#endif /* NET_APP_H */
