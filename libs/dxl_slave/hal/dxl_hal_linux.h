/**
 * @file dxl_hal_linux.h
 * @brief Linux HAL header for Dynamixel Slave Library
 */

#ifndef DXL_HAL_LINUX_H
#define DXL_HAL_LINUX_H

#include "dxl_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Create a Linux HAL instance for real serial port
 * @param port_name Serial port name (e.g., "/dev/ttyUSB0")
 * @param baudrate Initial baud rate
 * @return Pointer to HAL structure, or NULL on failure
 */
dxl_hal_t* dxl_hal_linux_create(const char *port_name, uint32_t baudrate);

/**
 * @brief Create a mock HAL instance for testing
 * @param buffer_size Size of internal mock buffer
 * @return Pointer to HAL structure, or NULL on failure
 */
dxl_hal_t* dxl_hal_mock_create(uint16_t buffer_size);

/**
 * @brief Inject data into mock HAL receive buffer (for testing)
 * @param hal Pointer to HAL structure
 * @param data Data to inject
 * @param length Length of data
 * @return Number of bytes injected
 */
uint16_t dxl_hal_mock_inject(dxl_hal_t *hal, const uint8_t *data, uint16_t length);

/**
 * @brief Destroy a Linux HAL instance
 * @param hal Pointer to HAL structure
 */
void dxl_hal_linux_destroy(dxl_hal_t *hal);

/**
 * @brief Open the serial port
 * @param hal Pointer to HAL structure
 * @return true on success, false on failure
 */
bool dxl_hal_linux_open(dxl_hal_t *hal);

/**
 * @brief Close the serial port
 * @param hal Pointer to HAL structure
 */
void dxl_hal_linux_close(dxl_hal_t *hal);

#ifdef __cplusplus
}
#endif

#endif /* DXL_HAL_LINUX_H */
