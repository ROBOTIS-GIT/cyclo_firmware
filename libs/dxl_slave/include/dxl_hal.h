/**
 * @file dxl_hal.h
 * @brief Hardware Abstraction Layer for Dynamixel Slave Library
 * 
 * This file defines the HAL interface that must be implemented for each
 * target platform. The HAL provides:
 * - UART read/write operations
 * - Direction control for half-duplex communication
 * - Timing functions
 */

#ifndef DXL_HAL_H
#define DXL_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================*/
/* HAL Configuration                                                          */
/*============================================================================*/

/**
 * @brief Direction control for half-duplex UART
 */
typedef enum {
    DXL_DIR_RX = 0,     /**< Set direction to receive */
    DXL_DIR_TX = 1      /**< Set direction to transmit */
} dxl_dir_t;

/*============================================================================*/
/* HAL Interface Structure                                                    */
/*============================================================================*/

/**
 * @brief HAL interface function pointers
 * 
 * Platform-specific implementations must provide all these functions.
 */
typedef struct dxl_hal {
    /**
     * @brief Initialize the HAL
     * @param hal Pointer to HAL structure
     * @param user_data Platform-specific initialization data
     * @return true on success, false on failure
     */
    bool (*init)(struct dxl_hal *hal, void *user_data);
    
    /**
     * @brief Deinitialize the HAL
     * @param hal Pointer to HAL structure
     */
    void (*deinit)(struct dxl_hal *hal);
    
    /**
     * @brief Set baud rate
     * @param hal Pointer to HAL structure
     * @param baudrate Desired baud rate
     * @return true on success, false on failure
     */
    bool (*set_baudrate)(struct dxl_hal *hal, uint32_t baudrate);
    
    /**
     * @brief Get current baud rate
     * @param hal Pointer to HAL structure
     * @return Current baud rate
     */
    uint32_t (*get_baudrate)(struct dxl_hal *hal);
    
    /**
     * @brief Set data direction (TX or RX mode)
     * @param hal Pointer to HAL structure
     * @param dir Direction to set
     */
    void (*set_direction)(struct dxl_hal *hal, dxl_dir_t dir);
    
    /**
     * @brief Read bytes from UART (non-blocking)
     * @param hal Pointer to HAL structure
     * @param buffer Buffer to store received data
     * @param length Maximum number of bytes to read
     * @return Number of bytes actually read
     */
    uint16_t (*read)(struct dxl_hal *hal, uint8_t *buffer, uint16_t length);
    
    /**
     * @brief Write bytes to UART
     * @param hal Pointer to HAL structure
     * @param buffer Buffer containing data to send
     * @param length Number of bytes to send
     * @return Number of bytes actually written
     */
    uint16_t (*write)(struct dxl_hal *hal, const uint8_t *buffer, uint16_t length);

    /**
     * @brief Stream bytes to UART, allowing multiple writes to form one packet
     *
     * Optional. If provided, the slave may start transmitting a packet before
     * the whole response has been materialized in memory. HALs that capture or
     * replace each write independently should leave this NULL.
     */
    uint16_t (*write_stream)(struct dxl_hal *hal, const uint8_t *buffer, uint16_t length);

    /**
     * @brief Get bytes pending in a DMA/ring RX backend without consuming them.
     *
     * Optional fast-path callback. If NULL, the slave uses available/read.
     */
    uint16_t (*rx_pending)(struct dxl_hal *hal);

    /**
     * @brief Copy bytes from a DMA/ring RX backend without consuming them.
     *
     * Optional fast-path callback. Returns copied byte count.
     */
    uint16_t (*rx_peek)(struct dxl_hal *hal, uint16_t offset, uint8_t *buffer, uint16_t length);

    /**
     * @brief Borrow a contiguous view from a DMA/ring RX backend.
     *
     * Optional fast-path callback. Returns the contiguous byte count available
     * at offset, up to length, and stores a pointer in data. The pointer must
     * remain valid until rx_consume() or another HAL RX mutation.
     */
    uint16_t (*rx_view)(struct dxl_hal *hal, uint16_t offset, const uint8_t **data, uint16_t length);

    /**
     * @brief Consume bytes from a DMA/ring RX backend.
     *
     * Commit exactly length bytes previously inspected by peek/view.
     * Return false without a partial advance if they are no longer valid.
     * The caller must not dispatch a command or reply based on those bytes.
     */
    bool (*rx_consume)(struct dxl_hal *hal, uint16_t length);

    /**
     * @brief Start one DMA TX from an already-materialized packet.
     *
     * Optional fast-path callback. Must return after TX has been handed to
     * hardware, not after the last stop bit, when the platform supports that.
     */
    bool (*tx_start_copy)(struct dxl_hal *hal, const uint8_t *buffer, uint16_t length);

    /**
     * @brief Start one DMA TX borrowing a stable caller-owned packet buffer.
     *
     * Optional fast-path callback. The HAL must not modify the buffer. The
     * caller guarantees that the buffer remains valid and unchanged until
     * tx_busy() becomes false or flush_tx() completes. HALs that need their own
     * staging buffer should leave this NULL and use tx_start_copy.
     */
    bool (*tx_start_view)(struct dxl_hal *hal, const uint8_t *buffer, uint16_t length);

    /**
     * @brief Deprecated compatibility slot; dxl_slave never calls it.
     *
     * Keep NULL. Every packet, including payload and CRC, must be finalized
     * before TX starts and remain immutable until hardware releases it.
     */
    bool (*tx_start_streaming)(struct dxl_hal *hal,
                               const uint8_t *prefix,
                               uint16_t prefix_length,
                               const uint8_t *payload,
                               uint16_t payload_length,
                               uint16_t payload_prefill_length,
                               uint16_t patch_length,
                               uint16_t *payload_tail_offset,
                               uint16_t *patch_offset);

    /**
     * @brief Deprecated compatibility slot; keep NULL. Never patch active TX.
     */
    bool (*tx_patch)(struct dxl_hal *hal, uint16_t offset, const uint8_t *data, uint16_t length);

    /**
     * @brief Return true while a non-blocking TX is still owned by hardware.
     */
    bool (*tx_busy)(struct dxl_hal *hal);

    /**
     * @brief tx_start_* returns before the last stop bit and the HAL restores RX.
     *
     * When true, fast-path status builders may skip flush_tx() and must not
     * force DXL_DIR_RX immediately after a successful tx_start_* call.
     */
    bool tx_start_async;

    /**
     * @brief tx_start_* owns the TX direction transition.
     *
     * When true, fast-path status builders skip the pre-start DXL_DIR_TX call.
     * Use this only for transports whose tx_start_* callbacks enable the
     * transmitter themselves before handing bytes to hardware.
     */
    bool tx_start_controls_direction;

    /**
     * @brief Optional profiling hook for fast-path timing markers.
     */
    void (*profile_mark)(struct dxl_hal *hal, uint16_t event, uint16_t value, uint32_t aux);

    /**
     * @brief Optional high-resolution cycle counter for profiling.
     *
     * This is intentionally optional; portable HALs can leave it NULL and the
     * slave falls back to coarse microsecond timing where needed.
     */
    uint32_t (*cycle_now)(struct dxl_hal *hal);

    /**
     * @brief Get number of bytes available to read
     * @param hal Pointer to HAL structure
     * @return Number of bytes available
     */
    uint16_t (*available)(struct dxl_hal *hal);
    
    /**
     * @brief Flush receive buffer
     * @param hal Pointer to HAL structure
     */
    void (*flush_rx)(struct dxl_hal *hal);
    
    /**
     * @brief Wait for transmission to complete
     * @param hal Pointer to HAL structure
     */
    void (*flush_tx)(struct dxl_hal *hal);
    
    /** Optional time of the last consumed RX byte in the get_time_us clock. */
    bool (*rx_end_time_us)(struct dxl_hal *hal, uint32_t *time_us);

    /** Required monotonic clock in microseconds, wrapping modulo 2^32. */
    uint32_t (*get_time_us)(struct dxl_hal *hal);
    
    /**
     * @brief Delay for specified microseconds
     * @param hal Pointer to HAL structure
     * @param us Microseconds to delay
     */
    void (*delay_us)(struct dxl_hal *hal, uint32_t us);
    
    /**
     * @brief Platform-specific user data
     */
    void *user_data;
    
    /**
     * @brief Current baud rate
     */
    uint32_t baudrate;
    
} dxl_hal_t;

/*============================================================================*/
/* HAL Helper Functions                                                       */
/*============================================================================*/

/**
 * @brief Initialize HAL with default (NULL) function pointers
 * @param hal Pointer to HAL structure to initialize
 */
static inline void dxl_hal_init_struct(dxl_hal_t *hal) {
    hal->init = NULL;
    hal->deinit = NULL;
    hal->set_baudrate = NULL;
    hal->get_baudrate = NULL;
    hal->set_direction = NULL;
    hal->read = NULL;
    hal->write = NULL;
    hal->write_stream = NULL;
    hal->rx_pending = NULL;
    hal->rx_peek = NULL;
    hal->rx_view = NULL;
    hal->rx_consume = NULL;
    hal->tx_start_copy = NULL;
    hal->tx_start_view = NULL;
    hal->tx_start_streaming = NULL;
    hal->tx_patch = NULL;
    hal->tx_busy = NULL;
    hal->tx_start_async = false;
    hal->tx_start_controls_direction = false;
    hal->profile_mark = NULL;
    hal->cycle_now = NULL;
    hal->available = NULL;
    hal->flush_rx = NULL;
    hal->flush_tx = NULL;
    hal->get_time_us = NULL;
    hal->rx_end_time_us = NULL;
    hal->delay_us = NULL;
    hal->user_data = NULL;
    hal->baudrate = 0;
}

/**
 * @brief Check if HAL is properly initialized
 * @param hal Pointer to HAL structure
 * @return true if all required functions are set, false otherwise
 */
static inline bool dxl_hal_is_valid(const dxl_hal_t *hal) {
    return (hal != NULL &&
            hal->set_direction != NULL &&
            hal->read != NULL &&
            hal->write != NULL &&
            hal->available != NULL &&
            hal->get_time_us != NULL);
}

/*============================================================================*/
/* Timing Utilities                                                           */
/*============================================================================*/

/**
 * @brief Calculate time elapsed since start time
 * @param hal Pointer to HAL structure
 * @param start_time Start time in microseconds
 * @return Elapsed time in microseconds
 */
static inline uint32_t dxl_time_elapsed_us(dxl_hal_t *hal, uint32_t start_time) {
    uint32_t now = hal->get_time_us(hal);
    if (now >= start_time) {
        return now - start_time;
    } else {
        /* Handle wraparound */
        return (0xFFFFFFFF - start_time) + now + 1;
    }
}

/**
 * @brief Calculate byte transmission time at given baud rate
 * @param baudrate Baud rate
 * @return Time per byte in microseconds (10 bits per byte: start + 8 data + stop)
 */
static inline uint32_t dxl_byte_time_us(uint32_t baudrate) {
    if (baudrate == 0) return 0;
    return (10 * 1000000) / baudrate;  /* 10 bits per byte */
}

/**
 * @brief Calculate packet transmission time
 * @param baudrate Baud rate
 * @param packet_length Packet length in bytes
 * @return Transmission time in microseconds
 */
static inline uint32_t dxl_packet_time_us(uint32_t baudrate, uint16_t packet_length) {
    return dxl_byte_time_us(baudrate) * packet_length;
}

#ifdef __cplusplus
}
#endif

#endif /* DXL_HAL_H */
