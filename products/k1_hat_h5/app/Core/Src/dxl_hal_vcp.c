/**
 * dxl_hal_vcp.c - dxl_slave HAL implementation backed by our USB-CDC
 * virtual COM port.
 *
 * The library expects a half-duplex UART abstraction; we translate
 * each callback to the matching vcp.c entry point. Direction control
 * is a no-op because USB CDC is inherently full-duplex.
 */

#include "dxl_hal_vcp.h"

#include "cyclo_stm32_timebase.h"
#include "dxl_protocol.h"
#include "main.h"
#include "stm32h5xx_hal.h"
#include "usbd_cdc_if.h"
#include "vcp.h"

#include <string.h>

static uint8_t s_tx_buffer[DXL_TX_BUFFER_SIZE];
static volatile uint8_t s_tx_busy;

static bool hal_init_cb(dxl_hal_t *hal, void *user_data)
{
    (void)user_data;
    hal->baudrate = 1000000u;     /* nominal, ignored on USB CDC */
    return true;
}

static void hal_deinit_cb(dxl_hal_t *hal)
{
    (void)hal;
    DXL_Hal_Vcp_TransportReset();
}

static bool hal_set_baudrate_cb(dxl_hal_t *hal, uint32_t baudrate)
{
    /* USB CDC ignores baudrate, but a Dynamixel master may try to
     * set it. Track the value so get_baudrate() returns what the
     * master last asked for. */
    hal->baudrate = baudrate;
    return true;
}

static uint32_t hal_get_baudrate_cb(dxl_hal_t *hal)
{
    return hal->baudrate;
}

static void hal_set_direction_cb(dxl_hal_t *hal, dxl_dir_t dir)
{
    (void)hal;
    (void)dir;
}

static uint16_t hal_read_cb(dxl_hal_t *hal, uint8_t *buffer, uint16_t length)
{
    (void)hal;
    if (buffer == NULL || length == 0u) {
        return 0;
    }
    /* uiVCP_ReadBuff returns the number of bytes actually copied. */
    return (uint16_t)uiVCP_ReadBuff(buffer, length);
}

static uint16_t hal_write_cb(dxl_hal_t *hal, const uint8_t *buffer, uint16_t length)
{
    (void)hal;
    if (buffer == NULL || length == 0u) {
        return 0;
    }
    /* uiVCP_WriteBuff caps the chunk at APP_TX_DATA_SIZE; loop here so
     * the dxl_slave library can hand us a status packet of arbitrary
     * size in a single call. */
    uint16_t written = 0;
    while (written < length) {
        uint32_t chunk = length - written;
        if (chunk > 64u) {
            /* Standard CDC FS endpoint MPS, matches USB stack
             * expectations and avoids waiting on TxState too long. */
            chunk = 64u;
        }
        uint32_t w = uiVCP_WriteBuff((uint8_t *)(buffer + written),
                                     chunk);
        if (w == 0u) {
            break;     /* host disconnected or timeout in vcp.c */
        }
        written += (uint16_t)w;
    }
    return written;
}

static bool hal_tx_start_copy_cb(dxl_hal_t *hal,
                                 const uint8_t *buffer,
                                 uint16_t length)
{
    (void)hal;
    if (buffer == NULL || length == 0u || length > sizeof(s_tx_buffer) ||
        s_tx_busy != 0u) {
        return false;
    }

    memcpy(s_tx_buffer, buffer, length);
    s_tx_busy = 1u;
    if (CDC_TransmitPort_FS(K1_CDC_CONTROL_PORT,
                            s_tx_buffer,
                            length) != USBD_OK) {
        s_tx_busy = 0u;
        return false;
    }
    return true;
}

static bool hal_tx_busy_cb(dxl_hal_t *hal)
{
    (void)hal;
    return s_tx_busy != 0u;
}

static uint16_t hal_available_cb(dxl_hal_t *hal)
{
    (void)hal;
    return (uint16_t)uiVCP_GetRecvSize();
}

static void hal_flush_rx_cb(dxl_hal_t *hal)
{
    (void)hal;
    VCP_RxBuffClear();
}

static void hal_flush_tx_cb(dxl_hal_t *hal)
{
    (void)hal;
    VCP_WaitTXComplete();
}

static uint32_t hal_get_time_us_cb(dxl_hal_t *hal)
{
    (void)hal;
    return cyclo_stm32_timebase_micros();
}

static void hal_delay_us_cb(dxl_hal_t *hal, uint32_t us)
{
    (void)hal;
    if (us == 0u) {
        return;
    }
    cyclo_stm32_timebase_delay_us(us);
}

bool DXL_Hal_Vcp_Init(dxl_hal_t *hal)
{
    if (hal == NULL) {
        return false;
    }
    cyclo_stm32_timebase_init();
    dxl_hal_init_struct(hal);

    hal->init          = hal_init_cb;
    hal->deinit        = hal_deinit_cb;
    hal->set_baudrate  = hal_set_baudrate_cb;
    hal->get_baudrate  = hal_get_baudrate_cb;
    hal->set_direction = hal_set_direction_cb;
    hal->read          = hal_read_cb;
    hal->write         = hal_write_cb;
    hal->tx_start_copy = hal_tx_start_copy_cb;
    hal->tx_busy       = hal_tx_busy_cb;
    hal->tx_start_async = true;
    hal->available     = hal_available_cb;
    hal->flush_rx      = hal_flush_rx_cb;
    hal->flush_tx      = hal_flush_tx_cb;
    hal->get_time_us   = hal_get_time_us_cb;
    hal->delay_us      = hal_delay_us_cb;
    hal->user_data     = NULL;
    hal->baudrate      = 1000000u;

    return hal->init(hal, NULL);
}

void DXL_Hal_Vcp_TransmitComplete(void)
{
    s_tx_busy = 0u;
}

void DXL_Hal_Vcp_TransportReset(void)
{
    s_tx_busy = 0u;
}
