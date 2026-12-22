#include "usbd_cdc_if.h"

#include "bootloader_vcp.h"
#include "usbd_def.h"

#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t *Buf, uint32_t *Len);
static int8_t CDC_TransmitCplt_FS(uint8_t *Buf, uint32_t *Len, uint8_t epnum);

static bool cdc_is_configured(void *user);
static bool cdc_tx_busy(void *user);
static bool cdc_start_tx(const uint8_t *data, uint16_t len, void *user);

uint8_t UserRxBuffer[APP_RX_DATA_SIZE];
static uint8_t UserTxBuffer[APP_TX_DATA_SIZE];
volatile USBD_CDC_LineCodingTypeDef linecoding = {
    .bitrate = 115200u,
    .format = 0x00u,
    .paritytype = 0x00u,
    .datatype = 0x08u,
};

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS = {
    CDC_Init_FS,
    CDC_DeInit_FS,
    CDC_Control_FS,
    CDC_Receive_FS,
    CDC_TransmitCplt_FS,
};

void boot_cdc_init_transport(void)
{
    const bl_vcp_config_t cfg = {
        .is_configured = cdc_is_configured,
        .tx_busy = cdc_tx_busy,
        .start_tx = cdc_start_tx,
        .max_tx_len = APP_TX_DATA_SIZE,
    };
    bl_vcp_init(&cfg);
}

static int8_t CDC_Init_FS(void)
{
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBuffer, 0u);
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBuffer);
    USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return (int8_t)USBD_OK;
}

static int8_t CDC_DeInit_FS(void)
{
    bl_vcp_tx_complete();
    bl_vcp_flush_rx();
    return (int8_t)USBD_OK;
}

static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
    if ((cmd == CDC_SET_LINE_CODING || cmd == CDC_GET_LINE_CODING) &&
        (pbuf == NULL || length < 7u)) {
        return (int8_t)USBD_FAIL;
    }
    switch (cmd) {
    case CDC_SET_LINE_CODING:
        linecoding.bitrate = (uint32_t)(pbuf[0] | ((uint32_t)pbuf[1] << 8) |
                                        ((uint32_t)pbuf[2] << 16) | ((uint32_t)pbuf[3] << 24));
        linecoding.format = pbuf[4];
        linecoding.paritytype = pbuf[5];
        linecoding.datatype = pbuf[6];
        break;
    case CDC_GET_LINE_CODING:
        pbuf[0] = (uint8_t)(linecoding.bitrate);
        pbuf[1] = (uint8_t)(linecoding.bitrate >> 8);
        pbuf[2] = (uint8_t)(linecoding.bitrate >> 16);
        pbuf[3] = (uint8_t)(linecoding.bitrate >> 24);
        pbuf[4] = linecoding.format;
        pbuf[5] = linecoding.paritytype;
        pbuf[6] = linecoding.datatype;
        break;
    case CDC_SET_CONTROL_LINE_STATE:
        if (pbuf != NULL) {
            const USBD_SetupReqTypedef *req = (const USBD_SetupReqTypedef *)(const void *)pbuf;
            bl_vcp_notify_control_line_state(req->wValue);
        }
        break;
    default:
        break;
    }
    return (int8_t)USBD_OK;
}

static int8_t CDC_Receive_FS(uint8_t *Buf, uint32_t *Len)
{
    bl_vcp_rx_push(Buf, *Len);
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, Buf);
    USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return (int8_t)USBD_OK;
}

uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len)
{
    return (bl_vcp_write(Buf, Len) == Len) ? USBD_OK : USBD_BUSY;
}

static int8_t CDC_TransmitCplt_FS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
    (void)Buf;
    (void)Len;
    (void)epnum;
    bl_vcp_tx_complete();
    return (int8_t)USBD_OK;
}

static bool cdc_is_configured(void *user)
{
    (void)user;
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED;
}

static bool cdc_tx_busy(void *user)
{
    (void)user;
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return hcdc == NULL || hcdc->TxState != 0u;
}

static bool cdc_start_tx(const uint8_t *data, uint16_t len, void *user)
{
    (void)user;
    if (len > APP_TX_DATA_SIZE) {
        return false;
    }

    memcpy(UserTxBuffer, data, len);
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBuffer, len);
    return USBD_CDC_TransmitPacket(&hUsbDeviceFS) == USBD_OK;
}
