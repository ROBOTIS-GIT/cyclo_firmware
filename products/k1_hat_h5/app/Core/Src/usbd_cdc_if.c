/**
  ******************************************************************************
  * @file    usbd_cdc_if_template.c
  * @author  MCD Application Team
  * @brief   Generic media access Layer.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2015 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* BSPDependencies
- "stm32xxxxx_{eval}{discovery}{nucleo_144}.c"
- "stm32xxxxx_{eval}{discovery}_io.c"
EndBSPDependencies */

/* Includes ------------------------------------------------------------------*/
#include <usbd_cdc_if.h>
#include "cdc_dxl_bridge.h"
#include "dxl_hal_vcp.h"
#include "vcp.h"
#include "usbd_ctlreq.h"
#include "usbd_ioreq.h"

#include <string.h>

/** @addtogroup STM32_USB_DEVICE_LIBRARY
  * @{
  */


/** @defgroup USBD_CDC
  * @brief usbd core module
  * @{
  */

/** @defgroup USBD_CDC_Private_TypesDefinitions
  * @{
  */
/**
  * @}
  */


/** @defgroup USBD_CDC_Private_Defines
  * @{
  */
extern USBD_HandleTypeDef hUsbDeviceFS;
uint8_t UserTxBuffer[K1_CDC_PORT_COUNT][APP_TX_DATA_SIZE];
uint8_t UserRxBuffer[K1_CDC_PORT_COUNT][APP_RX_DATA_SIZE];
/**
  * @}
  */


/** @defgroup USBD_CDC_Private_Macros
  * @{
  */

/**
  * @}
  */


/** @defgroup USBD_CDC_Private_FunctionPrototypes
  * @{
  */

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t *pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_FS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS,
  CDC_TransmitCplt_FS
};

USBD_CDC_LineCodingTypeDef linecoding[K1_CDC_PORT_COUNT] =
{
  {115200U, 0x00U, 0x00U, 0x08U},
  {6000000U, 0x00U, 0x00U, 0x08U},
};

static USBD_CDC_LineCodingTypeDef s_pending_linecoding;

void CDC_CompleteLineCoding_FS(uint8_t applied)
{
  if (applied) {
    linecoding[K1_CDC_BROADCAST_PORT] = s_pending_linecoding;
    (void)USBD_CtlSendStatus(&hUsbDeviceFS);
  } else {
    USBD_CtlError(&hUsbDeviceFS, &hUsbDeviceFS.request);
  }
}

static volatile uint8_t s_control_out_needs_rearm;
static uint8_t s_control_pending_packet[APP_RX_DATA_SIZE];
static volatile uint16_t s_control_pending_length;
static volatile uint32_t s_control_backpressure_count;
static volatile uint32_t s_control_rearm_count;
static volatile uint32_t s_control_invariant_drop_count;
static volatile uint16_t s_control_pending_high_water;

_Static_assert(RING_BUFF_SIZE > CDC_DATA_HS_MAX_PACKET_SIZE,
               "control CDC ring must hold one maximum OUT packet");
_Static_assert(sizeof(s_control_pending_packet) >= CDC_DATA_HS_MAX_PACKET_SIZE,
               "control CDC pending storage is too small");

static uint8_t current_port(void)
{
  return (hUsbDeviceFS.classId < K1_CDC_PORT_COUNT)
    ? (uint8_t)hUsbDeviceFS.classId
    : 0U;
}

static uint32_t control_rx_rearm_threshold(void)
{
  return (hUsbDeviceFS.dev_speed == USBD_SPEED_HIGH)
    ? CDC_DATA_HS_MAX_PACKET_SIZE
    : CDC_DATA_FS_MAX_PACKET_SIZE;
}

static void put_u16_le(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8U);
}

static void put_u32_le(uint8_t *data, uint32_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8U);
  data[2] = (uint8_t)(value >> 16U);
  data[3] = (uint8_t)(value >> 24U);
}

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  TEMPLATE_Init
  *         Initializes the CDC media low layer
  * @param  None
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_FS(void)
{
  uint8_t port = current_port();
  if (port == K1_CDC_CONTROL_PORT) {
    s_control_out_needs_rearm = 0U;
    s_control_pending_length = 0U;
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBuffer[port], 0U, port);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBuffer[port], port);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS, port);
  return (USBD_OK);
}

/**
  * @brief  TEMPLATE_DeInit
  *         DeInitializes the CDC media low layer
  * @param  None
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_FS(void)
{
  if (current_port() == K1_CDC_CONTROL_PORT) {
    s_control_out_needs_rearm = 0U;
    s_control_pending_length = 0U;
    DXL_Hal_Vcp_TransportReset();
  } else {
    CDC_Dxl_SetControlLineState(0U);
  }
  return (USBD_OK);
}


/**
  * @brief  TEMPLATE_Control
  *         Manage the CDC class requests
  * @param  Cmd: Command code
  * @param  Buf: Buffer containing command data (request parameters)
  * @param  Len: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
  uint8_t port = current_port();
  UNUSED(length);

  switch (cmd)
  {
    case CDC_SEND_ENCAPSULATED_COMMAND:
      /* Add your code here */
      break;

    case CDC_GET_ENCAPSULATED_RESPONSE:
      /* Add your code here */
      break;

    case CDC_SET_COMM_FEATURE:
      /* Add your code here */
      break;

    case CDC_GET_COMM_FEATURE:
      /* Add your code here */
      break;

    case CDC_CLEAR_COMM_FEATURE:
      /* Add your code here */
      break;

    case CDC_SET_LINE_CODING:
      {
      if (length != 7U) return USBD_FAIL;
      uint32_t requested_baud = (uint32_t)pbuf[0] |
        ((uint32_t)pbuf[1] << 8) |
        ((uint32_t)pbuf[2] << 16) |
        ((uint32_t)pbuf[3] << 24);
      USBD_CDC_LineCodingTypeDef coding = {requested_baud, pbuf[4], pbuf[5], pbuf[6]};
      if (port == K1_CDC_BROADCAST_PORT) {
        uint8_t status = CDC_Dxl_SetLineCoding(requested_baud);
        if (status == USBD_BUSY) s_pending_linecoding = coding;
        if (status != USBD_OK) return status;
      }
      linecoding[port] = coding;
      }
      break;

    case CDC_GET_LINE_CODING:
      pbuf[0] = (uint8_t)(linecoding[port].bitrate);
      pbuf[1] = (uint8_t)(linecoding[port].bitrate >> 8);
      pbuf[2] = (uint8_t)(linecoding[port].bitrate >> 16);
      pbuf[3] = (uint8_t)(linecoding[port].bitrate >> 24);
      pbuf[4] = linecoding[port].format;
      pbuf[5] = linecoding[port].paritytype;
      pbuf[6] = linecoding[port].datatype;
      break;

    case CDC_SET_CONTROL_LINE_STATE:
      /* For zero-data-stage class requests, usbd_cdc.c passes the original
       * USBD_SetupReqTypedef* in 'pbuf'. Extract wValue (DTR/RTS) so the
       * VCP layer knows when the host terminal has opened the port. */
      {
        USBD_SetupReqTypedef *req = (USBD_SetupReqTypedef *)pbuf;
        if (port == K1_CDC_BROADCAST_PORT) {
          CDC_Dxl_SetControlLineState(req->wValue);
        } else {
          VCP_NotifyControlLineState(req->wValue);
        }
      }
      break;

    case CDC_SEND_BREAK:
      /* Add your code here */
      break;

    default:
      break;
  }

  return (USBD_OK);
}

/**
  * @brief  TEMPLATE_Receive
  *         Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Receive_FS(uint8_t *Buf, uint32_t *Len)
{
  uint8_t port = current_port();
  uint8_t accepted = 1U;

  if (port == K1_CDC_CONTROL_PORT) {
    if (*Len > sizeof(s_control_pending_packet) ||
        s_control_pending_length != 0U) {
      /* A second callback while an OUT packet is held violates the endpoint
       * rearm contract. Count it explicitly instead of corrupting the stream. */
      s_control_invariant_drop_count++;
      s_control_out_needs_rearm = 1U;
      accepted = 0U;
    } else if (que_push_buffer(&g_stRecv_buff, Buf, *Len) == *Len) {
      if (uiVCP_GetRxFreeSize() < control_rx_rearm_threshold()) {
        s_control_backpressure_count++;
        s_control_out_needs_rearm = 1U;
        accepted = 0U;
      }
    } else {
      memcpy(s_control_pending_packet, Buf, *Len);
      /* Publish the length only after the complete packet is visible to the
       * foreground rearm service. */
      __DMB();
      s_control_pending_length = (uint16_t)*Len;
      if (s_control_pending_length > s_control_pending_high_water) {
        s_control_pending_high_water = s_control_pending_length;
      }
      s_control_backpressure_count++;
      s_control_out_needs_rearm = 1U;
      accepted = 0U;
    }
  } else {
    accepted = CDC_Dxl_Receive(Buf, (uint16_t)*Len);
  }
  if (accepted != 0U) {
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBuffer[port], port);
    USBD_CDC_ReceivePacket(&hUsbDeviceFS, port);
  }
  return (USBD_OK);
}

/**
  * @brief  Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  return CDC_TransmitPort_FS(0U, Buf, Len);
}

uint8_t CDC_TransmitPort_FS(uint8_t port, uint8_t *Buf, uint16_t Len)
{
  if (port >= K1_CDC_PORT_COUNT ||
      hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    return USBD_FAIL;
  }

  USBD_CDC_HandleTypeDef *hcdc =
    (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassDataCmsit[port];
  if (hcdc == NULL) {
    return USBD_FAIL;
  }
  if (hcdc->TxState != 0U) {
    return USBD_BUSY;
  }

  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, Buf, Len, port);
  return USBD_CDC_TransmitPacket(&hUsbDeviceFS, port);
}

uint8_t CDC_TransmitPortReady_FS(uint8_t port)
{
  if (port >= K1_CDC_PORT_COUNT ||
      hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    return 0U;
  }
  USBD_CDC_HandleTypeDef *hcdc =
    (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassDataCmsit[port];
  return (hcdc != NULL && hcdc->TxState == 0U) ? 1U : 0U;
}

uint8_t CDC_RearmRxPort_FS(uint8_t port)
{
  if (port >= K1_CDC_PORT_COUNT ||
      hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED ||
      hUsbDeviceFS.pClassDataCmsit[port] == NULL) {
    return USBD_FAIL;
  }
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBuffer[port], port);
  return USBD_CDC_ReceivePacket(&hUsbDeviceFS, port);
}

void CDC_ServiceRxRearm_FS(void)
{
  if (s_control_out_needs_rearm == 0U) {
    return;
  }

  if (s_control_pending_length != 0U) {
    uint16_t pending_length = s_control_pending_length;
    /* Pair with the callback's publish barrier before reading packet bytes. */
    __DMB();
    if (uiVCP_GetRxFreeSize() < pending_length ||
        que_push_buffer(&g_stRecv_buff, s_control_pending_packet,
                        pending_length) != pending_length) {
      return;
    }
    s_control_pending_length = 0U;
  }

  if (uiVCP_GetRxFreeSize() < control_rx_rearm_threshold()) {
    return;
  }

  /* Clear before arming. If an immediately completed OUT transfer preempts
   * this function and applies backpressure again, its write of 1 must survive
   * our return from CDC_RearmRxPort_FS(). */
  s_control_out_needs_rearm = 0U;
  __DMB();
  if (CDC_RearmRxPort_FS(K1_CDC_CONTROL_PORT) == USBD_OK) {
    s_control_rearm_count++;
  } else {
    s_control_out_needs_rearm = 1U;
  }
}

void CDC_GetControlPending(uint8_t data[CDC_CONTROL_PENDING_SIZE])
{
  put_u16_le(&data[0], s_control_pending_length);
  put_u16_le(&data[2], s_control_pending_high_water);
}

void CDC_GetControlRxDiagnostics(uint8_t data[CDC_CONTROL_RX_DIAG_SIZE])
{
  if (data == NULL) {
    return;
  }

  memset(data, 0, CDC_CONTROL_RX_DIAG_SIZE);
  data[0] = 'C';
  data[1] = 'D';
  data[2] = 'C';
  data[3] = 'R';
  put_u32_le(&data[4], s_control_backpressure_count);
  put_u32_le(&data[8], s_control_rearm_count);
  put_u32_le(&data[12], s_control_invariant_drop_count);
  CDC_GetControlPending(&data[16]);
}

/**
  * @brief  TEMPLATE_TransmitCplt
  *         Data transmitted callback
  *
  *         @note
  *         This function is IN transfer complete callback used to inform user that
  *         the submitted Data is successfully sent over USB.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_TransmitCplt_FS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  if (current_port() == K1_CDC_CONTROL_PORT) {
    g_vucVCP_TxComplete = 1;
    DXL_Hal_Vcp_TransmitComplete();
  } else {
    CDC_Dxl_TransmitComplete();
  }
  return USBD_OK;
}

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */
