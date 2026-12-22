/**
  ******************************************************************************
  * @file    usbd_cdc_if_template.h
  * @author  MCD Application Team
  * @brief   Header for usbd_cdc_if_template.c file.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USBD_CDC_IF_TEMPLATE_H
#define __USBD_CDC_IF_TEMPLATE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc.h"

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/

#define K1_CDC_PORT_COUNT      2U
#define K1_CDC_CONTROL_PORT    0U
#define K1_CDC_BROADCAST_PORT  1U
#define APP_RX_DATA_SIZE   2048U
#define APP_TX_DATA_SIZE   2048U

#define CDC_CONTROL_RX_DIAG_SIZE 20U
#define CDC_CONTROL_PENDING_SIZE 4U

extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;
extern USBD_CDC_LineCodingTypeDef linecoding[K1_CDC_PORT_COUNT];
extern uint8_t UserRxBuffer[K1_CDC_PORT_COUNT][APP_RX_DATA_SIZE];

/* Exported functions ------------------------------------------------------- */
uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len);
uint8_t CDC_TransmitPort_FS(uint8_t port, uint8_t *Buf, uint16_t Len);
uint8_t CDC_TransmitPortReady_FS(uint8_t port);
uint8_t CDC_RearmRxPort_FS(uint8_t port);
void CDC_ServiceRxRearm_FS(void);
void CDC_CompleteLineCoding_FS(uint8_t applied);
void CDC_GetControlPending(uint8_t data[CDC_CONTROL_PENDING_SIZE]);
void CDC_GetControlRxDiagnostics(uint8_t data[CDC_CONTROL_RX_DIAG_SIZE]);

#ifdef __cplusplus
}
#endif

#endif /* __USBD_CDC_IF_TEMPLATE_H */
