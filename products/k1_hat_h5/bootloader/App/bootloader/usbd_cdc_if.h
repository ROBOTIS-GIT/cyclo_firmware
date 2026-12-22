#ifndef DYNAMIXEL_HUB_BOOT_USBD_CDC_IF_H_
#define DYNAMIXEL_HUB_BOOT_USBD_CDC_IF_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "usbd_cdc.h"

#define APP_RX_DATA_SIZE 2048u
#define APP_TX_DATA_SIZE 2048u

extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;
extern volatile USBD_CDC_LineCodingTypeDef linecoding;
extern uint8_t UserRxBuffer[];

void boot_cdc_init_transport(void);
uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);

#ifdef __cplusplus
}
#endif

#endif
