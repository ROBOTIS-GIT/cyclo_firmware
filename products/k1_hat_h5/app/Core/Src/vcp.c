#include <stddef.h>
#include <string.h>

#include "vcp.h"
#include "gpio.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"

extern uint8_t UserRxBuffer[K1_CDC_PORT_COUNT][APP_RX_DATA_SIZE];
extern USBD_HandleTypeDef hUsbDeviceFS;
extern USBD_CDC_LineCodingTypeDef linecoding[K1_CDC_PORT_COUNT];

#define USB_CLASSDATA		(*(USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassDataCmsit[0])

user_que g_stRecv_buff;
vu8 g_vucVCP_TxComplete = 1;

/* Set to 1 by VCP_NotifyControlLineState() when DTR is asserted by the host
 * (terminal program opened the COM port). Cleared on disconnect. */
static volatile u8 s_vcp_host_ready = 0;

void VCP_Init(void)
{
        LL_GPIO_ResetOutputPin(USB_DISCON_GPIO_Port, USB_DISCON_Pin);
        que_clear(&g_stRecv_buff);
        s_vcp_host_ready = 0;
}

u8 ucVCP_IsHostReady(void)
{
        return s_vcp_host_ready;
}

void VCP_NotifyControlLineState(u16 wValue)
{
        /* CDC SET_CONTROL_LINE_STATE wValue:
         *   bit 0 = DTR (terminal opened the port -> 1)
         *   bit 1 = RTS                                     */
        s_vcp_host_ready = (wValue & 0x0001U) ? 1 : 0;
}

u8 VCP_WaitForHost(u32 timeout_ms)
{
        u32 start = HAL_GetTick();
        while (!s_vcp_host_ready)
        {
                if ((HAL_GetTick() - start) >= timeout_ms)
                {
                        return 0;
                }
        }
        /* Small grace period so the terminal's first read isn't racing the
         * host driver's "port just opened" handshake. */
        HAL_Delay(50);
        return 1;
}

void VCP_Deinit(void)
{
        LL_GPIO_SetOutputPin(USB_DISCON_GPIO_Port, USB_DISCON_Pin);
        USBD_LL_DeInit(&hUsbDeviceFS);
}

u32 uiVCP_GetBaudrate(void)
{
        return linecoding[0].bitrate;
}

u8 ucVCP_GetPortState(void)
{
        return (USBD_STATE_CONFIGURED == hUsbDeviceFS.dev_state);
}
/****************************** Ring buff ***************************************/
void que_clear(user_que *que)
{
        memset(que, 0, sizeof(user_que));
}

u8 que_is_empty(user_que *que)
{
        if(que->pop == que->push) {
                return 1;
        }
        else return 0;
}

u8 que_is_full(user_que *que)
{
        if(que->pop == (que->push + 1)%RING_BUFF_SIZE) {
                return 1;
        }
        else {
                return 0;
        }
}

u32 que_recv_size(user_que *que)
{
        if(que->pop <= que->push) {
                return (que->push - que->pop);
        }
        else {
                return (RING_BUFF_SIZE - (que->pop - que->push));
        }
}

u32 que_free_size(user_que *que)
{
        u32 pop = que->pop;
        u32 push = que->push;

        if (push >= pop) {
                return (RING_BUFF_SIZE - 1U) - (push - pop);
        }
        return pop - push - 1U;
}

u32 que_push(user_que *que, u8 data)
{
        if(que_is_full(que)) {
                return 0;
        }

        que->buff[que->push] = data;
        que->push = (que->push + 1)%RING_BUFF_SIZE;

        return 1;
}

u32 que_push_buffer(user_que *que, const u8 *data, u32 size)
{
        u32 push;

        if (data == NULL || size == 0U || size > que_free_size(que)) {
                return 0U;
        }

        push = que->push;
        for (u32 index = 0U; index < size; index++) {
                que->buff[push] = data[index];
                push = (push + 1U) % RING_BUFF_SIZE;
        }
        /* Publish only after the complete USB packet is present in the ring. */
        __DMB();
        que->push = push;
        return size;
}

u8 que_pop(user_que *que, u8 *data)
{
        if(que_is_empty(que)) {
                return 0;
        }

        *data = que->buff[que->pop];
        que->pop = (que->pop + 1)%RING_BUFF_SIZE;

        return 1;
}
/****************************** Ring buff ***************************************/

u32 uiVCP_GetRecvSize(void)
{
        u32 len;

        len = que_recv_size(&g_stRecv_buff);

        return len;
}

u32 uiVCP_GetRxFreeSize(void)
{
        return que_free_size(&g_stRecv_buff);
}

void VCP_RxBuffClear(void) {
        que_clear(&g_stRecv_buff);
}

u8 ucVCP_ReadByte(u8 *pucByte)
{
        if(0 == que_recv_size(&g_stRecv_buff)) {
                return 0;
        }
        que_pop(&g_stRecv_buff, pucByte);

        return 1;
}

u32	uiVCP_ReadBuff(u8 *pucBuff, u32 uiSize)
{
        u32 cnt;

        for(cnt = 0; cnt < uiSize; cnt++) {
                if(ucVCP_ReadByte(&pucBuff[cnt]) == 0) {
                        break;
                }
        }

        return cnt;
}

u8 ucVCP_WriteByte(u8 ucByte)
{
        USBD_CDC_SetTxBuffer(&hUsbDeviceFS, &ucByte, 1, K1_CDC_CONTROL_PORT);
        if(USBD_OK == USBD_CDC_TransmitPacket(&hUsbDeviceFS, K1_CDC_CONTROL_PORT)) return 1;
        else return 0;
}

u32 uiVCP_WriteBuff(u8 *pucBuff, u32 uiSize)
{
  u32 len = 0;
        u32 timeout;

        if((USBD_STATE_CONFIGURED != hUsbDeviceFS.dev_state) ||
           (0 != USB_CLASSDATA.TxState) ||
           (0 == uiSize) ||
           (APP_TX_DATA_SIZE < uiSize))
        {
                return 0;
        }

        g_vucVCP_TxComplete = 0;
        USBD_CDC_SetTxBuffer(&hUsbDeviceFS, pucBuff, uiSize, K1_CDC_CONTROL_PORT);
        timeout = 100000;
        while(USBD_OK != USBD_CDC_TransmitPacket(&hUsbDeviceFS, K1_CDC_CONTROL_PORT)) {
                timeout--;
                if(0 == timeout) {
                        return 0;
                }
        }
//	timeout = 100000;
//	while(0 == g_vucVCP_TxComplete) {
//		timeout--;
//		if(0 == timeout) {
//			return 0;
//		}
//	}
        VCP_WaitTXComplete();
        len = USB_CLASSDATA.TxLength;

        return len;
}

void VCP_WaitTXComplete(void)
{
        u32 timeout = 100000;
        while(0 == g_vucVCP_TxComplete) {
                timeout--;
                if(0 == timeout) {
                        break;
                }
        }
}
