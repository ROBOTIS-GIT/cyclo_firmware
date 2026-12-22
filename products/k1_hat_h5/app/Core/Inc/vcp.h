#ifndef __VCP_H__
#define __VCP_H__

#include "main.h"

#define RING_BUFF_SIZE			(2048)

// Ring buffer
typedef struct _user_que {
        u8 buff[RING_BUFF_SIZE];
        volatile u32 pop;
        volatile u32 push;
} user_que;

extern void que_clear(user_que *que);
extern u8 que_is_empty(user_que *que);
extern u8 que_is_full(user_que *que);
extern u32 que_recv_size(user_que *que);
extern u32 que_free_size(user_que *que);
extern u32 que_push(user_que *que, u8 data);
extern u32 que_push_buffer(user_que *que, const u8 *data, u32 size);
extern u8 que_pop(user_que *que, u8 *data);

extern user_que g_stRecv_buff;
// Ring buffer

extern vu8 g_vucVCP_TxComplete;

extern void	VCP_Init(void);
extern void	VCP_Deinit(void);
extern u32	uiVCP_GetBaudrate(void);
extern u8 ucVCP_GetPortState(void);

/* Host-side terminal state (driven by CDC SET_CONTROL_LINE_STATE).
 *  - ucVCP_IsHostReady(): 1 once the host (PuTTY/Tera Term/etc.) has DTR
 *    asserted, i.e. the COM port has been opened. 0 otherwise.
 *  - VCP_WaitForHost(): block up to timeout_ms for the host to open the port.
 *    Returns 1 if host opened in time, 0 on timeout.
 *  - VCP_NotifyControlLineState(): called from CDC_Control_FS to update
 *    the DTR flag from the wValue of the SET_CONTROL_LINE_STATE request. */
extern u8 ucVCP_IsHostReady(void);
extern u8 VCP_WaitForHost(u32 timeout_ms);
extern void VCP_NotifyControlLineState(u16 wValue);

extern u32	uiVCP_GetRecvSize(void);
extern u32 uiVCP_GetRxFreeSize(void);
extern void	VCP_RxBuffClear(void);

extern u8	ucVCP_ReadByte(u8 *pucByte);
extern u32	uiVCP_ReadBuff(u8 *pucBuff, u32 uiSize);

extern u8	ucVCP_WriteByte(u8 byte);
extern u32	uiVCP_WriteBuff(u8 *pucBuff, u32 uiSize);
extern void VCP_WaitTXComplete(void);

#endif /*__VCP_H__*/
