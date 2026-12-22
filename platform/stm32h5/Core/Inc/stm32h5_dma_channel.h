/* SPDX-License-Identifier: Apache-2.0 */
#ifndef STM32H5_DMA_CHANNEL_H
#define STM32H5_DMA_CHANNEL_H

#include "stm32h5xx.h"
#include "stm32h5xx_ll_dma.h"

/* Channel-register adapter for the pinned H5 LL driver. No transfer policy. */
#define LL_DMA_IT_TC DMA_CCR_TCIE
#define LL_DMA_IT_DTE DMA_CCR_DTEIE
#define LL_DMA_IT_ULE DMA_CCR_ULEIE
#define LL_DMA_IT_USE DMA_CCR_USEIE
#define LL_DMA_FLAG_ALL (DMA_CSR_TCF | DMA_CSR_HTF | DMA_CSR_DTEF | DMA_CSR_ULEF | DMA_CSR_USEF | DMA_CSR_SUSPF)
#define LL_DMA_NODE_CTR1_REG_OFFSET 0u
#define LL_DMA_NODE_CTR2_REG_OFFSET 1u
#define LL_DMA_NODE_CBR1_REG_OFFSET 2u
#define LL_DMA_NODE_CSAR_REG_OFFSET 3u
#define LL_DMA_NODE_CDAR_REG_OFFSET 4u
#define LL_DMA_NODE_CLLR_REG_OFFSET 5u
#define LL_DMA_UPDATE_ALL (DMA_CLLR_UT1 | DMA_CLLR_UT2 | DMA_CLLR_UB1 | DMA_CLLR_USA | DMA_CLLR_UDA | DMA_CLLR_ULL)
#define LL_DMA_SRC_ADDR_FIXED 0u
#define LL_DMA_SRC_ADDR_INCREMENTED DMA_CTR1_SINC
#define LL_DMA_DEST_ADDR_INCREMENTED DMA_CTR1_DINC
#define LL_DMA_DEST_ADDR_FIXED 0u
#define LL_DMA_SRC_DATA_WIDTH_BYTE 0u
#define LL_DMA_DEST_DATA_WIDTH_BYTE 0u
#define LL_DMA_LINKEDLIST_XFER_EVENT_Q DMA_CTR2_TCEM

#define LL_DMA_EnableChannel(c) SET_BIT((c)->CCR, DMA_CCR_EN)
/* H5 EN cannot be cleared by software. Match ST's LL disable operation:
 * suspend and reset the channel before reconfiguring a subsequent transfer. */
#define LL_DMA_DisableChannel(c) SET_BIT((c)->CCR, DMA_CCR_SUSP | DMA_CCR_RESET)
#define LL_DMA_IsEnabledChannel(c) (((c)->CCR & DMA_CCR_EN) != 0u)
#define LL_DMA_EnableIT(c, mask) SET_BIT((c)->CCR, (mask))
#define LL_DMA_DisableIT(c, mask) CLEAR_BIT((c)->CCR, (mask))
#define LL_DMA_ClearFlag(c, mask) WRITE_REG((c)->CFCR, (mask))
#define LL_DMA_IsActiveFlag_TC(c) (((c)->CSR & DMA_CSR_TCF) != 0u)
#define LL_DMA_IsActiveFlag_DTE(c) (((c)->CSR & DMA_CSR_DTEF) != 0u)
#define LL_DMA_IsActiveFlag_ULE(c) (((c)->CSR & DMA_CSR_ULEF) != 0u)
#define LL_DMA_IsActiveFlag_USE(c) (((c)->CSR & DMA_CSR_USEF) != 0u)
#define LL_DMA_GetBlkDataLength(c) ((c)->CBR1 & DMA_CBR1_BNDT)
#define LL_DMA_SetBlkDataLength(c, n) MODIFY_REG((c)->CBR1, DMA_CBR1_BNDT, (n))
#define LL_DMA_SetPeriphRequest(c, r) MODIFY_REG((c)->CTR2, DMA_CTR2_REQSEL, (r))
#define LL_DMA_SetTransferEventMode(c, m) MODIFY_REG((c)->CTR2, DMA_CTR2_TCEM, (m))
#define LL_DMA_SetDataTransferDirection(c, d) MODIFY_REG((c)->CTR2, DMA_CTR2_SWREQ | DMA_CTR2_DREQ, (d))
#define LL_DMA_ConfigTransfer(c, cfg) MODIFY_REG((c)->CTR1, DMA_CTR1_DINC | DMA_CTR1_SINC | DMA_CTR1_PAM | DMA_CTR1_DDW_LOG2 | DMA_CTR1_SDW_LOG2, (cfg))
#define LL_DMA_ConfigAddresses(c, s, d) do { (c)->CSAR = (s); (c)->CDAR = (d); } while (0)
#define LL_DMA_SetLinkedListBaseAddr(c, a) MODIFY_REG((c)->CLBAR, DMA_CLBAR_LBA, (a) & DMA_CLBAR_LBA)
#define LL_DMA_ConfigLinkUpdate(c, u, a) MODIFY_REG((c)->CLLR, LL_DMA_UPDATE_ALL | DMA_CLLR_LA, (u) | ((a) & DMA_CLLR_LA))

#endif
