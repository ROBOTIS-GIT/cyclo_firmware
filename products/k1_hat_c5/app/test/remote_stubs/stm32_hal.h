/* Register model for host tests only. This does not simulate DMA timing or silicon. */
#ifndef K1_REMOTE_TEST_HAL_H
#define K1_REMOTE_TEST_HAL_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
typedef struct { uint32_t CR1, CR3, ISR, ICR, RQR, RDR, TDR; } USART_TypeDef;
typedef struct { uint32_t remaining, flags, enabled, request; } DMA_Channel_TypeDef;
typedef unsigned IRQn_Type;
typedef struct { uint32_t CYCCNT; } test_dwt_t;
extern bool test_uart5_fail;
extern uint32_t test_uart5_inits;
extern USART_TypeDef test_uarts[3];
extern DMA_Channel_TypeDef test_dma[3];
extern test_dwt_t test_dwt;
extern uint32_t SystemCoreClock, test_tick, test_dma_clocks, test_gpio_pins, test_gpio_af;
#define USART1 (&test_uarts[0])
#define UART5 (&test_uarts[1])
#define UART4 (&test_uarts[2])
#define UART4_IRQn 5u
#define LPDMA1_CH1 (&test_dma[0])
#define LPDMA2_CH0 (&test_dma[1])
#define LL_LPDMA1_CH3 (&test_dma[2])
#define LL_LPDMA1_REQUEST_UART4_TX 33u
#define DWT (&test_dwt)
#define USART1_IRQn 1u
#define UART5_IRQn 2u
#define LPDMA1_CH1_IRQn 3u
#define LPDMA2_CH0_IRQn 4u
typedef struct { uint32_t baud_rate, clock_prescaler, word_length, stop_bits, parity,
 direction, hw_flow_ctl, oversampling, one_bit_sampling; } hal_uart_config_t;
typedef struct { USART_TypeDef *instance; hal_uart_config_t config; } hal_uart_handle_t;
typedef struct { uint32_t mode, output_type, pull, speed, alternate, init_state; } hal_gpio_config_t;
#define HAL_OK 0
#define HAL_UART5 UART5
#define HAL_GPIOB 1u
#define HAL_GPIO_PIN_5 (1u << 5)
#define HAL_GPIO_PIN_6 (1u << 6)
#define HAL_GPIO_PIN_12 (1u << 12)
#define HAL_GPIO_PIN_13 (1u << 13)
#define HAL_GPIO_AF_14 14u
#define HAL_UART_DIRECTION_RX 1u
#define HAL_UART_WORD_LENGTH_8_BIT 8u
#define HAL_UART_STOP_BIT_1 1u
#define HAL_UART_OVERSAMPLING_16 16u
#define HAL_UART_PRESCALER_DIV1 1u
#define HAL_UART_PARITY_NONE 0u
#define HAL_UART_HW_CONTROL_NONE 0u
#define HAL_UART_ONE_BIT_SAMPLE_DISABLE 0u
#define HAL_RCC_UART5_CLK_SRC_PCLK1 1u
#define HAL_GPIO_MODE_ALTERNATE 2u
#define HAL_GPIO_OUTPUT_PUSHPULL 0u
#define HAL_GPIO_PULL_UP 1u
#define HAL_GPIO_SPEED_FREQ_LOW 0u
static inline uint32_t HAL_GetTick(void) { return test_tick; }
static inline void HAL_RCC_UART5_EnableClock(void) {}
static inline void HAL_RCC_GPIOB_EnableClock(void) {}
static inline int HAL_RCC_UART5_SetKernelClkSource(uint32_t v) { (void)v; return HAL_OK; }
static inline int HAL_UART_Init(hal_uart_handle_t *h, USART_TypeDef *u) { if (u == UART5) { ++test_uart5_inits; if (test_uart5_fail) return 1; } h->instance=u; return HAL_OK; }
static inline int HAL_UART_SetConfig(hal_uart_handle_t *h,const hal_uart_config_t *c) {h->config=*c;return HAL_OK;}
static inline int HAL_UART_SetBaudRate(hal_uart_handle_t *h,uint32_t b) {h->config.baud_rate=b;return HAL_OK;}
static inline int HAL_GPIO_Init(unsigned p,const uint32_t pins,const hal_gpio_config_t *c) {(void)p;test_gpio_pins=pins;test_gpio_af=c->alternate;return HAL_OK;}
static inline unsigned __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
static inline void __DMB(void) {}
static inline void NVIC_DisableIRQ(IRQn_Type i) {(void)i;}
static inline void NVIC_EnableIRQ(IRQn_Type i) {(void)i;}
static inline void NVIC_ClearPendingIRQ(IRQn_Type i) {(void)i;}
static inline void NVIC_SetPriority(IRQn_Type i,unsigned p) {(void)i;(void)p;}
#define LL_AHB1_GRP1_PERIPH_LPDMA1 1u
#define LL_AHB1_GRP1_PERIPH_LPDMA2 2u
static inline void LL_AHB1_GRP1_EnableClock(uint32_t c) {test_dma_clocks|=c;}
#define LL_LPDMA1_REQUEST_USART1_RX 11u
#define LL_LPDMA2_REQUEST_UART5_RX 25u
#define DMA_CLBAR_LBA 0xffff0000u
#define DMA_CLLR_LA 0xffffu
#define LL_DMA_FLAG_ALL 31u
#define LL_DMA_NODE_REGISTER_NUM 6u
static inline uint32_t LL_DMA_GetBlkDataLength(DMA_Channel_TypeDef *d) {return d->remaining;}
static inline void LL_DMA_SetBlkDataLength(DMA_Channel_TypeDef *d,uint32_t v) {d->remaining=v;}
static inline void LL_DMA_ClearFlag(DMA_Channel_TypeDef *d,uint32_t f) {d->flags&=~f;}
static inline void LL_DMA_DisableChannel(DMA_Channel_TypeDef *d) {d->enabled=0;}
extern void (*test_dma_enable_hook)(DMA_Channel_TypeDef *);
static inline void LL_DMA_EnableChannel(DMA_Channel_TypeDef *d) {
  d->enabled=1;
  if (test_dma_enable_hook) test_dma_enable_hook(d);
}
static inline void LL_DMA_ResetChannel(DMA_Channel_TypeDef *d) {d->enabled=0;}
static inline void LL_DMA_SetLinkedListBaseAddr(DMA_Channel_TypeDef *d,uint32_t v) {(void)d;(void)v;}
static inline void LL_DMA_ConfigControl(DMA_Channel_TypeDef *d,uint32_t v) {(void)d;(void)v;}
static inline void LL_DMA_ConfigTransfer(DMA_Channel_TypeDef *d,uint32_t v) {(void)d;(void)v;}
static inline void LL_DMA_ConfigChannelTransfer(DMA_Channel_TypeDef *d,uint32_t v) {d->request=v;}
static inline void LL_DMA_ConfigAddresses(DMA_Channel_TypeDef *d,uint32_t a,uint32_t b) {(void)d;(void)a;(void)b;}
static inline void LL_DMA_ConfigLinkUpdate(DMA_Channel_TypeDef *d,uint32_t a,uint32_t b) {(void)d;(void)a;(void)b;}
#define USART_CR1_RE (1u << 0)
#define USART_CR1_TE (1u << 1)
#define USART_CR1_UE (1u << 2)
#define USART_CR1_RXNEIE_RXFNEIE (1u << 3)
#define USART_CR1_TXEIE_TXFNFIE (1u << 4)
#define USART_CR1_TCIE (1u << 5)
#define USART_CR3_DMAR (1u << 0)
#define USART_CR3_EIE (1u << 1)
#define USART_CR3_DMAT (1u << 2)
#define USART_ISR_ORE (1u << 0)
#define USART_ISR_FE (1u << 1)
#define USART_ISR_NE (1u << 2)
#define USART_ISR_PE (1u << 3)
#define USART_ISR_RXNE_RXFNE (1u << 4)
#define USART_ISR_TXE_TXFNF (1u << 5)
#define USART_ISR_TC (1u << 6)
#define USART_ICR_ORECF (1u << 0)
#define USART_ICR_FECF (1u << 1)
#define USART_ICR_NECF (1u << 2)
#define USART_ICR_PECF (1u << 3)
#define USART_ICR_TCCF (1u << 4)
#define USART_RQR_RXFRQ (1u << 0)
#define USART_RQR_TXFRQ (1u << 1)
#define LL_DMA_FLAG_TC (1u << 0)
static inline unsigned LL_DMA_IsActiveFlag_TC(DMA_Channel_TypeDef *d) {return d->flags & LL_DMA_FLAG_TC;}
static inline void LL_DMA_EnableIT_TC(DMA_Channel_TypeDef *d) {(void)d;}
static inline void LL_DMA_DisableIT_TC(DMA_Channel_TypeDef *d) {(void)d;}
#define LL_DMA_FLAG_DTE (1u << 1)
static inline unsigned LL_DMA_IsActiveFlag_DTE(DMA_Channel_TypeDef *d) {return d->flags & LL_DMA_FLAG_DTE;}
static inline void LL_DMA_EnableIT_DTE(DMA_Channel_TypeDef *d) {(void)d;}
static inline void LL_DMA_DisableIT_DTE(DMA_Channel_TypeDef *d) {(void)d;}
#define LL_DMA_FLAG_ULE (1u << 2)
static inline unsigned LL_DMA_IsActiveFlag_ULE(DMA_Channel_TypeDef *d) {return d->flags & LL_DMA_FLAG_ULE;}
static inline void LL_DMA_EnableIT_ULE(DMA_Channel_TypeDef *d) {(void)d;}
static inline void LL_DMA_DisableIT_ULE(DMA_Channel_TypeDef *d) {(void)d;}
#define LL_DMA_FLAG_USE (1u << 3)
static inline unsigned LL_DMA_IsActiveFlag_USE(DMA_Channel_TypeDef *d) {return d->flags & LL_DMA_FLAG_USE;}
static inline void LL_DMA_EnableIT_USE(DMA_Channel_TypeDef *d) {(void)d;}
static inline void LL_DMA_DisableIT_USE(DMA_Channel_TypeDef *d) {(void)d;}
#define LL_DMA_FLAG_TO (1u << 4)
static inline unsigned LL_DMA_IsActiveFlag_TO(DMA_Channel_TypeDef *d) {return d->flags & LL_DMA_FLAG_TO;}
static inline void LL_DMA_EnableIT_TO(DMA_Channel_TypeDef *d) {(void)d;}
static inline void LL_DMA_DisableIT_TO(DMA_Channel_TypeDef *d) {(void)d;}
#define LL_DMA_NODE_CTR1_REG_OFFSET 0u
#define LL_DMA_NODE_CTR2_REG_OFFSET 1u
#define LL_DMA_NODE_CBR1_REG_OFFSET 2u
#define LL_DMA_NODE_CSAR_REG_OFFSET 3u
#define LL_DMA_NODE_CDAR_REG_OFFSET 4u
#define LL_DMA_NODE_CLLR_REG_OFFSET 5u
#define LL_DMA_SRC_ADDR_FIXED 0u
#define LL_DMA_SRC_ADDR_INCREMENTED 0u
#define LL_DMA_SRC_DATA_WIDTH_BYTE 0u
#define LL_DMA_DEST_ADDR_INCREMENTED 0u
#define LL_DMA_DEST_ADDR_FIXED 0u
#define LL_DMA_DEST_DATA_WIDTH_BYTE 0u
#define LL_DMA_DIRECT_XFER_EVENT_BLOCK 0u
#define LL_DMA_HARDWARE_REQUEST_BURST 0u
#define LL_DMA_TRIGGER_POLARITY_MASKED 0u
#define LL_DMA_TRIGGER_BLOCK_TRANSFER 0u
#define LL_DMA_DIRECTION_PERIPH_TO_MEMORY 0u
#define LL_DMA_DIRECTION_MEMORY_TO_PERIPH 0u
#define LL_DMA_UPDATE_ALL 0u
#define LL_DMA_PRIORITY_HIGH 0u
#define LL_DMA_LINKEDLIST_EXECUTION_Q 0u
hal_uart_handle_t *mx_usart1_uart_gethandle(void);
#endif
