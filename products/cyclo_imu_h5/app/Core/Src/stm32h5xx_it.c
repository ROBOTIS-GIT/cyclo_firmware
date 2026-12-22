#include "main.h"

#include "icm_dxl_uart.h"
#include "icm_spi_dma.h"
#include "icm_fatal_stop.h"

extern void icm_dxl_note_uart_irq(void);
extern void icm_imu_int1_irq(void);
#if ICM42688_ENABLE_INT2_FIFO_FULL
extern void icm_imu_int2_irq(void);
#endif
extern void icm_imu_service_timer_trigger_irq(void);

void UART5_IRQHandler(void)
{
#if DXL_UART_RX_END_TIMESTAMP && ICM_IMU_PRODUCTION_PIPELINE
    /* RX DMA is already polled. IDLE only timestamps its current boundary. */
    (void)icm_dxl_uart_irq_handler();
#else
    if (icm_dxl_uart_irq_handler()) {
        icm_dxl_note_uart_irq();
    }
#endif
}

void TIM15_IRQHandler(void)
{
    if (LL_TIM_IsEnabledIT_UPDATE(TIM15) != 0u &&
        LL_TIM_IsActiveFlag_UPDATE(TIM15) != 0u) {
        LL_TIM_ClearFlag_UPDATE(TIM15);
        icm_imu_service_timer_trigger_irq();
    }
}

void ICM_BOARD_IMU_INT1_IRQ_HANDLER(void)
{
    if (LL_EXTI_IsActiveRisingFlag_0_31(
            ICM_BOARD_IMU_INT1_EXTI_LINE) != 0u) {
        LL_EXTI_ClearRisingFlag_0_31(ICM_BOARD_IMU_INT1_EXTI_LINE);
        icm_imu_int1_irq();
    }
    if (LL_EXTI_IsActiveFallingFlag_0_31(
            ICM_BOARD_IMU_INT1_EXTI_LINE) != 0u) {
        LL_EXTI_ClearFallingFlag_0_31(ICM_BOARD_IMU_INT1_EXTI_LINE);
    }
}

#if ICM42688_ENABLE_INT2_FIFO_FULL
void ICM_BOARD_IMU_INT2_IRQ_HANDLER(void)
{
    if (LL_EXTI_IsActiveRisingFlag_0_31(
            ICM_BOARD_IMU_INT2_EXTI_LINE) != 0u) {
        LL_EXTI_ClearRisingFlag_0_31(ICM_BOARD_IMU_INT2_EXTI_LINE);
        icm_imu_int2_irq();
    }
    if (LL_EXTI_IsActiveFallingFlag_0_31(
            ICM_BOARD_IMU_INT2_EXTI_LINE) != 0u) {
        LL_EXTI_ClearFallingFlag_0_31(ICM_BOARD_IMU_INT2_EXTI_LINE);
    }
}
#endif

void GPDMA1_Channel2_IRQHandler(void)
{
    icm_spi_dma_tx_irq_handler();
}

void GPDMA1_Channel3_IRQHandler(void)
{
    icm_spi_dma_rx_irq_handler();
}

/* The shared application retains the C5 HAL callback name. H5's minimal
 * SysTick handler must forward it as well as advancing the HAL timebase;
 * otherwise the startup access fence consumes the only acquisition event. */
extern void HAL_CORTEX_SYSTICK_Callback(void);
void SysTick_Handler(void)
{
    HAL_IncTick();
    HAL_CORTEX_SYSTICK_Callback();
}
void HardFault_Handler(void) { icm_fatal_stop(ICM_FATAL_HARDFAULT); }
void MemManage_Handler(void) { icm_fatal_stop(ICM_FATAL_MEMMANAGE); }
void BusFault_Handler(void) { icm_fatal_stop(ICM_FATAL_BUSFAULT); }
void UsageFault_Handler(void) { icm_fatal_stop(ICM_FATAL_USAGEFAULT); }
void NMI_Handler(void)
{
    extern bool retained_h562_ecc_nmi(uint32_t rcc_cifr, uint32_t ecc);
    if (retained_h562_ecc_nmi(RCC->CIFR, FLASH->ECCDETR)) return;
    icm_fatal_stop(ICM_FATAL_NMI);
}
