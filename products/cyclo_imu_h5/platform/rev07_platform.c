#include "rev07_platform.h"
#include "icm_board_profile.h"

/* The six-register node is aligned within a single 64 KiB SRAM1 window.
 * SRAM1 is not data-cached. Reads in the code address space can use ICACHE. */
static uint32_t uart_rx_node[8] __attribute__((aligned(32)));
uint32_t *rev07_uart_rx_node(void) { return uart_rx_node; }

static bool wait_register(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    const uint32_t start = HAL_GetTick();
    uint32_t remaining = 10000000u;
    while ((*reg & mask) != value) {
        if (--remaining == 0u || (uint32_t)(HAL_GetTick() - start) >= 100u) return false;
    }
    return true;
}

bool rev07_read_device_uid(uint8_t uid[12])
{
    if (uid == NULL) return false;
    /* H562 UID reads through enabled ICACHE produced a precise BusFault at
     * 0x08fff800 on the board. Read once at startup with the cache quiesced. */
    const bool cache_enabled = LL_ICACHE_IsEnabled() != 0u;
    LL_ICACHE_Disable();
    __DSB();
    __ISB();
    if (!wait_register(&ICACHE->SR, ICACHE_SR_BUSYF, 0u)) {
        if (cache_enabled) LL_ICACHE_Enable();
        return false;
    }
    const volatile uint32_t *words = (const volatile uint32_t *)UID_BASE;
    for (unsigned i = 0u; i < 3u; ++i) {
        const uint32_t value = words[i];
        for (unsigned j = 0u; j < 4u; ++j) uid[4u * i + j] = (uint8_t)(value >> (8u * j));
    }
    __DSB();
    if (cache_enabled) LL_ICACHE_Enable();
    __ISB();
    return true;
}

static void alternate(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    /* H5 LL GPIO setters accept one pin, not a combined mask. */
    for (uint32_t index = 0u; index < 16u; ++index) {
        const uint32_t bit = 1u << index;
        if ((pin & bit) == 0u) continue;
        LL_GPIO_SetPinPull(port, bit, LL_GPIO_PULL_NO);
        LL_GPIO_SetPinOutputType(port, bit, LL_GPIO_OUTPUT_PUSHPULL);
        LL_GPIO_SetPinSpeed(port, bit, LL_GPIO_SPEED_FREQ_VERY_HIGH);
        if (index < 8u) LL_GPIO_SetAFPin_0_7(port, bit, af);
        else LL_GPIO_SetAFPin_8_15(port, bit, af);
        LL_GPIO_SetPinMode(port, bit, LL_GPIO_MODE_ALTERNATE);
    }
}

int mx_system_init(void)
{
    if (HAL_Init() != HAL_OK) return -1;
    LL_FLASH_SetLatency(LL_FLASH_LATENCY_5);
    if (!wait_register(&FLASH->ACR, FLASH_ACR_LATENCY, LL_FLASH_LATENCY_5)) return -1;
    LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE0);
    if (!wait_register(&PWR->VOSSR, PWR_VOSSR_VOSRDY, PWR_VOSSR_VOSRDY)) return -1;
    LL_RCC_HSE_Enable();
    if (!wait_register(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) return -1;
    LL_RCC_PLL1_SetSource(LL_RCC_PLL1SOURCE_HSE);
    LL_RCC_PLL1_SetVCOInputRange(LL_RCC_PLLINPUTRANGE_8_16);
    LL_RCC_PLL1_SetVCOOutputRange(LL_RCC_PLLVCORANGE_WIDE);
    /* 240 MHz permits integer-only 32 kHz TIM1 output (7500 ticks). */
    LL_RCC_PLL1_SetM(1); LL_RCC_PLL1_SetN(30); LL_RCC_PLL1_SetP(2);
    LL_RCC_PLL1_SetQ(3); LL_RCC_PLL1_SetR(2);
    LL_RCC_PLL1FRACN_Disable(); LL_RCC_PLL1_SetFRACN(0);
    LL_RCC_PLL1P_Enable(); LL_RCC_PLL1_Enable();
    if (!wait_register(&RCC->CR, RCC_CR_PLL1RDY, RCC_CR_PLL1RDY)) return -1;
    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
    LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_1);
    LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);
    LL_RCC_SetAPB3Prescaler(LL_RCC_APB3_DIV_1);
    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL1);
    if (!wait_register(&RCC->CFGR1, RCC_CFGR1_SWS, LL_RCC_SYS_CLKSOURCE_STATUS_PLL1)) return -1;
    SystemCoreClock = 240000000u;
    if (HAL_InitTick(TICK_INT_PRIORITY) != HAL_OK) return -1;
    /* Crystal-locked 216 MHz / 36 provides an exact 6 Mbps UART clock. */
    LL_RCC_PLL2_SetSource(LL_RCC_PLL2SOURCE_HSE);
    LL_RCC_PLL2_SetVCOInputRange(LL_RCC_PLLINPUTRANGE_4_8);
    LL_RCC_PLL2_SetVCOOutputRange(LL_RCC_PLLVCORANGE_WIDE);
    LL_RCC_PLL2_SetM(4); LL_RCC_PLL2_SetN(54);
    LL_RCC_PLL2_SetP(2); LL_RCC_PLL2_SetQ(1); LL_RCC_PLL2_SetR(2);
    LL_RCC_PLL2P_Enable(); LL_RCC_PLL2Q_Enable(); LL_RCC_PLL2_Enable();
    if (!wait_register(&RCC->CR, RCC_CR_PLL2RDY, RCC_CR_PLL2RDY)) return -1;
    LL_RCC_SetUARTClockSource(LL_RCC_UART5_CLKSOURCE_PLL2Q);
    /* SPI2: 108 MHz kernel / 16 = 6.75 MHz, below the sensor's 24 MHz limit. */
    LL_RCC_SetSPIClockSource(LL_RCC_SPI2_CLKSOURCE_PLL2P);
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPDMA1 | LL_AHB1_GRP1_PERIPH_CRC);
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB |
                            LL_AHB2_GRP1_PERIPH_GPIOC | LL_AHB2_GRP1_PERIPH_GPIOI);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_UART5 | LL_APB1_GRP1_PERIPH_SPI2);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM15);
    alternate(GPIOI, LL_GPIO_PIN_1 | LL_GPIO_PIN_2 | LL_GPIO_PIN_3, LL_GPIO_AF_5);
    alternate(GPIOB, LL_GPIO_PIN_12 | LL_GPIO_PIN_13, ICM_BOARD_USART2_TX_AF);
    alternate(GPIOC, LL_GPIO_PIN_8, LL_GPIO_AF_8);
    LL_GPIO_SetOutputPin(GPIOI, LL_GPIO_PIN_0);
    LL_GPIO_SetPinMode(GPIOI, LL_GPIO_PIN_0, LL_GPIO_MODE_OUTPUT);
    LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_1);
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_1, LL_GPIO_MODE_OUTPUT);
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_2, LL_GPIO_MODE_INPUT);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_2, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_1, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_1, LL_GPIO_PULL_NO);
    /* Do not drive PA8 until the app verifies sensor pin 9 as CLKIN. */
    LL_GPIO_SetPinMode(GPIOA, ICM_BOARD_IMU_PIN9_PIN, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinPull(GPIOA, ICM_BOARD_IMU_PIN9_PIN, LL_GPIO_PULL_NO);
    UART5->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_OVER8;
    UART5->CR2 = 0u; UART5->CR3 = USART_CR3_DEM;
    /* Allow the RS-485 driver to settle before the first start bit.
     * With 8x oversampling, 31 samples give about 646 ns at 6 Mbps. */
    LL_USART_SetDEAssertionTime(UART5, 31u);
    LL_USART_SetBaudRate(UART5, 216000000u, LL_USART_PRESCALER_DIV1,
                        LL_USART_OVERSAMPLING_8, 115200u);
    LL_USART_Enable(UART5);
    LL_CRC_SetPolynomialSize(CRC, LL_CRC_POLYLENGTH_16B);
    LL_CRC_SetPolynomialCoef(CRC, 0x8005u);
    LL_CRC_SetInputDataReverseMode(CRC, LL_CRC_INDATA_REVERSE_NONE);
    LL_CRC_SetOutputDataReverseMode(CRC, LL_CRC_OUTDATA_REVERSE_NONE);
    LL_ICACHE_Enable();
    return SYSTEM_OK;
}
