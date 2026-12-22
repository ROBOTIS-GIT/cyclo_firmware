#pragma once

static uint16_t startup_read_register(void *context, uint16_t reg)
{
    (void)context;
    if (reg == W5300_STARTUP_REG_IDR) return getIDR();
    if (reg == W5300_STARTUP_REG_MR) return getMR();
    if (reg == W5300_STARTUP_REG_RTR) return getRTR();
    if (reg == W5300_STARTUP_REG_MTYPER) return getMTYPER();
    if (reg >= W5300_STARTUP_REG_TX0 && reg < W5300_STARTUP_REG_RX0)
        return getSn_TXBUF_SIZE((uint8_t)(reg - W5300_STARTUP_REG_TX0));
    return getSn_RXBUF_SIZE((uint8_t)(reg - W5300_STARTUP_REG_RX0));
}

static void startup_write_register(void *context, uint16_t reg, uint16_t value)
{
    (void)context;
    if (reg == W5300_STARTUP_REG_MR) { setMR(value); }
    else if (reg == W5300_STARTUP_REG_RTR) { setRTR(value); }
    else if (reg == W5300_STARTUP_REG_MTYPER) { setMTYPER(value); }
    else if (reg >= W5300_STARTUP_REG_TX0 && reg < W5300_STARTUP_REG_RX0) {
        setSn_TXBUF_SIZE((uint8_t)(reg - W5300_STARTUP_REG_TX0), (uint8_t)value);
    } else {
        setSn_RXBUF_SIZE((uint8_t)(reg - W5300_STARTUP_REG_RX0), (uint8_t)value);
    }
    __DSB();
}

static void startup_reset(void *context, bool asserted)
{
    (void)context;
    if (asserted) LL_GPIO_ResetOutputPin(FMC_RST_GPIO_Port, FMC_RST_Pin);
    else LL_GPIO_SetOutputPin(FMC_RST_GPIO_Port, FMC_RST_Pin);
    __DSB();
}
