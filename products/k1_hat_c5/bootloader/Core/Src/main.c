#include "main.h"

#include "bootloader.h"
#include "cyclo_dxl_baud.h"
#include "bootloader_entry.h"
#include "hat_boot_flash.h"
#include "hat_boot_uart.h"

static bl_context_t bl;
static bl_stream_t stream;
static uint8_t packet_buf[BL_MAX_PACKET_SIZE];
static uint8_t response_buf[BL_MAX_PACKET_SIZE];
static volatile uint32_t run_app_magic __attribute__((section(".noinit")));

static void bootloader_clear_flash_empty_flag(void);
static void bootloader_mask_flash_ecc_nmi(void);
static bool backup_entry_request_active(void);
static void backup_entry_request_clear(void);
static bool wait_for_entry_byte(uint32_t timeout_ms);
static uint32_t boot_time_cycles_from_ms(uint32_t ms);
static bool dwt_cycle_counter_running(void);
static uint32_t systick_elapsed_cycles(uint32_t *last_val);
static bool app_runnable(void);
static void protocol_loop(void);
static void run_app(void);
static void jump_to_app(void);

#ifndef HAT_BOOTLOADER_FORCE_STAY
#define HAT_BOOTLOADER_FORCE_STAY 0
#endif

#ifndef HAT_BOOTLOADER_ENTRY_TIMEOUT_MS
#define HAT_BOOTLOADER_ENTRY_TIMEOUT_MS 500u
#endif

#ifndef HAT_BOOTLOADER_RAW_ENTRY_WITH_VALID_APP
#define HAT_BOOTLOADER_RAW_ENTRY_WITH_VALID_APP 0
#endif

#define HAT_RUN_APP_MAGIC 0x49434150u
#define K1_HAT_C5_BOOT_BKP_MAGIC 0x4b31424cu

#ifndef HAT_BOOTLOADER_BOARD_ID
#define HAT_BOOTLOADER_BOARD_ID "k1_hat_c5"
#endif

#if HAT_BOOTLOADER_UART_BAUD != 115200u
#error "C5 boot recovery must start at 115200 bps"
#endif

static void set_transport_baud(uint8_t index, void *user)
{
    (void)user;
    hat_boot_uart_set_baud(cyclo_dxl_baudrate_from_index(index, HAT_BOOTLOADER_UART_BAUD));
}

int main(void)
{
    /* Sample the 96-bit UID before system init enables the instruction cache. */
    const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE;
    const uint32_t uid_words[3] = {uid[0], uid[1], uid[2]};
    /* Consume the SRAM marker before any HAL/system initialisation. The marker
     * lives in the linker-reserved final 16 bytes of SRAM and must survive the
     * app's NVIC system reset. */
    const bool ram_entry_requested =
        bl_entry_request_consume(BL_ENTRY_REQUEST_ADDR_C5,
                                 BL_ENTRY_REQUEST_COMMAND_BOOTLOADER);

    if (mx_system_init() != SYSTEM_OK) {
        Error_Handler();
    }

    bootloader_clear_flash_empty_flag();
    bootloader_mask_flash_ecc_nmi();

    (void)hat_boot_flash_init();

    const bl_config_t cfg = {
        .entry_baud_index = CYCLO_DXL_BAUD_115200_INDEX,
        .baud_mask = CYCLO_DXL_BAUD_MASK_ALL_STANDARD,
        .set_baud = set_transport_baud,
        .board_id = HAT_BOOTLOADER_BOARD_ID,
        .app_base = HAT_APP_BASE,
        .app_max_size = HAT_APP_MAX_SIZE,
        .app_erase_unit = HAT_FLASH_ERASE_UNIT,
        .ram_base = HAT_RAM_BASE,
        .ram_size = HAT_RAM_SIZE,
        .flash_program_unit = HAT_FLASH_PROGRAM_UNIT,
        .preferred_chunk_size = BL_MAX_CHUNK_SIZE,
        .erase = hat_boot_erase,
        .program = hat_boot_program,
        .read = hat_boot_read,
        .invalidate_cache = hat_boot_invalidate_cache,
        .meta_get_u8 = hat_boot_meta_get_u8,
        .meta_put_u8 = hat_boot_meta_put_u8,
        .meta_get_u32 = hat_boot_meta_get_u32,
        .meta_put_u32 = hat_boot_meta_put_u32,
    };
    bl_init(&bl, &cfg);
    for (unsigned i = 0; i < BL_UID_SIZE; ++i)
        bl.cfg.device_uid[i] = (uint8_t)(uid_words[i / 4u] >> (8u * (i % 4u)));
    bl_stream_init(&stream);

    bool force_protocol = ram_entry_requested || backup_entry_request_active();
    if (force_protocol) {
        run_app_magic = 0u;
    }

    if (!force_protocol && run_app_magic == HAT_RUN_APP_MAGIC) {
        run_app_magic = 0u;
        if (app_runnable()) {
            jump_to_app();
        }
    }

    hat_boot_uart_init();

    const bool app_valid = app_runnable();
    if (!force_protocol && !HAT_BOOTLOADER_FORCE_STAY && app_valid) {
        bool raw_entry_requested = false;
        if (HAT_BOOTLOADER_ENTRY_TIMEOUT_MS > 0u) {
            raw_entry_requested = wait_for_entry_byte(HAT_BOOTLOADER_ENTRY_TIMEOUT_MS);
        }
        if (!raw_entry_requested) {
            jump_to_app();
        }
    }

    protocol_loop();
}

static void bootloader_clear_flash_empty_flag(void)
{
#if defined(FLASH_ACR_EMPTY)
    /*
     * STM32C5 keeps the EMPTY boot flag set after first programming on some
     * fresh boards/debug flows. If it remains set, the next reset can enter
     * system memory instead of user flash. The SWD flash target also clears it,
     * but clearing again here is harmless once the bootloader is running.
     */
    FLASH->ACR &= ~FLASH_ACR_EMPTY;
#endif
}

static void bootloader_mask_flash_ecc_nmi(void)
{
#if defined(SBS) && defined(SBS_ECCNMIR_ECCNMI_MASK_EN)
    /*
     * STM32C5 can route Flash double-ECC events to NMI. During bring-up the
     * EEPROM area may contain erased/partial flash rows, so the bootloader must
     * not get trapped in the generated weak NMI handler while probing metadata.
     */
    LL_SBS_FLASH_DisableECCNMI();
#endif
}

static bool backup_entry_request_active(void)
{
    LL_APB3_GRP1_EnableClock(LL_APB3_GRP1_PERIPH_RTCAPB);
    LL_PWR_DisableRTCDomainWriteProtection();

    return (TAMP->BKP0R == K1_HAT_C5_BOOT_BKP_MAGIC) &&
           (TAMP->BKP1R == BL_ENTRY_REQUEST_COMMAND_BOOTLOADER) &&
           (TAMP->BKP2R == ~K1_HAT_C5_BOOT_BKP_MAGIC) &&
           (TAMP->BKP3R == ~BL_ENTRY_REQUEST_COMMAND_BOOTLOADER);
}

static void backup_entry_request_clear(void)
{
    LL_APB3_GRP1_EnableClock(LL_APB3_GRP1_PERIPH_RTCAPB);
    LL_PWR_DisableRTCDomainWriteProtection();

    TAMP->BKP0R = 0u;
    TAMP->BKP1R = 0u;
    TAMP->BKP2R = 0u;
    TAMP->BKP3R = 0u;
}

static bool app_runnable(void)
{
    return bl_app_metadata_valid(&bl);
}

static bool wait_for_entry_byte(uint32_t timeout_ms)
{
    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0u) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    }
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    const bool use_dwt = dwt_cycle_counter_running();
    const uint32_t tick_start = HAL_GetTick();
    uint32_t systick_last = SysTick->VAL;
    uint32_t systick_elapsed = 0u;
    uint32_t start = DWT->CYCCNT;
    uint32_t timeout_cycles = boot_time_cycles_from_ms(timeout_ms);
    while (1) {
        systick_elapsed += systick_elapsed_cycles(&systick_last);
        if (systick_elapsed >= timeout_cycles) {
            break;
        }
        if ((uint32_t)(HAL_GetTick() - tick_start) >= timeout_ms) {
            break;
        }
        if (use_dwt && (uint32_t)(DWT->CYCCNT - start) >= timeout_cycles) {
            break;
        }

        uint8_t b = 0u;
        if (hat_boot_uart_read(&b, 1u) == 1u) {
            if (b == BL_ENTRY_BYTE) {
                (void)hat_boot_uart_write(&b, 1u);
                hat_boot_uart_flush_rx();
                return true;
            }
        }
    }
    return false;
}

static uint32_t boot_time_cycles_from_ms(uint32_t ms)
{
    uint32_t cycles_per_ms = SystemCoreClock / 1000u;
    if (cycles_per_ms == 0u) {
        cycles_per_ms = 48000u;
    }
    return cycles_per_ms * ms;
}

static bool dwt_cycle_counter_running(void)
{
    uint32_t a = DWT->CYCCNT;
    for (volatile uint32_t i = 0u; i < 256u; i++) {
        __NOP();
    }
    return DWT->CYCCNT != a;
}

static uint32_t systick_elapsed_cycles(uint32_t *last_val)
{
    uint32_t load = SysTick->LOAD + 1u;
    uint32_t now = SysTick->VAL;
    uint32_t elapsed = 0u;

    if ((SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) == 0u || load == 0u) {
        *last_val = now;
        return 0u;
    }

    if (*last_val >= now) {
        elapsed = *last_val - now;
    } else {
        elapsed = *last_val + load - now;
    }
    *last_val = now;
    return elapsed;
}

static void protocol_loop(void)
{
    uint32_t last_packet_ms = HAL_GetTick();
    while (1) {
        uint8_t b = 0u;
        while (hat_boot_uart_read(&b, 1u) == 1u) {
            if (stream.len == 0u && b == BL_ENTRY_BYTE) {
                (void)hat_boot_uart_write(&b, 1u);
                continue;
            }

            uint16_t packet_len = 0u;
            int rc = bl_stream_push(&stream, b, packet_buf, &packet_len);
            if (rc == 1) {
                uint16_t response_len = 0u;
                (void)bl_process_packet(&bl, packet_buf, packet_len,
                                        response_buf, &response_len, sizeof(response_buf));
                const bool delivered = response_len > 0u &&
                    hat_boot_uart_write(response_buf, response_len) == response_len;
                bl_baud_tx_complete(&bl, delivered);
                if (delivered) {
                    last_packet_ms = HAL_GetTick();
                    if (bl.run_requested) run_app();
                }
                bl.run_requested = false;
            }
        }
        /* A lost ACK/probe or a probe-only session returns to recovery speed.
         * Never retune the line while an application transfer is in progress. */
        if (bl.active_baud_index != bl.cfg.entry_baud_index && !bl.update_started &&
            HAL_GetTick() - last_packet_ms >= 3000u) {
            bl_baud_restore(&bl);
            bl_stream_init(&stream);
        }
    }
}

static void run_app(void)
{
    if (!app_runnable()) {
        return;
    }

    run_app_magic = 0u;
    /* Keep an explicit bootloader request latched across any reset caused by
     * the H5/C5 reset topology. Clear it only when the host has completed the
     * update and explicitly asks the bootloader to run the valid app. */
    backup_entry_request_clear();
    __DSB();
    __ISB();
    jump_to_app();
}

static void jump_to_app(void)
{
    uint32_t app_stack = *(volatile uint32_t *)(uintptr_t)HAT_APP_BASE;
    uint32_t app_reset = *(volatile uint32_t *)(uintptr_t)(HAT_APP_BASE + 4u);
    void (*app_entry)(void) = (void (*)(void))(uintptr_t)app_reset;

    hat_boot_uart_deinit();
    /* HAL_DeInit resets all of GPIOB, floating RC_ESTOP. Reset only
     * the loader UART. The app takes over the GPIO pins in place. */
    LL_APB1_GRP1_ForceReset(LL_APB1_GRP1_PERIPH_USART2);
    LL_APB1_GRP1_ReleaseReset(LL_APB1_GRP1_PERIPH_USART2);

    __disable_irq();
    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL = 0u;
    for (uint32_t i = 0u; i < 8u; i++) {
        NVIC->ICER[i] = 0xffffffffu;
        NVIC->ICPR[i] = 0xffffffffu;
    }

    SCB->VTOR = HAT_APP_BASE;
    __set_CONTROL(0u);
#if defined(__ARM_FEATURE_CMSE) || defined(__ARM_ARCH_8M_MAIN__)
    __set_MSPLIM(0u);
    __set_PSPLIM(0u);
#endif
    __set_MSP(app_stack);
    __DSB();
    __ISB();
    __enable_irq();
    app_entry();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
