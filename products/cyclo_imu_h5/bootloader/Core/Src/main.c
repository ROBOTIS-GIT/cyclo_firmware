#include "main.h"

#include "bootloader.h"
#include "cyclo_dxl_baud.h"
#include "bootloader_entry.h"
#include "icm_boot_flash.h"
#include "icm_boot_settings.h"
#include "icm_boot_uart.h"
#include "cyclo_stm32_timebase.h"
#include "stm32_system.h"

static bl_context_t bl;
static bl_stream_t stream;
static uint8_t packet_buf[BL_MAX_PACKET_SIZE];
static uint8_t response_buf[BL_MAX_PACKET_SIZE];
static volatile uint32_t run_app_magic __attribute__((section(".noinit")));
static volatile uint32_t icm_boot_clock_faults;
static stm32_system_clock_snapshot_t icm_boot_clock_snapshot;
static volatile uint32_t icm_boot_settings_source;
static volatile uint32_t icm_boot_settings_generation;
static volatile uint32_t icm_boot_settings_recovery_forced;

static void validate_clock_config(void);
static bool wait_for_entry_byte(uint32_t timeout_ms);
static bool app_runnable(void);
static void protocol_loop(void);
static void run_app(void);
static void jump_to_app_pre_deinit(void *user);
static void jump_to_app(void);

#ifndef ICM_BOOTLOADER_FORCE_STAY
#define ICM_BOOTLOADER_FORCE_STAY 0
#endif

#ifndef ICM_BOOTLOADER_ENTRY_TIMEOUT_MS
#define ICM_BOOTLOADER_ENTRY_TIMEOUT_MS 500u
#endif

#ifndef ICM_BOOTLOADER_RAW_ENTRY_WITH_VALID_APP
#define ICM_BOOTLOADER_RAW_ENTRY_WITH_VALID_APP 0
#endif

#define ICM_RUN_APP_MAGIC 0x49434150u
#define ICM_CORE_CLOCK_HZ 240000000u

#ifndef ICM_BOOTLOADER_BOARD_ID
#define ICM_BOOTLOADER_BOARD_ID ICM_BOARD_BOOTLOADER_ID
#endif

_Static_assert(sizeof(ICM_BOOTLOADER_BOARD_ID) <= 32u,
               "bootloader board ID exceeds the protocol limit");

static void set_transport_baud(uint8_t index, void *user)
{
    (void)user;
    icm_boot_uart_set_baud(cyclo_dxl_baudrate_from_index(index, ICM_BOOT_RECOVERY_UART_BAUD));
}

int main(void)
{
    /* Sample the 96-bit UID before system init enables the instruction cache. */
    const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE;
    const uint32_t uid_words[3] = {uid[0], uid[1], uid[2]};
    if (mx_system_init() != SYSTEM_OK) {
        Error_Handler();
    }
    if (!stm32_system_configure_systick_1ms(
            SystemCoreClock,
            STM32_SYSTEM_IRQ_PRIORITY_LOWEST)) {
        Error_Handler();
    }
    validate_clock_config();

    stm32_system_clear_flash_empty_flag();
    stm32_system_mask_flash_ecc_nmi();

    const bool storage_ready = icm_boot_flash_init();
    const icm_boot_settings_selection_t boot_settings =
        icm_boot_settings_load(storage_ready);
    icm_boot_settings_source = (uint32_t)boot_settings.source;
    icm_boot_settings_generation = boot_settings.generation;
    icm_boot_settings_recovery_forced = boot_settings.force_recovery ? 1u : 0u;

    const bl_config_t cfg = {
        .entry_baud_index = CYCLO_DXL_BAUD_115200_INDEX,
        .baud_mask = CYCLO_DXL_BAUD_MASK_ALL_STANDARD,
        .set_baud = set_transport_baud,
        .board_id = ICM_BOOTLOADER_BOARD_ID,
        .app_base = ICM_APP_BASE,
        .app_max_size = ICM_APP_MAX_SIZE,
        .app_erase_unit = ICM_FLASH_ERASE_UNIT,
        .ram_base = ICM_RAM_BASE,
        .ram_size = ICM_RAM_SIZE,
        .flash_program_unit = ICM_FLASH_PROGRAM_UNIT,
        .preferred_chunk_size = BL_MAX_CHUNK_SIZE,
        .erase = icm_boot_erase,
        .program = icm_boot_program,
        .read = icm_boot_read,
        .invalidate_cache = icm_boot_invalidate_cache,
        .meta_get_u8 = icm_boot_meta_get_u8,
        .meta_put_u8 = icm_boot_meta_put_u8,
        .meta_get_u32 = icm_boot_meta_get_u32,
        .meta_put_u32 = icm_boot_meta_put_u32,
    };
    bl_init(&bl, &cfg);
    for (unsigned i = 0; i < BL_UID_SIZE; ++i)
        bl.cfg.device_uid[i] = (uint8_t)(uid_words[i / 4u] >> (8u * (i % 4u)));
    bl_stream_init(&stream);

    const bool entry_request =
        bl_entry_request_consume(BL_ENTRY_REQUEST_ADDR_H5,
                                 BL_ENTRY_REQUEST_COMMAND_BOOTLOADER);
    bool force_protocol = boot_settings.force_recovery || entry_request;
    if (force_protocol) {
        run_app_magic = 0u;
    }

    if (!force_protocol && run_app_magic == ICM_RUN_APP_MAGIC) {
        run_app_magic = 0u;
        if (app_runnable()) {
            jump_to_app();
        }
    }

    icm_boot_uart_init();

    const bool app_valid = app_runnable();
    if (!force_protocol && !ICM_BOOTLOADER_FORCE_STAY && app_valid) {
        bool raw_entry_requested = false;
        if (ICM_BOOTLOADER_ENTRY_TIMEOUT_MS > 0u) {
            raw_entry_requested = wait_for_entry_byte(ICM_BOOTLOADER_ENTRY_TIMEOUT_MS);
        }
        if (!raw_entry_requested) {
            jump_to_app();
        }
    }

    protocol_loop();
}

static void validate_clock_config(void)
{
    stm32_system_clock_expectation_t expectation;

    if (!stm32_system_clock_expect_all_equal(
            &expectation,
            ICM_CORE_CLOCK_HZ,
            LL_RCC_SYS_CLKSOURCE_STATUS_PLL1,
            STM32_SYSTEM_CLOCK_READY_HSE |
                STM32_SYSTEM_CLOCK_READY_PSIS)) {
        Error_Handler();
    }

    icm_boot_clock_faults =
        stm32_system_clock_validate(&expectation, &icm_boot_clock_snapshot);
    if (icm_boot_clock_faults != STM32_SYSTEM_CLOCK_FAULT_NONE) {
        Error_Handler();
    }
}

static bool app_runnable(void)
{
    return bl_app_metadata_valid(&bl);
}

static bool wait_for_entry_byte(uint32_t timeout_ms)
{
    cyclo_stm32_timebase_init();

    const bool use_dwt = cyclo_stm32_timebase_cycle_counter_running();
    const uint32_t tick_start = HAL_GetTick();
    uint32_t systick_last = SysTick->VAL;
    uint32_t systick_elapsed = 0u;
    uint32_t start = cyclo_stm32_timebase_cycles_now();
    uint32_t timeout_cycles = cyclo_stm32_timebase_cycles_from_ms(timeout_ms, 48000u);
    while (1) {
        systick_elapsed += cyclo_stm32_timebase_systick_elapsed_cycles(&systick_last);
        if (systick_elapsed >= timeout_cycles) {
            break;
        }
        if ((uint32_t)(HAL_GetTick() - tick_start) >= timeout_ms) {
            break;
        }
        if (use_dwt &&
            (uint32_t)(cyclo_stm32_timebase_cycles_now() - start) >= timeout_cycles) {
            break;
        }

        uint8_t b = 0u;
        if (icm_boot_uart_read(&b, 1u) == 1u) {
            if (b == BL_ENTRY_BYTE) {
                (void)icm_boot_uart_write(&b, 1u);
                icm_boot_uart_flush_rx();
                return true;
            }
        }
    }
    return false;
}

static void protocol_loop(void)
{
    uint32_t last_packet_ms = HAL_GetTick();
    while (1) {
        uint8_t b = 0u;
        while (icm_boot_uart_read(&b, 1u) == 1u) {
            if (stream.len == 0u && b == BL_ENTRY_BYTE) {
                (void)icm_boot_uart_write(&b, 1u);
                continue;
            }

            uint16_t packet_len = 0u;
            int rc = bl_stream_push(&stream, b, packet_buf, &packet_len);
            if (rc == 1) {
                uint16_t response_len = 0u;
                (void)bl_process_packet(&bl, packet_buf, packet_len,
                                        response_buf, &response_len, sizeof(response_buf));
                const bool response_complete = response_len > 0u &&
                    icm_boot_uart_write(response_buf, response_len) == response_len;
                bl_baud_tx_complete(&bl, response_complete);
                if (response_complete) last_packet_ms = HAL_GetTick();
                if (bl.run_requested && response_complete) {
                    run_app();
                }
                /* A failed TC fence must not defer reset until an unrelated ACK. */
                bl.run_requested = false;
            }
        }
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

    run_app_magic = ICM_RUN_APP_MAGIC;
    __DSB();
    __ISB();
    NVIC_SystemReset();
}

static void jump_to_app_pre_deinit(void *user)
{
    (void)user;
    icm_boot_uart_deinit();
}

static void jump_to_app(void)
{
    (void)stm32_system_jump_to_image(ICM_APP_BASE,
                                       jump_to_app_pre_deinit,
                                       NULL);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
