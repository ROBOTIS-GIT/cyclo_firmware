#include "main.h"
#include "stm32_system.h"

#include "bootloader.h"
#ifdef H5_BOOT_UDP
#include "boot_udp.h"
#endif
#include "cyclo_dxl_baud.h"
#include "bootloader_entry.h"
#include "bootloader_vcp.h"
#include "dynamixel_hub_boot_flash.h"
#include "usb.h"
#include "usbd_core.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceFS;

static bl_context_t bl;
static bl_stream_t stream;
static uint8_t packet_buf[BL_MAX_PACKET_SIZE];
static uint8_t response_buf[BL_MAX_PACKET_SIZE];
static bool usb_started;

void SystemClock_Config(void);
static void MPU_Config(void);
static bool wait_for_entry_byte(uint32_t timeout_ms);
static void protocol_loop(void);
static void jump_to_app(void);
static void usb_disconnect_gpio_init(void);

#ifndef DYNAMIXEL_HUB_BOOTLOADER_FORCE_STAY
#define DYNAMIXEL_HUB_BOOTLOADER_FORCE_STAY 0
#endif

#ifndef DYNAMIXEL_HUB_BOOTLOADER_ENTRY_TIMEOUT_MS
#define DYNAMIXEL_HUB_BOOTLOADER_ENTRY_TIMEOUT_MS 3000u
#endif

static bool usb_baud_matches(uint8_t index, void *user)
{
    (void)user;
    return linecoding.bitrate == cyclo_dxl_baudrate_from_index(index, 0u);
}

int main(void)
{
    /* Sample the 96-bit UID before system init enables the instruction cache. */
    const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE;
    const uint32_t uid_words[3] = {uid[0], uid[1], uid[2]};
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();

    MPU_Config();
    HAL_Init();
    SystemClock_Config();
    LL_ICACHE_Enable();

    (void)dynamixel_hub_boot_flash_init();

    const bl_config_t cfg = {
        .entry_baud_index = CYCLO_DXL_BAUD_115200_INDEX,
        .baud_mask = CYCLO_DXL_BAUD_MASK_ALL_STANDARD,
        .baud_matches = usb_baud_matches,
        .board_id = K1_HAT_H5_BOOTLOADER_BOARD_ID,
        .app_base = DYNAMIXEL_HUB_APP_BASE,
        .app_max_size = DYNAMIXEL_HUB_APP_MAX_SIZE,
        .app_erase_unit = DYNAMIXEL_HUB_FLASH_ERASE_UNIT,
        .ram_base = DYNAMIXEL_HUB_RAM_BASE,
        .ram_size = DYNAMIXEL_HUB_RAM_SIZE,
        .flash_program_unit = DYNAMIXEL_HUB_FLASH_PROGRAM_UNIT,
        .preferred_chunk_size = BL_MAX_CHUNK_SIZE,
        .erase = dynamixel_hub_boot_erase,
        .program = dynamixel_hub_boot_program,
        .read = dynamixel_hub_boot_read,
        .invalidate_cache = dynamixel_hub_boot_invalidate_cache,
        .meta_get_u8 = dynamixel_hub_boot_meta_get_u8,
        .meta_put_u8 = dynamixel_hub_boot_meta_put_u8,
        .meta_get_u32 = dynamixel_hub_boot_meta_get_u32,
        .meta_put_u32 = dynamixel_hub_boot_meta_put_u32,
    };
    bl_init(&bl, &cfg);
    for (unsigned i = 0; i < BL_UID_SIZE; ++i)
        bl.cfg.device_uid[i] = (uint8_t)(uid_words[i / 4u] >> (8u * (i % 4u)));
    bl_stream_init(&stream);

    bool force_protocol = bl_entry_request_consume(BL_ENTRY_REQUEST_ADDR_H5,
                                                   BL_ENTRY_REQUEST_COMMAND_BOOTLOADER);

#ifdef H5_BOOT_UDP
    /* bl_app_metadata_valid checks the entire image. Check it once per boot. */
    const bool normal_boot = !force_protocol && !DYNAMIXEL_HUB_BOOTLOADER_FORCE_STAY &&
                             bl_app_metadata_valid(&bl);
    if (!normal_boot) {
        if (boot_udp_service(&bl, packet_buf, response_buf)) jump_to_app();
    }
#endif
    boot_cdc_init_transport();
    usb_disconnect_gpio_init();
    MX_USB_PCD_Init();
    LL_GPIO_ResetOutputPin(USB_DISCON_GPIO_Port, USB_DISCON_Pin);
    HAL_Delay(10u);
    usb_started = true;

#ifdef H5_BOOT_UDP
    if (normal_boot && !wait_for_entry_byte(DYNAMIXEL_HUB_BOOTLOADER_ENTRY_TIMEOUT_MS)) {
#else
    if (!force_protocol && !DYNAMIXEL_HUB_BOOTLOADER_FORCE_STAY &&
        !wait_for_entry_byte(DYNAMIXEL_HUB_BOOTLOADER_ENTRY_TIMEOUT_MS) &&
        bl_app_metadata_valid(&bl)) {
#endif
        jump_to_app();
    }

    protocol_loop();
}

static bool wait_for_usb_tx(void)
{
    uint32_t start = HAL_GetTick();
    while (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
        if (!bl_vcp_tx_busy()) return true;
        if (HAL_GetTick() - start >= 1000u) break;
    }
    return false;
}

static bool wait_for_entry_byte(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    while ((HAL_GetTick() - start) < timeout_ms) {
        uint8_t b = 0u;
        if (bl_vcp_read(&b, 1u) == 1u) {
            if (b == BL_ENTRY_BYTE) {
                if (wait_for_usb_tx() && bl_vcp_write(&b, 1u) == 1u) {
                    bl_vcp_flush_rx();
                    return true;
                }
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
        while (bl_vcp_read(&b, 1u) == 1u) {
            if (stream.len == 0u && b == BL_ENTRY_BYTE) {
                if (wait_for_usb_tx()) {
                    (void)bl_vcp_write(&b, 1u);
                }
                continue;
            }
            uint16_t packet_len = 0u;
            int rc = bl_stream_push(&stream, b, packet_buf, &packet_len);
            if (rc == 1) {
                uint16_t response_len = 0u;
                (void)bl_process_packet(&bl, packet_buf, packet_len,
                                        response_buf, &response_len, sizeof(response_buf));
                if (response_len == 0u) continue;
                bool sent = wait_for_usb_tx() &&
                            bl_vcp_write(response_buf, response_len) == response_len;
                if (sent && (bl.baud_change_pending || bl.run_requested)) {
                    sent = wait_for_usb_tx();
                }
                bl_baud_tx_complete(&bl, sent);
                if (sent) last_packet_ms = HAL_GetTick();
                if (bl.run_requested && sent) {
                    HAL_Delay(20u);
                    jump_to_app();
                }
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

/* H5 and C5 share NRST. A system reset here would cycle actuator power. */
static void prepare_app(void *user)
{
    (void)user;
    if (usb_started) {
        HAL_NVIC_DisableIRQ(USB_DRD_FS_IRQn);
        LL_GPIO_SetOutputPin(USB_DISCON_GPIO_Port, USB_DISCON_Pin);
        USBD_DeInit(&hUsbDeviceFS);
    }
    LL_ICACHE_Disable();
    while (ICACHE->SR & ICACHE_SR_BUSYF) {}
    LL_MPU_Disable();
    HAL_RCC_DeInit();
}

static void jump_to_app(void)
{
    (void)stm32_system_jump_to_image(DYNAMIXEL_HUB_APP_BASE, prepare_app, NULL);
    Error_Handler();
}

static void usb_disconnect_gpio_init(void)
{
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB);

    LL_GPIO_InitTypeDef gpio = {0};
    gpio.Pin = USB_DISCON_Pin;
    gpio.Mode = LL_GPIO_MODE_OUTPUT;
    gpio.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    gpio.Pull = LL_GPIO_PULL_NO;
    LL_GPIO_Init(USB_DISCON_GPIO_Port, &gpio);

    LL_GPIO_SetOutputPin(USB_DISCON_GPIO_Port, USB_DISCON_Pin);
    HAL_Delay(50u);
}

void SystemClock_Config(void)
{
    LL_FLASH_SetLatency(LL_FLASH_LATENCY_5);
    while (LL_FLASH_GetLatency() != LL_FLASH_LATENCY_5) {
    }

    LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE0);
    while (LL_PWR_IsActiveFlag_VOS() == 0u) {
    }

    LL_RCC_HSE_Enable();
    while (LL_RCC_HSE_IsReady() != 1u) {
    }
    LL_RCC_HSI48_Enable();
    while (LL_RCC_HSI48_IsReady() != 1u) {
    }
    LL_RCC_CSI_Enable();
    while (LL_RCC_CSI_IsReady() != 1u) {
    }
    LL_RCC_CSI_SetCalibTrimming(32);

    LL_RCC_PLL1_SetSource(LL_RCC_PLL1SOURCE_HSE);
    LL_RCC_PLL1_SetVCOInputRange(LL_RCC_PLLINPUTRANGE_8_16);
    LL_RCC_PLL1_SetVCOOutputRange(LL_RCC_PLLVCORANGE_WIDE);
    LL_RCC_PLL1_SetM(1);
    LL_RCC_PLL1_SetN(31);
    LL_RCC_PLL1_SetP(2);
    LL_RCC_PLL1_SetQ(3);
    LL_RCC_PLL1_SetR(2);
    LL_RCC_PLL1P_Enable();
    LL_RCC_PLL1FRACN_Enable();
    LL_RCC_PLL1_SetFRACN(2048);
    LL_RCC_PLL1_Enable();
    while (LL_RCC_PLL1_IsReady() != 1u) {
    }

    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL1);
    while (LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL1) {
    }

    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
    LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_1);
    LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);
    LL_RCC_SetAPB3Prescaler(LL_RCC_APB3_DIV_1);
    LL_SetSystemCoreClock(250000000u);

    if (HAL_InitTick(TICK_INT_PRIORITY) != HAL_OK) {
        Error_Handler();
    }
}

static void MPU_Config(void)
{
    LL_MPU_Disable();
    LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER0,
                        LL_MPU_INSTRUCTION_ACCESS_DISABLE | LL_MPU_ACCESS_NOT_SHAREABLE,
                        LL_MPU_ATTRIBUTES_NUMBER0,
                        0x08FFF800u,
                        0x08FFFFFFu);
    LL_MPU_EnableRegion(LL_MPU_REGION_NUMBER0);
    LL_MPU_ConfigAttributes(LL_MPU_ATTRIBUTES_NUMBER0, LL_MPU_NOT_CACHEABLE);
#ifdef H5_BOOT_UDP
    LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER2,
                        LL_MPU_INSTRUCTION_ACCESS_DISABLE | LL_MPU_ACCESS_INNER_SHAREABLE,
                        LL_MPU_ATTRIBUTES_NUMBER2, 0x60000000u, 0x6FFFFFFFu);
    LL_MPU_EnableRegion(LL_MPU_REGION_NUMBER2);
    LL_MPU_ConfigAttributes(LL_MPU_ATTRIBUTES_NUMBER2, LL_MPU_NOT_CACHEABLE);
#endif
    LL_MPU_Enable(LL_MPU_CTRL_PRIVILEGED_DEFAULT);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
