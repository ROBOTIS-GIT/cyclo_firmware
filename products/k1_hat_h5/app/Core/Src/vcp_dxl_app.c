// SPDX-License-Identifier: Apache-2.0
#include "vcp_dxl_app.h"

#include "bootloader_entry.h"
#include "bridge_engine.h"
#include "cyclo_firmware_framework.h"
#include "hub_settings.h"
#include "dcache.h"
#include "dxl_hal_vcp.h"
#include "dxl_ctbl_bridge.h"
#include "h5_fault_log.h"
#include "dxl_slave.h"
#include "main.h"
#include "stm32h5xx_hal.h"
#include "vcp.h"
#include "usbd_cdc_if.h"

#include <string.h>

#define DYNAMIXEL_HUB_DXL_PROCESS_BYTE_BUDGET 1024u
#define DYNAMIXEL_HUB_DXL_IDLE_DRAIN_ITERATIONS 1u
#define DYNAMIXEL_HUB_DXL_RESET_GUARD_US 2000u

static void clean_retained_boot_request_cache(void)
{
    DYNAMIXEL_HUB_DCache_OpRangeOrReset(LL_DCACHE_COMMAND_CLEAN_BY_ADDR,
        (const void *)(uintptr_t)BL_ENTRY_REQUEST_ADDR_H5,
        sizeof(bl_entry_request_t));
}

static dxl_hal_t           s_hal;
static dxl_control_table_t s_ct;
static dxl_slave_t         s_slave;
static cyclo_dxl_device_t  s_cyclo_device;
static cyclo_runtime_t     s_cyclo_runtime;
static uint8_t             s_inited = 0;

static bool apply_vcp_baud(uint8_t baud_index, void *user)
{
    (void)user;
    if (s_hal.set_baudrate == NULL) {
        return false;
    }
    return s_hal.set_baudrate(&s_hal,
        cyclo_dxl_baudrate_from_index(baud_index, 1000000u));
}

static void request_bootloader(void *user)
{
    (void)user;
    H5_FaultLog_CaptureIntentionalReset(3u);
    bl_entry_request_write(BL_ENTRY_REQUEST_ADDR_H5,
                           BL_ENTRY_REQUEST_COMMAND_BOOTLOADER);
    clean_retained_boot_request_cache();
    __DSB();
    __ISB();
    NVIC_SystemReset();
}

static void request_reboot(void *user)
{
    (void)user;
    H5_FaultLog_CaptureIntentionalReset(4u);
    __DSB();
    __ISB();
    NVIC_SystemReset();
}

static const cyclo_dxl_device_hooks_t s_cyclo_hooks = {
    .apply_baud = apply_vcp_baud,
    .request_reboot = request_reboot,
    .request_bootloader = request_bootloader,
};

static bool has_pending_dxl(void *user)
{
    (void)user;
    return uiVCP_GetRecvSize() != 0u ||
           dxl_slave_has_pending_status(&s_slave);
}

static void bootloader_entry_cb(dxl_slave_t *slave)
{
    (void)slave;
    cyclo_dxl_device_guarded_bootloader_entry(&s_cyclo_device);
}

static void reboot_cb(dxl_slave_t *slave)
{
    (void)slave;
    cyclo_dxl_device_guarded_reboot(&s_cyclo_device);
}

void VCP_Dxl_Init(void)
{
    if (s_inited) {
        return;
    }
    if (!DXL_Hal_Vcp_Init(&s_hal)) {
        return;
    }
    cyclo_dxl_device_config_t device_config;
    if (!DXL_Bridge_Init(DXL_BRIDGE_SOURCE_VCP, &s_slave, &s_hal, &s_ct,
                         reboot_cb, bootloader_entry_cb, &device_config)) {
        return;
    }
    (void)apply_vcp_baud(hub_settings[HUB_BAUD], NULL);
    device_config.process_byte_budget = DYNAMIXEL_HUB_DXL_PROCESS_BYTE_BUDGET;
    device_config.idle_drain_iterations = DYNAMIXEL_HUB_DXL_IDLE_DRAIN_ITERATIONS;
    device_config.reset_guard_us = DYNAMIXEL_HUB_DXL_RESET_GUARD_US;
    device_config.hooks = &s_cyclo_hooks;
    if (!cyclo_dxl_device_init(&s_cyclo_device, &device_config)) {
        return;
    }
    if (!DXL_Bridge_RegisterWriteObserver(
            cyclo_dxl_device_notify_write_cb, &s_cyclo_device)) {
        return;
    }
    cyclo_runtime_config_t runtime_config;
    memset(&runtime_config, 0, sizeof(runtime_config));
    runtime_config.slave = &s_slave;
    runtime_config.has_pending_dxl = has_pending_dxl;
    runtime_config.process_byte_budget = DYNAMIXEL_HUB_DXL_PROCESS_BYTE_BUDGET;
    runtime_config.idle_drain_iterations = DYNAMIXEL_HUB_DXL_IDLE_DRAIN_ITERATIONS;
    if (!cyclo_runtime_init(&s_cyclo_runtime, &runtime_config)) {
        return;
    }

    s_inited = 1;
}

void VCP_Dxl_Process(void)
{
    cyclo_runtime_dxl_background_result_t background_result;

    if (!s_inited) {
        return;
    }

    CDC_ServiceRxRearm_FS();

    cyclo_dxl_device_process_pending(&s_cyclo_device);
    (void)cyclo_runtime_process_ready_side_effect(&s_cyclo_runtime);

    if (!has_pending_dxl(NULL)) {
        return;
    }

    (void)cyclo_runtime_drain_dxl(&s_cyclo_runtime,
                                  DYNAMIXEL_HUB_DXL_IDLE_DRAIN_ITERATIONS);
    (void)cyclo_runtime_process_dxl_background(&s_cyclo_runtime,
                                               &background_result);
    cyclo_dxl_device_process_pending(&s_cyclo_device);
}
