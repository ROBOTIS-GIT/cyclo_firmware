/**
 * service_sock.c - DYNAMIXEL Hub configuration over UDP.
 */

#include "service_sock.h"

#include "service_sock_tx.h"
#include "wiznet_async_tx_w5300.h"
#include "hat_transport_timing.h"

#include "bootloader_entry.h"
#include "bridge_engine.h"
#include "cyclo_dxl_baud.h"
#include "cyclo_dxl_device.h"
#include "cyclo_runtime.h"
#include "dcache.h"
#include "dxl_ctbl_bridge.h"
#include "dxl_hal.h"
#include "dxl_protocol.h"
#include "dxl_slave.h"
#include "h5_fault_log.h"
#include "main.h"
#include "socket.h"

#include "stm32h5xx_hal.h"

#include <limits.h>
#include <string.h>

#define SERVICE_DXL_PROCESS_BYTE_BUDGET 1024u
#define SERVICE_DXL_RESET_GUARD_US 2000u
#define SERVICE_PENDING_STATUS_DRAIN_ITERATIONS 8u
#define SERVICE_ASYNC_TX_PROGRESS_BUDGET 3u
#define SERVICE_ASYNC_TX_GUARD_US 5000u
#define SERVICE_PROCESS_BUDGET_US 250u

enum {
    SERVICE_PROFILE_STATE_IDLE = 0u,
    SERVICE_PROFILE_STATE_TX_PENDING = 1u,
    SERVICE_PROFILE_STATE_RECOVERY = 2u,
};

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
static cyclo_runtime_t     s_runtime;
static uint8_t             s_inited;

static wiznet_async_tx_w5300_t s_net_tx;
static service_sock_tx_t s_tx_owner;
static uint8_t s_tx_staging[DXL_TX_BUFFER_SIZE];
static uint8_t s_request_active;
static uint8_t s_socket_recovery_pending;
static uint32_t s_profile_max_process_us;
static uint32_t s_profile_budget_violations;

static uint8_t  s_rx_buf[DXL_RX_BUFFER_SIZE];
static uint16_t s_rx_len;
static uint16_t s_rx_pos;
static uint8_t  s_peer_ip[4];
static uint16_t s_peer_port;
static uint8_t  s_peer_valid;

static uint32_t network_send_timeout_cycles(void)
{
    return hat_send_timeout_cycles(getRTR(), getRCR(), SERVICE_ASYNC_TX_GUARD_US);
}

static void request_bootloader(void *user)
{
    (void)user;
    H5_FaultLog_CaptureIntentionalReset(1u);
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
    H5_FaultLog_CaptureIntentionalReset(2u);
    __DSB();
    __ISB();
    NVIC_SystemReset();
}

static bool apply_service_baud(uint8_t baud_index, void *user)
{
    (void)user;
    return s_hal.set_baudrate != NULL &&
           s_hal.set_baudrate(&s_hal,
                              cyclo_dxl_baudrate_from_index(baud_index,
                                                            1000000u));
}

static const cyclo_dxl_device_hooks_t s_cyclo_hooks = {
    .apply_baud = apply_service_baud,
    .request_reboot = request_reboot,
    .request_bootloader = request_bootloader,
};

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

static bool hal_init_cb(dxl_hal_t *hal, void *user_data)
{
    (void)user_data;
    hal->baudrate = 1000000u;
    return true;
}

static void hal_deinit_cb(dxl_hal_t *hal)
{
    (void)hal;
}

static bool hal_set_baudrate_cb(dxl_hal_t *hal, uint32_t baudrate)
{
    hal->baudrate = baudrate;
    return true;
}

static uint32_t hal_get_baudrate_cb(dxl_hal_t *hal)
{
    return hal->baudrate;
}

static void hal_set_direction_cb(dxl_hal_t *hal, dxl_dir_t dir)
{
    (void)hal;
    (void)dir;
}

static uint16_t hal_read_cb(dxl_hal_t *hal, uint8_t *buffer, uint16_t length)
{
    (void)hal;
    if (buffer == NULL || length == 0u || s_rx_pos >= s_rx_len) {
        return 0u;
    }

    uint16_t avail = (uint16_t)(s_rx_len - s_rx_pos);
    if (length > avail) {
        length = avail;
    }
    memcpy(buffer, &s_rx_buf[s_rx_pos], length);
    s_rx_pos = (uint16_t)(s_rx_pos + length);
    return length;
}

static bool hal_tx_start_copy_cb(dxl_hal_t *hal,
                                 const uint8_t *buffer,
                                 uint16_t length)
{
    (void)hal;
    if (!s_peer_valid || buffer == NULL || length == 0u) {
        return false;
    }

    return service_sock_tx_submit_udp(&s_tx_owner,
                                      buffer,
                                      length,
                                      s_peer_ip,
                                      s_peer_port,
                                      network_send_timeout_cycles());
}

static uint16_t hal_write_cb(dxl_hal_t *hal,
                             const uint8_t *buffer,
                             uint16_t length)
{
    return hal_tx_start_copy_cb(hal, buffer, length) ? length : 0u;
}

static bool hal_tx_busy_cb(dxl_hal_t *hal)
{
    (void)hal;
    return service_sock_tx_busy(&s_tx_owner);
}

static uint16_t hal_available_cb(dxl_hal_t *hal)
{
    (void)hal;
    return (s_rx_len > s_rx_pos) ? (uint16_t)(s_rx_len - s_rx_pos) : 0u;
}

static void hal_flush_rx_cb(dxl_hal_t *hal)
{
    (void)hal;
    s_rx_len = 0u;
    s_rx_pos = 0u;
}

static void hal_flush_tx_cb(dxl_hal_t *hal)
{
    (void)hal;
}

static uint32_t hal_get_time_us_cb(dxl_hal_t *hal)
{
    (void)hal;
    return HAL_GetTick() * 1000u;
}

static bool service_hal_init(dxl_hal_t *hal)
{
    if (hal == NULL) {
        return false;
    }

    dxl_hal_init_struct(hal);
    hal->init          = hal_init_cb;
    hal->deinit        = hal_deinit_cb;
    hal->set_baudrate  = hal_set_baudrate_cb;
    hal->get_baudrate  = hal_get_baudrate_cb;
    hal->set_direction = hal_set_direction_cb;
    hal->read          = hal_read_cb;
    hal->write         = hal_write_cb;
    hal->tx_start_copy = hal_tx_start_copy_cb;
    hal->tx_busy       = hal_tx_busy_cb;
    hal->tx_start_async = true;
    hal->available     = hal_available_cb;
    hal->flush_rx      = hal_flush_rx_cb;
    hal->flush_tx      = hal_flush_tx_cb;
    hal->get_time_us   = hal_get_time_us_cb;
    hal->delay_us      = NULL;      /* No main-loop blocking for Ethernet ACKs. */
    hal->baudrate      = 1000000u;
    return hal->init(hal, NULL);
}

static bool service_has_pending_dxl(void *user)
{
    (void)user;
    return hal_available_cb(&s_hal) != 0u ||
           dxl_slave_has_pending_status(&s_slave) ||
           dxl_slave_has_deferred_response(&s_slave);
}

static void service_drain_pending_status(void)
{
    cyclo_runtime_dxl_background_result_t result;
    (void)cyclo_runtime_process_dxl_background(&s_runtime, &result);
}

void ServiceSock_Init(void)
{
    cyclo_dxl_device_config_t device_config;
    cyclo_runtime_config_t runtime_config;

    s_inited = 0u;
    s_rx_len = 0u;
    s_rx_pos = 0u;
    s_peer_valid = 0u;
    s_request_active = 0u;
    s_socket_recovery_pending = 0u;
    s_profile_max_process_us = 0u;
    s_profile_budget_violations = 0u;

    wiznet_async_tx_w5300_init(&s_net_tx, (uint8_t)SERVICE_SOCK);
    service_sock_tx_init(&s_tx_owner,
                         &s_net_tx.core,
                         s_tx_staging,
                         sizeof(s_tx_staging));
    socket_set_bounded_rx_counter((uint8_t)SERVICE_SOCK, 1u);

    if (!service_hal_init(&s_hal)) {
        return;
    }
    if (!DXL_Bridge_Init(DXL_BRIDGE_SOURCE_ETHERNET, &s_slave, &s_hal, &s_ct,
                         reboot_cb, bootloader_entry_cb, &device_config)) {
        return;
    }
    device_config.process_byte_budget = SERVICE_DXL_PROCESS_BYTE_BUDGET;
    device_config.idle_drain_iterations =
        SERVICE_PENDING_STATUS_DRAIN_ITERATIONS;
    device_config.reset_guard_us = SERVICE_DXL_RESET_GUARD_US;
    device_config.hooks = &s_cyclo_hooks;
    if (!cyclo_dxl_device_init(&s_cyclo_device, &device_config)) {
        return;
    }
    if (!DXL_Bridge_RegisterWriteObserver(
            cyclo_dxl_device_notify_write_cb, &s_cyclo_device)) {
        return;
    }
    memset(&runtime_config, 0, sizeof(runtime_config));
    runtime_config.slave = &s_slave;
    runtime_config.has_pending_dxl = service_has_pending_dxl;
    runtime_config.idle_drain_iterations =
        SERVICE_PENDING_STATUS_DRAIN_ITERATIONS;
    if (!cyclo_runtime_init(&s_runtime, &runtime_config)) {
        return;
    }
    s_inited = 1u;
}

static uint8_t poll_response_tx(void)
{
    if (!service_sock_tx_busy(&s_tx_owner)) {
        return 1u;
    }

    service_sock_tx_poll_result_t result =
        service_sock_tx_poll(&s_tx_owner,
                             SERVICE_ASYNC_TX_PROGRESS_BUDGET);
    if (result == SERVICE_SOCK_TX_POLL_PENDING) {
        return 0u;
    }
    if (result == SERVICE_SOCK_TX_POLL_FAILED ||
        result == SERVICE_SOCK_TX_POLL_AMBIGUOUS) {
        wizsock_note_send_fail((uint8_t)SERVICE_SOCK);
        wizsock_note_dropped_reply((uint8_t)SERVICE_SOCK);
        s_socket_recovery_pending = 1u;
    }

    s_request_active = 0u;
    s_peer_valid = 0u;
    return 1u;
}

static void release_request_if_complete(void)
{
    if (s_request_active == 0u ||
        service_sock_tx_busy(&s_tx_owner) ||
        service_has_pending_dxl(NULL)) {
        return;
    }
    s_request_active = 0u;
    s_peer_valid = 0u;
}

static void service_sock_process_once(void)
{
    if (!poll_response_tx()) {
        return;
    }

    cyclo_dxl_device_process_pending(&s_cyclo_device);
    (void)cyclo_runtime_process_ready_side_effect(&s_runtime);

    if (s_request_active != 0u) {
        service_drain_pending_status();
        (void)poll_response_tx();
        release_request_if_complete();
        if (s_request_active != 0u || service_sock_tx_busy(&s_tx_owner)) {
            return;
        }
    }

    if (s_socket_recovery_pending != 0u) {
        s_socket_recovery_pending = 0u;
        (void)close((uint8_t)SERVICE_SOCK);
        return;
    }

    uint8_t sr = getSn_SR((uint8_t)SERVICE_SOCK);
    if (sr == SOCK_CLOSED) {
        (void)socket((uint8_t)SERVICE_SOCK, Sn_MR_UDP,
                     (uint16_t)SERVICE_PORT, SF_IO_NONBLOCK);
        return;
    }
    if (sr != SOCK_UDP) {
        (void)close((uint8_t)SERVICE_SOCK);
        return;
    }

    for (uint8_t n = 0u; n < (uint8_t)SERVICE_MAX_PKTS_PER_RUN; n++) {
        uint32_t avail = w5300_poll_rx_size((uint8_t)SERVICE_SOCK);
        if (avail == 0u) {
            if (hal_available_cb(&s_hal) != 0u ||
                cyclo_runtime_has_dxl_response_work(&s_runtime)) {
                service_drain_pending_status();
            }
            return;
        }
        if (avail > DXL_RX_BUFFER_SIZE) {
            avail = DXL_RX_BUFFER_SIZE;
        }

        uint8_t peer_ip[4] = {0};
        uint16_t peer_port = 0u;
        int32_t r = recvfrom((uint8_t)SERVICE_SOCK, s_rx_buf,
                             (uint16_t)avail, peer_ip, &peer_port);
        if (r <= 0) {
            wizsock_note_recv_fail((uint8_t)SERVICE_SOCK);
            return;
        }

        s_peer_ip[0] = peer_ip[0];
        s_peer_ip[1] = peer_ip[1];
        s_peer_ip[2] = peer_ip[2];
        s_peer_ip[3] = peer_ip[3];
        s_peer_port = peer_port;
        s_peer_valid = 1u;
        s_request_active = 1u;

        s_rx_len = (uint16_t)r;
        s_rx_pos = 0u;
        dxl_slave_reset_parser(&s_slave);
        (void)dxl_slave_process(&s_slave);
        service_drain_pending_status();
        cyclo_dxl_device_process_pending(&s_cyclo_device);
        (void)poll_response_tx();
        release_request_if_complete();
        return;
    }
}

void ServiceSock_Process(void)
{
    if (!s_inited) {
        return;
    }

#if K1_HAT_DETAILED_PROFILING
    uint32_t started_cycles = DWT->CYCCNT;
#endif
    service_sock_process_once();
#if K1_HAT_DETAILED_PROFILING
    uint32_t elapsed_cycles = DWT->CYCCNT - started_cycles;
    uint32_t elapsed_us = elapsed_cycles / HAT_CYCLES_PER_US;
    if (elapsed_us > s_profile_max_process_us) {
        s_profile_max_process_us = elapsed_us;
    }
    if (elapsed_us > SERVICE_PROCESS_BUDGET_US) {
        s_profile_budget_violations++;
    }
#endif
}

static void put_u32_le(uint8_t *data, uint16_t offset, uint32_t value)
{
    data[offset + 0u] = (uint8_t)(value & 0xFFu);
    data[offset + 1u] = (uint8_t)((value >> 8u) & 0xFFu);
    data[offset + 2u] = (uint8_t)((value >> 16u) & 0xFFu);
    data[offset + 3u] = (uint8_t)((value >> 24u) & 0xFFu);
}

uint8_t ServiceSock_ProfileRead(uint16_t address, uint8_t *data,
                                uint16_t length)
{
    if (data == NULL || length == 0u ||
        address < SERVICE_SOCK_PROFILE_BASE_ADDR ||
        (uint32_t)address + length >
            SERVICE_SOCK_PROFILE_BASE_ADDR + SERVICE_SOCK_PROFILE_SIZE) {
        return 0u;
    }

    uint8_t snapshot[SERVICE_SOCK_PROFILE_SIZE] = {0};
    snapshot[0] = SERVICE_SOCK_PROFILE_VERSION;
    snapshot[1] = service_sock_tx_busy(&s_tx_owner) ?
        SERVICE_PROFILE_STATE_TX_PENDING :
        (s_socket_recovery_pending != 0u ? SERVICE_PROFILE_STATE_RECOVERY :
                                           SERVICE_PROFILE_STATE_IDLE);
    snapshot[2] = (uint8_t)s_tx_owner.stats.last_error;
    put_u32_le(snapshot, 4u, s_tx_owner.stats.successful_send_count);
    put_u32_le(snapshot, 8u, s_tx_owner.stats.backpressure_count);
    put_u32_le(snapshot, 12u, s_tx_owner.stats.failed_send_count);
    put_u32_le(snapshot, 16u, s_tx_owner.stats.ambiguous_send_count);
    put_u32_le(snapshot, 20u, s_tx_owner.stats.rejected_submit_count);
    put_u32_le(snapshot, 24u, s_profile_max_process_us);
    put_u32_le(snapshot, 28u, s_profile_budget_violations);

    uint16_t offset = (uint16_t)(address - SERVICE_SOCK_PROFILE_BASE_ADDR);
    memcpy(data, &snapshot[offset], length);
    return 1u;
}

void ServiceSock_ProfileReset(void)
{
    service_sock_tx_reset_stats(&s_tx_owner);
    s_profile_max_process_us = 0u;
    s_profile_budget_violations = 0u;
}
