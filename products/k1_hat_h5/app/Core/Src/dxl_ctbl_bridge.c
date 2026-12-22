#include "dxl_ctbl_bridge.h"

#include "hub_settings.h"
#include "bridge_engine.h"
#include "cdc_dxl_bridge.h"
#include "usbd_cdc_if.h"
#include "h5_fault_log.h"
#include "persistent_fault_log_ct.h"
#include "retained_h562.h"
#include "service_sock.h"
#include "net_app.h"
#include "w5300_startup.h"

#include <string.h>
#ifdef H5_FMC_EXPERIMENT
#include "fmc_experiment.h"
#ifdef BRIDGE_TRACE_END
_Static_assert(FMC_EXPERIMENT_BASE >= BRIDGE_TRACE_END,
               "FMC report overlaps packet timing trace");
#endif
#ifdef FACTORY_DATA_CT_BASE
_Static_assert(FMC_EXPERIMENT_BASE >= FACTORY_DATA_CT_BASE + FACTORY_DATA_CT_SIZE,
               "FMC report overlaps factory data");
#endif
#endif

/* Factory Data occupies part of the original diagnostic window. Preserve its
 * fixed addresses and expose the displaced diagnostic bytes after the slots. */
#define H5_DIAG_TAIL_BASE (BRIDGE_DIAG_BASE + BRIDGE_DIAG_SIZE)
#define H5_DIAG_CT_END (H5_DIAG_TAIL_BASE + FACTORY_DATA_CT_SIZE)
_Static_assert(BRIDGE_DIAG_COMMAND + 8u <= FACTORY_DATA_CT_BASE &&
               FACTORY_DATA_CT_BASE + FACTORY_DATA_CT_SIZE <= H5_DIAG_TAIL_BASE,
               "check the H5 diagnostic window against Factory Data");

/* Per-byte access map fed to dxl_control_table_t. */
#if K1_HAT_DETAILED_PROFILING
_Static_assert(H5_DIAG_CT_END <= BRIDGE_TRACE_BASE, "diagnostics overlap timing trace");
#define H5_DXL_CT_VIEW_SIZE BRIDGE_TRACE_END
#else
#define H5_DXL_CT_VIEW_SIZE H5_DIAG_CT_END
#endif
static uint8_t s_factory_data[FACTORY_DATA_CT_SIZE];
static bool s_factory_initialized;
#define H5_DXL_CDC_RX_DIAG_BASE_ADDR 620u

#ifdef H5_FMC_EXPERIMENT
_Static_assert(FMC_EXPERIMENT_BASE >= H5_DIAG_CT_END, "FMC report overlaps bridge diagnostics");
#undef H5_DXL_CT_VIEW_SIZE
#define H5_DXL_CT_VIEW_SIZE FMC_EXPERIMENT_END
#endif
_Static_assert(W5300_STARTUP_CT_BASE + W5300_STARTUP_CT_SIZE <= BRIDGE_DIAG_BASE,
               "startup diagnostics overlap bridge diagnostics");
static uint8_t s_ct_data[H5_DXL_CT_VIEW_SIZE];
static uint8_t s_access_map[H5_DXL_CT_VIEW_SIZE];

#define H5_DXL_WRITE_OBSERVER_COUNT 2u
typedef struct {
    dxl_bridge_write_observer_t callback;
    void *user_data;
} h5_dxl_write_observer_t;
static h5_dxl_write_observer_t
    s_write_observers[H5_DXL_WRITE_OBSERVER_COUNT];

bool DXL_Bridge_RegisterWriteObserver(dxl_bridge_write_observer_t callback,
                                      void *user_data)
{
    if (callback == NULL) {
        return false;
    }
    for (uint8_t i = 0u; i < H5_DXL_WRITE_OBSERVER_COUNT; i++) {
        if (s_write_observers[i].callback == callback &&
            s_write_observers[i].user_data == user_data) {
            return true;
        }
        if (s_write_observers[i].callback == NULL) {
            s_write_observers[i].callback = callback;
            s_write_observers[i].user_data = user_data;
            return true;
        }
    }
    return false;
}

static void DXL_Bridge_NotifyRuntimeWrite(uint16_t address, uint16_t length)
{
    for (uint8_t i = 0u; i < H5_DXL_WRITE_OBSERVER_COUNT; i++) {
        if (s_write_observers[i].callback != NULL) {
            s_write_observers[i].callback(address, length,
                                          s_write_observers[i].user_data);
        }
    }
}

static void DXL_Bridge_NotifyRuntimeWriteCb(uint16_t address, uint16_t length,
                                    void *user_data)
{
    (void)user_data;
    DXL_Bridge_NotifyRuntimeWrite(address, length);
}

#define H5_PROFILE_END (BRIDGE_PROFILE_BASE_ADDR + BRIDGE_PROFILE_SIZE)
#define H5_STATUS_END (W5300_STARTUP_CT_BASE + W5300_STARTUP_CT_SIZE)
_Static_assert(HUB_SETTINGS_SIZE == BRIDGE_BAUD_STATUS_BASE &&
               BRIDGE_BAUD_STATUS_BASE + 8u == K1_VCP_ROUTE_BASE_ADDR &&
               K1_VCP_ROUTE_BASE_ADDR + K1_VCP_ROUTE_STATUS_SIZE == BRIDGE_PROFILE_BASE_ADDR &&
               H5_PROFILE_END <= H5_DXL_CDC_RX_DIAG_BASE_ADDR &&
               H5_DXL_CDC_RX_DIAG_BASE_ADDR + CDC_CONTROL_RX_DIAG_SIZE == H5_FAULT_LOG_CT_BASE &&
               H5_FAULT_LOG_CT_BASE + H5_FAULT_LOG_CT_SIZE == BRIDGE_STATUS_BASE &&
               BRIDGE_STATUS_BASE + BRIDGE_STATUS_SIZE == SERVICE_SOCK_PROFILE_BASE_ADDR &&
               SERVICE_SOCK_PROFILE_BASE_ADDR + SERVICE_SOCK_PROFILE_SIZE == W5300_STARTUP_CT_BASE,
               "the H5 status view must be contiguous");

static void build_access_map(void)
{
    memset(s_access_map, 0, sizeof(s_access_map));
    for (uint16_t i = 0; i < HUB_SETTINGS_SIZE; ++i) {
        s_access_map[i] = i < HUB_ID ? DXL_ACCESS_R : DXL_ACCESS_RW;
        if (hub_settings_persistent(i)) s_access_map[i] |= DXL_ACCESS_EEPROM;
    }
    memset(s_access_map + HUB_SETTINGS_SIZE, DXL_ACCESS_R, H5_STATUS_END - HUB_SETTINGS_SIZE);
    s_access_map[K1_VCP_ROUTE_REQUESTED_ADDR] = DXL_ACCESS_RW;
    s_access_map[BRIDGE_PROFILE_RESET_ADDR] = DXL_ACCESS_RW;
    memset(s_access_map + H5_FAULT_LOG_CT_BASE + PERSISTENT_FAULT_LOG_CT_QUERY_SEQUENCE,
           DXL_ACCESS_RW, 4u);
    memset(s_access_map + H5_FAULT_LOG_CT_BASE + PERSISTENT_FAULT_LOG_CT_CLEAR_COMMAND,
           DXL_ACCESS_RW, 4u);
    memset(s_access_map + BRIDGE_DIAG_BASE, DXL_ACCESS_R, H5_DIAG_CT_END - BRIDGE_DIAG_BASE);
    memset(s_access_map + BRIDGE_DIAG_COMMAND, DXL_ACCESS_RW, 8u);
#if K1_HAT_DETAILED_PROFILING
    memset(s_access_map + BRIDGE_TRACE_BASE, DXL_ACCESS_R, BRIDGE_TRACE_END - BRIDGE_TRACE_BASE);
    memset(s_access_map + BRIDGE_TRACE_COMMAND, DXL_ACCESS_RW, BRIDGE_TRACE_COMMAND_SIZE);
#endif
#ifdef H5_FMC_EXPERIMENT
    memset(s_access_map + FMC_EXPERIMENT_BASE, DXL_ACCESS_R, FMC_EXPERIMENT_SIZE);
#endif
}

static uint16_t clip_length(uint16_t address, uint16_t length, uint16_t end)
{
    const uint16_t available = end - address;
    return length < available ? length : available;
}

/* Split at each boundary so a bulk read always agrees with short reads. */
static uint16_t read_diag_chunk(uint16_t address, uint8_t *data, uint16_t length)
{
    if (address < BRIDGE_DIAG_BASE || address >= H5_DIAG_CT_END) return 0u;
    const uint16_t factory_end = FACTORY_DATA_CT_BASE + FACTORY_DATA_CT_SIZE;
    uint16_t end;
    uint16_t source = address;
    if (address < FACTORY_DATA_CT_BASE) {
        end = FACTORY_DATA_CT_BASE;
    } else if (address < factory_end) {
        length = clip_length(address, length, factory_end);
        memcpy(data, s_factory_data + (address - FACTORY_DATA_CT_BASE), length);
        return length;
    } else if (address < H5_DIAG_TAIL_BASE) {
        end = H5_DIAG_TAIL_BASE;
    } else {
        source = (uint16_t)(FACTORY_DATA_CT_BASE + address - H5_DIAG_TAIL_BASE);
        end = H5_DIAG_CT_END;
    }
    length = clip_length(address, length, end);
    return bridge_diagnostics_read(source, data, length) ? length : 0u;
}

/* Return at most the bytes owned by one status provider. */
static uint16_t read_status_chunk(uint16_t address, uint8_t *data, uint16_t length)
{
    if (address < K1_VCP_ROUTE_BASE_ADDR) {
        length = clip_length(address, length, K1_VCP_ROUTE_BASE_ADDR);
        return bridge_status_read(address, data, length) ? length : 0u;
    }
    if (address < BRIDGE_PROFILE_BASE_ADDR) {
        length = clip_length(address, length, BRIDGE_PROFILE_BASE_ADDR);
        return CDC_Dxl_ReadRouteStatus(address, data, length) ? length : 0u;
    }
    if (address < H5_PROFILE_END) {
        length = clip_length(address, length, H5_PROFILE_END);
        return bridge_engine_profile_read(address, data, length) ? length : 0u;
    }
    if (address < H5_DXL_CDC_RX_DIAG_BASE_ADDR) {
        length = clip_length(address, length, H5_DXL_CDC_RX_DIAG_BASE_ADDR);
        memset(data, 0, length);
        return length;
    }
    if (address < H5_FAULT_LOG_CT_BASE) {
        uint8_t diag[CDC_CONTROL_RX_DIAG_SIZE];
        length = clip_length(address, length, H5_FAULT_LOG_CT_BASE);
        CDC_GetControlRxDiagnostics(diag);
        memcpy(data, diag + (address - H5_DXL_CDC_RX_DIAG_BASE_ADDR), length);
        return length;
    }
    if (address < BRIDGE_STATUS_BASE) {
        length = clip_length(address, length, BRIDGE_STATUS_BASE);
        return H5_FaultLog_Read(address, data, length) ? length : 0u;
    }
    if (address < SERVICE_SOCK_PROFILE_BASE_ADDR) {
        length = clip_length(address, length, SERVICE_SOCK_PROFILE_BASE_ADDR);
        return bridge_status_read(address, data, length) ? length : 0u;
    }
    if (address < W5300_STARTUP_CT_BASE) {
        length = clip_length(address, length, W5300_STARTUP_CT_BASE);
        return ServiceSock_ProfileRead(address, data, length) ? length : 0u;
    }
    if (address < H5_STATUS_END) {
        length = clip_length(address, length, H5_STATUS_END);
        return net_app_startup_read(address, data, length) ? length : 0u;
    }
    /* The library can request spans crossing the unmapped gap. */
    length = clip_length(address, length, BRIDGE_DIAG_BASE);
    memset(data, 0, length);
    return length;
}

static uint16_t read_chunk(uint16_t address, uint8_t *data, uint16_t length)
{
    if (address < BRIDGE_DIAG_BASE) return read_status_chunk(address, data, length);
    if (address < H5_DIAG_CT_END) return read_diag_chunk(address, data, length);
#ifdef H5_FMC_EXPERIMENT
    if (address >= FMC_EXPERIMENT_BASE) {
        return H5_FmcExperiment_Read(address, data, length) ? length : 0u;
    }
#endif
#if K1_HAT_DETAILED_PROFILING
    if (address >= BRIDGE_TRACE_BASE) {
        return bridge_timing_trace_read(address, data, length) ? length : 0u;
    }
    length = clip_length(address, length, BRIDGE_TRACE_BASE);
#elif defined(H5_FMC_EXPERIMENT)
    length = clip_length(address, length, FMC_EXPERIMENT_BASE);
#endif
    memset(data, 0, length);
    return length;
}

static int16_t bridge_read_cb(uint16_t address, uint8_t *data,
                              uint16_t length, void *user_data)
{
    (void)user_data;
    if (data == NULL || length == 0u) return 0;
    if ((uint32_t)address + length > H5_DXL_CT_VIEW_SIZE) return -1;

    uint16_t pos = 0u;
    /* The live settings are contiguous, including reads that continue into status. */
    if (address < HUB_SETTINGS_SIZE) {
        pos = clip_length(address, length, HUB_SETTINGS_SIZE);
        if (pos <= 2u) {
            data[0] = hub_settings[address];
            if (pos == 2u) data[1] = hub_settings[address + 1u];
        } else {
            memcpy(data, hub_settings + address, pos);
        }
    }
    while (pos < length) {
        uint16_t n = read_chunk((uint16_t)(address + pos), data + pos, (uint16_t)(length - pos));
        if (n == 0u) return -1;
        pos = (uint16_t)(pos + n);
    }
    return (int16_t)length;
}

/* Validate and persist the complete request before applying bridge changes. */
static int16_t bridge_write_cb(uint16_t address, const uint8_t *data,
                               uint16_t length, void *user_data)
{
    dxl_bridge_source_t source =
        (dxl_bridge_source_t)(uintptr_t)user_data;
    if (data == NULL || length == 0u) {
        return 0;
    }
    if ((uint32_t)address + (uint32_t)length > (uint32_t)H5_DXL_CT_VIEW_SIZE) {
        return -1;
    }

    if (address == BRIDGE_PROFILE_RESET_ADDR && length == 1u) {
        if (data[0] != 0u) {
            bridge_engine_profile_reset();
            ServiceSock_ProfileReset();
        }
        s_ct_data[address] = 0u;
        return (int16_t)length;
    }


    if (address == K1_VCP_ROUTE_REQUESTED_ADDR && length == 1u) {
        if (source != DXL_BRIDGE_SOURCE_VCP) {
            return -1;
        }
        return CDC_Dxl_RequestRoute(data[0]) ? (int16_t)length : -1;
    }


#if K1_HAT_DETAILED_PROFILING
    if (address >= BRIDGE_TRACE_BASE) {
        return bridge_engine_timing_trace_write(address, data, length) ? (int16_t)length : -1;
    }
#endif
    if (address >= BRIDGE_DIAG_BASE) {
        return bridge_diagnostics_write(address, data, length) ? (int16_t)length : -1;
    }
    if (address >= BRIDGE_STATUS_BASE) {
        return -1;
    }

    if (address >= H5_FAULT_LOG_CT_BASE) {
        return H5_FaultLog_Write(address, data, length) ?
            (int16_t)length : -1;
    }

    if (!hub_settings_write(address, data, length)) {
        return -1;
    }
    memcpy(&s_ct_data[address], &hub_settings[address], length);
    bridge_engine_request_baud_apply_for_ctbl_write(address, length);
    return (int16_t)length;
}

static uint8_t DXL_Bridge_PrepareReset(dxl_slave_t *slave, uint8_t option)
{
    (void)slave;
    if (option != DXL_RESET_ALL && option != DXL_RESET_EXCEPT_ID &&
        option != DXL_RESET_EXCEPT_ID_BAUD) return DXL_ERR_DATA_RANGE;
    return hub_settings_prepare_reset(option != DXL_RESET_ALL,
                                      option == DXL_RESET_EXCEPT_ID_BAUD)
               ? DXL_ERR_NONE : DXL_ERR_RESULT_FAIL;
}

static void DXL_Bridge_ApplyReset(dxl_slave_t *slave, uint8_t option)
{
    (void)slave;
    (void)option;
    hub_settings_apply_reset();
    memcpy(s_ct_data, hub_settings, HUB_SETTINGS_SIZE);
    bridge_engine_request_baud_apply_for_ctbl_write(HUB_CHANNEL_BAUD, HUB_CHANNELS);
    DXL_Bridge_NotifyRuntimeWrite(HUB_ID, 3u);
}

static void fast_write_notify_cb(dxl_slave_t *slave,
                                 uint16_t address,
                                 uint16_t length,
                                 void *user_data)
{
    (void)slave;
    (void)user_data;
    DXL_Bridge_NotifyRuntimeWrite(address, length);
}

bool DXL_Bridge_Init(dxl_bridge_source_t source, dxl_slave_t *slave,
                     dxl_hal_t *hal, dxl_control_table_t *ct,
                     dxl_reboot_cb_t reboot, dxl_bootloader_entry_cb_t enter_loader,
                     cyclo_dxl_device_config_t *device)
{
    if (ct == NULL || device == NULL) {
        return false;
    }
    if (!s_factory_initialized) {
        retained_h562_factory_snapshot(MODEL_NUM, s_factory_data);
        s_factory_initialized = true;
    }
    build_access_map();

    /* The library clears its backing store. Keep EEPROM-loaded settings in
     * the live table and seed only the fixed prefix after initialization. */
    if (!dxl_ct_init(ct, s_ct_data, (uint16_t)H5_DXL_CT_VIEW_SIZE)) {
        return false;
    }
    memcpy(s_ct_data, hub_settings, HUB_SETTINGS_SIZE);

    dxl_ct_set_access_map(ct, s_access_map);
    dxl_ct_set_read_callback(ct, bridge_read_cb, NULL);
    dxl_ct_set_write_callback(ct, bridge_write_cb,
                              (void *)(uintptr_t)source);
    dxl_ct_set_notify_callback(ct, DXL_Bridge_NotifyRuntimeWriteCb, NULL);

    const cyclo_dxl_slave_setup_config_t setup = {
        .slave = slave, .hal = hal, .ct = ct,
        .id = hub_settings[HUB_ID],
        .model_number = MODEL_NUM, .firmware_version = FW_VER,
        .status_return_level = DXL_STATUS_RETURN_ALL,
        .return_delay_us = (uint16_t)hub_settings[HUB_RETURN_DELAY] * 2u,
        .reboot_cb = reboot, .bootloader_entry_cb = enter_loader,
        .reset_prepare_cb = DXL_Bridge_PrepareReset,
        .reset_cb = DXL_Bridge_ApplyReset,
        .fast_write_notify_cb = fast_write_notify_cb,
    };
    if (!cyclo_dxl_device_setup_slave(&setup)) return false;
    cyclo_dxl_device_config_init(device, slave, hal, ct, hub_settings,
                                 HUB_SETTINGS_SIZE, HUB_ID, HUB_BAUD,
                                 HUB_RETURN_DELAY, CYCLO_DXL_DEVICE_UNUSED_ADDR);
    device->persistence_mode = CYCLO_DXL_PERSISTENCE_EXTERNAL;
    return true;
}
