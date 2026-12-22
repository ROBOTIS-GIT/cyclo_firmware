#include "h5_fault_log.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "bridge_engine.h"
#include "cdc_dxl_bridge.h"
#include "hub_settings.h"
#include "dcache.h"
#include "flash.h"
#include "persistent_fault_log.h"
#include "persistent_fault_log_ct.h"
#include "persistent_fault_log_events.h"
#include "persistent_fault_log_recovery.h"
#include "stm32h5xx_hal.h"
#include "stm32h5xx_ll_rcc.h"

#define H5_FAULT_LOG_BASE 0x080DA000u
#define H5_FAULT_LOG_SIZE (24u * 1024u)
#define H5_FAULT_LOG_PAGE_SIZE (8u * 1024u)
#define H5_BRIDGE_RECOVERY_QUIET_MS 5000u

static persistent_fault_log_t s_log;
static uint32_t s_flash_words[4] __attribute__((aligned(32)));
static FLASH_EraseInitTypeDef s_flash_erase;
static volatile uint8_t s_flash_async_state;
static uint8_t s_flash_async_kind;
static uintptr_t s_flash_erase_address;
static persistent_fault_log_read_guard_t s_read_guard = {
  .base = H5_FAULT_LOG_BASE, .size = H5_FAULT_LOG_SIZE,
};
extern uint8_t __fault_sram_start[], __fault_sram_end[];
static persistent_fault_log_crash_capsule_t s_crash_capsule
    __attribute__((section(".noinit.h5_fault_log"), aligned(8)));
static uint8_t s_ct[H5_FAULT_LOG_CT_SIZE];
static uint32_t s_query_sequence;
static uint32_t s_selected_newest_sequence;
static uint32_t s_boot_reset_flags;
static uint32_t s_port_logged_reasons[BRIDGE_NUM_CHANNELS];
static uint32_t s_port_occurrences[BRIDGE_NUM_CHANNELS];
static uint32_t s_port_progress[BRIDGE_NUM_CHANNELS][3];
static uint8_t s_port_recovery_logged[BRIDGE_NUM_CHANNELS];
void H5_FaultLog_CaptureResetFlags(uint32_t flags) { s_boot_reset_flags = flags; }
static uint32_t s_last_vcp_reject_count;
static uint8_t s_initialized;

static void put_u16(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8u);
}

static void put_u32(uint8_t *data, uint32_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8u);
  data[2] = (uint8_t)(value >> 16u);
  data[3] = (uint8_t)(value >> 24u);
}

static uint32_t get_u32(const uint8_t *data)
{
  return (uint32_t)data[0] | ((uint32_t)data[1] << 8u) |
         ((uint32_t)data[2] << 16u) | ((uint32_t)data[3] << 24u);
}

static bool range_valid(uintptr_t address, uint32_t length)
{
  const uintptr_t end = address + length;
  return length != 0u && address >= H5_FAULT_LOG_BASE && address <= end &&
         end <= H5_FAULT_LOG_BASE + H5_FAULT_LOG_SIZE;
}

static bool flash_read(uintptr_t address, void *data, uint32_t length, void *user)
{
  (void)user;
  if (data == NULL || !range_valid(address, length) ||
      !persistent_fault_log_read_begin(&s_read_guard, address, length)) {
    return false;
  }
  __DSB();
  memcpy(data, (const void *)address, length);
  __DSB();
  return persistent_fault_log_read_end(&s_read_guard);
}

bool H5_FaultLog_HandleEccNmi(uint32_t rcc_cifr, uint32_t ecc)
{
  if ((rcc_cifr & RCC_CIFR_HSECSSF) != 0u || (ecc & FLASH_ECCR_ECCD) == 0u ||
      (ecc & (FLASH_ECCR_OBK_ECC | FLASH_ECCR_DATA_ECC | FLASH_ECCR_SYSF_ECC |
              FLASH_ECCR_OTP_ECC)) != 0u) return false;
  const uintptr_t address = FLASH_BASE +
    ((ecc & FLASH_ECCR_BK_ECC) != 0u ? 512u * 1024u : 0u) +
    ((uintptr_t)(ecc & FLASH_ECCR_ADDR_ECC) << 4u);
  if (!persistent_fault_log_read_ecc(&s_read_guard, address)) return false;
  SET_BIT(FLASH->ECCDETR, FLASH_ECCR_ECCD);
  __DSB();
  return true;
}

static bool flash_program(uintptr_t address, const void *data,
                          uint32_t length, void *user)
{
  (void)user;
  if (data == NULL || length != sizeof(s_flash_words) ||
      (address & 15u) != 0u || !range_valid(address, length)) {
    return false;
  }
  if (s_flash_async_state != 0u ||
      FLASH_TryAcquire(FLASH_OWNER_FAULT_LOG) == 0u) {
    return false;
  }
  memcpy(s_flash_words, data, sizeof(s_flash_words));
  DYNAMIXEL_HUB_DCache_OpRangeOrReset(LL_DCACHE_COMMAND_CLEAN_BY_ADDR,
                                      s_flash_words, sizeof(s_flash_words));
  if (HAL_FLASH_Unlock() != HAL_OK) {
    FLASH_Release(FLASH_OWNER_FAULT_LOG);
    return false;
  }
  FLASH_FLAG_CLEAR();
  s_flash_async_kind = 1u;
  if (!persistent_fault_log_read_allowed(&s_read_guard, address, length)) {
    s_flash_async_state = 3u;
    return true;
  }
  s_flash_async_state = 1u;
  if (HAL_FLASH_Program_IT(FLASH_TYPEPROGRAM_QUADWORD, (uint32_t)address,
                           (uint32_t)(uintptr_t)s_flash_words) != HAL_OK) {
    s_flash_async_state = 0u;
    s_flash_async_kind = 0u;
    (void)HAL_FLASH_Lock();
    FLASH_Release(FLASH_OWNER_FAULT_LOG);
    return false;
  }
  return true;
}

static bool flash_erase(uintptr_t address, uint32_t length, void *user)
{
  const uint32_t linear_sector =
      (uint32_t)((address - FLASH_BASE) / H5_FAULT_LOG_PAGE_SIZE);
  (void)user;
  if (length != H5_FAULT_LOG_PAGE_SIZE ||
      (address & (H5_FAULT_LOG_PAGE_SIZE - 1u)) != 0u ||
      !range_valid(address, length)) {
    return false;
  }
  if (s_flash_async_state != 0u ||
      FLASH_TryAcquire(FLASH_OWNER_FAULT_LOG) == 0u) {
    return false;
  }
  if (HAL_FLASH_Unlock() != HAL_OK) {
    FLASH_Release(FLASH_OWNER_FAULT_LOG);
    return false;
  }
  memset(&s_flash_erase, 0, sizeof(s_flash_erase));
  s_flash_erase.TypeErase = FLASH_TYPEERASE_SECTORS;
  s_flash_erase.Banks = linear_sector < 64u ? FLASH_BANK_1 : FLASH_BANK_2;
  s_flash_erase.Sector = linear_sector % 64u;
  s_flash_erase.NbSectors = 1u;
  FLASH_FLAG_CLEAR();
  s_flash_async_kind = 2u;
  s_flash_erase_address = address;
  s_flash_async_state = 1u;
  if (HAL_FLASHEx_Erase_IT(&s_flash_erase) != HAL_OK) {
    s_flash_async_state = 0u;
    s_flash_async_kind = 0u;
    (void)HAL_FLASH_Lock();
    FLASH_Release(FLASH_OWNER_FAULT_LOG);
    return false;
  }
  return true;
}

static persistent_fault_log_flash_status_t flash_status(void *user)
{
  persistent_fault_log_flash_status_t result;
  (void)user;

  if (s_flash_async_state == 1u) {
    return PERSISTENT_FAULT_LOG_FLASH_BUSY;
  }
  result = s_flash_async_state == 2u ?
               PERSISTENT_FAULT_LOG_FLASH_COMPLETE :
               PERSISTENT_FAULT_LOG_FLASH_ERROR;
  if (s_flash_async_kind == 2u && result == PERSISTENT_FAULT_LOG_FLASH_COMPLETE)
    persistent_fault_log_read_erased(&s_read_guard, s_flash_erase_address,
                                     H5_FAULT_LOG_PAGE_SIZE);
  (void)HAL_FLASH_Lock();
  FLASH_Release(FLASH_OWNER_FAULT_LOG);
  s_flash_async_state = 0u;
  s_flash_async_kind = 0u;
  return result;
}

static void flash_invalidate(uintptr_t address, uint32_t length, void *user)
{
  (void)user;
  DYNAMIXEL_HUB_DCache_OpRangeOrReset(LL_DCACHE_COMMAND_INVALIDATE_BY_ADDR,
                                      (const void *)address, length);
  if (LL_ICACHE_IsEnabled() != 0u) {
    LL_ICACHE_Invalidate();
  }
}

static bool transport_idle(void *user)
{
  (void)user;
  return bridge_engine_flash_idle() != 0u;
}

static void enqueue(uint8_t severity, uint8_t source, uint16_t code,
                    uint32_t now_ms, uint32_t detail0, uint32_t detail1)
{
  persistent_fault_log_event_t event;
  if (s_initialized == 0u) {
    return;
  }
  memset(&event, 0, sizeof(event));
  event.severity = severity;
  event.source = source;
  event.uptime_ms = now_ms;
  event.firmware_version = FW_VER;
  event.event_code = code;
  event.detail[0] = detail0;
  event.detail[1] = detail1;
  (void)persistent_fault_log_enqueue(&s_log, &event);
}

/* At most two initial records, one per new reason bit and one observed
 * recovery per port per boot. Queue failure is exposed by the journal dropped
 * count; never retry every loop or overwrite the RAM first-failure evidence. */
static void port_event(uint16_t code, const bridge_diag_snapshot_t *first,
                       uint32_t now_ms, const uint32_t details[7])
{
  persistent_fault_log_event_t event = {0};
  event.severity = code == PERSISTENT_FAULT_EVENT_BRIDGE_PORT_PROGRESS ?
      PERSISTENT_FAULT_LOG_SEVERITY_INFO : PERSISTENT_FAULT_LOG_SEVERITY_WARNING;
  event.source = PERSISTENT_FAULT_LOG_SOURCE_BRIDGE;
  event.uptime_ms = now_ms;
  event.firmware_version = FW_VER;
  event.event_code = code;
  memcpy(event.detail, details, sizeof(event.detail));
  event.detail[0] = first->word[0];
  (void)persistent_fault_log_enqueue(&s_log, &event);
}

static void track_bridge_fault(uint32_t now_ms)
{
  for (uint8_t i = 0; i < BRIDGE_NUM_CHANNELS; ++i) {
    const bridge_diag_snapshot_t *first = bridge_diagnostics_first(i);
    const bridge_diag_progress_t *d = bridge_diagnostics_progress(i);
    const uint32_t *w = first->word;
    if (w[0] == 0u) { continue; }
    uint32_t identity = i | (w[5] << 8) | (w[3] << 24);
    if (s_port_logged_reasons[i] == 0u) {
      uint32_t core[7] = {0, identity, w[12], w[19], w[15], w[9], w[8]};
      uint32_t stages[7] = {0, identity, w[32], w[35], w[41], w[45], w[50]};
      port_event(PERSISTENT_FAULT_EVENT_BRIDGE_PORT_FIRST, first, w[2], core);
      port_event(PERSISTENT_FAULT_EVENT_BRIDGE_PORT_STAGES, first, w[2], stages);
    } else if ((d->reasons & ~s_port_logged_reasons[i]) != 0u) {
      uint32_t change[7] = {0, identity, d->reasons, d->occurrences,
                            d->last_fault_ms, 0, 0};
      port_event(PERSISTENT_FAULT_EVENT_BRIDGE_PORT_CHANGE, first, now_ms, change);
    }
    s_port_logged_reasons[i] = d->reasons;
    if (d->occurrences != s_port_occurrences[i]) {
      s_port_occurrences[i] = d->occurrences;
      s_port_progress[i][0] = d->stage[BD_UART_TC].count;
      s_port_progress[i][1] = d->stage[BD_RX].bytes;
      s_port_progress[i][2] = d->stage[BD_NET_DONE].count;
    } else if (!s_port_recovery_logged[i] &&
        (uint32_t)(now_ms - d->last_fault_ms) >= H5_BRIDGE_RECOVERY_QUIET_MS &&
        d->stage[BD_UART_TC].count != s_port_progress[i][0] &&
        d->stage[BD_RX].bytes != s_port_progress[i][1] &&
        d->stage[BD_NET_DONE].count != s_port_progress[i][2]) {
      uint32_t progress[7] = {0, identity, d->occurrences, d->reasons,
          d->stage[BD_UART_TC].count, d->stage[BD_RX].bytes,
          d->stage[BD_NET_DONE].count};
      port_event(PERSISTENT_FAULT_EVENT_BRIDGE_PORT_PROGRESS, first, now_ms, progress);
      s_port_recovery_logged[i] = 1u;
    }
  }
}

static void track_vcp_route_invariant(uint32_t now_ms)
{
  uint8_t state;
  uint8_t error;
  uint32_t rejects;

  CDC_Dxl_GetRouteDiagnostics(&state, &error, &rejects);
  if (rejects != s_last_vcp_reject_count &&
      state == K1_VCP_ROUTE_STATE_ERROR &&
      error == K1_VCP_ROUTE_ERROR_BACKEND) {
    enqueue(PERSISTENT_FAULT_LOG_SEVERITY_ERROR,
            PERSISTENT_FAULT_LOG_SOURCE_USB,
            PERSISTENT_FAULT_EVENT_VCP_ROUTE_INVARIANT,
            now_ms, error, rejects);
  }
  s_last_vcp_reject_count = rejects;
}

static void refresh_ct(void)
{
  persistent_fault_log_status_t status;
  persistent_fault_log_record_t record;
  uint32_t query;
  bool found;

  persistent_fault_log_get_status(&s_log, &status);
  s_ct[PERSISTENT_FAULT_LOG_CT_FORMAT_VERSION] =
      PERSISTENT_FAULT_LOG_FORMAT_VERSION;
  s_ct[PERSISTENT_FAULT_LOG_CT_STATE] = status.state;
  put_u16(&s_ct[PERSISTENT_FAULT_LOG_CT_RECORD_COUNT], status.record_count);
  put_u16(&s_ct[PERSISTENT_FAULT_LOG_CT_RECORD_CAPACITY],
          status.record_capacity);
  s_ct[PERSISTENT_FAULT_LOG_CT_QUEUE_DEPTH] = status.queue_depth;
  s_ct[PERSISTENT_FAULT_LOG_CT_QUEUE_CAPACITY] = status.queue_capacity;
  put_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_OLDEST_SEQUENCE],
          status.oldest_sequence);
  put_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_NEWEST_SEQUENCE],
          status.newest_sequence);
  put_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_BOOT_ID], status.boot_id);
  put_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_DROPPED_COUNT],
          status.dropped_event_count);
  put_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_CORRUPTION_COUNT],
          status.corruption_count);
  put_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_FLASH_ERROR_COUNT],
          status.flash_error_count);
  put_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_DEFERRED_ERASE_COUNT],
          status.deferred_erase_count);
  s_ct[PERSISTENT_FAULT_LOG_CT_LAST_ERROR] = status.last_error;

  query = get_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_QUERY_SEQUENCE]);
  if (s_ct[PERSISTENT_FAULT_LOG_CT_QUERY_STATUS] ==
          PERSISTENT_FAULT_LOG_QUERY_BUSY ||
      query != s_query_sequence ||
      (query == 0u && status.newest_sequence != s_selected_newest_sequence)) {
    memset(&record, 0, sizeof(record));
    found = persistent_fault_log_query(&s_log, query, &record);
    if (found) {
      memcpy(&s_ct[PERSISTENT_FAULT_LOG_CT_SELECTED_RECORD], &record,
             sizeof(record));
    } else {
      memset(&s_ct[PERSISTENT_FAULT_LOG_CT_SELECTED_RECORD], 0,
             PERSISTENT_FAULT_LOG_RECORD_SIZE);
    }
    s_ct[PERSISTENT_FAULT_LOG_CT_QUERY_STATUS] =
        found ? PERSISTENT_FAULT_LOG_QUERY_FOUND :
                PERSISTENT_FAULT_LOG_QUERY_NOT_FOUND;
    s_query_sequence = query;
    s_selected_newest_sequence = status.newest_sequence;
  }
}

void H5_FaultLog_Init(void)
{
  persistent_fault_log_config_t config;
  persistent_fault_log_event_t boot;
  const uint32_t reset_flags = s_boot_reset_flags;

  memset(&config, 0, sizeof(config));
  memset(s_ct, 0, sizeof(s_ct));
  config.area_base = H5_FAULT_LOG_BASE;
  config.page_size = H5_FAULT_LOG_PAGE_SIZE;
  config.page_count = PERSISTENT_FAULT_LOG_PAGE_COUNT;
  config.program_unit = 16u;
  config.firmware_version = FW_VER;
  config.read = flash_read;
  config.program = flash_program;
  config.erase = flash_erase;
  config.flash_status = flash_status;
  config.can_program = transport_idle;
  config.can_erase = transport_idle;
  config.invalidate = flash_invalidate;
  HAL_NVIC_SetPriority(FLASH_IRQn, 15u, 0u);
  HAL_NVIC_EnableIRQ(FLASH_IRQn);
  if (!persistent_fault_log_init(&s_log, &config)) {
    return;
  }
  s_initialized = 1u;
  bridge_diagnostics_set_boot_id(s_log.boot_id);
  (void)persistent_fault_log_recover_crash(&s_log, &s_crash_capsule);
  memset(&boot, 0, sizeof(boot));
  boot.severity = PERSISTENT_FAULT_LOG_SEVERITY_INFO;
  boot.source = PERSISTENT_FAULT_LOG_SOURCE_SYSTEM;
  boot.firmware_version = FW_VER;
  boot.event_code = PERSISTENT_FAULT_EVENT_BOOT;
  boot.detail[0] = reset_flags;
  (void)persistent_fault_log_enqueue(&s_log, &boot);
  if ((reset_flags & RCC_RSR_IWDGRSTF) != 0u) {
    enqueue(PERSISTENT_FAULT_LOG_SEVERITY_ERROR,
            PERSISTENT_FAULT_LOG_SOURCE_SYSTEM,
            PERSISTENT_FAULT_EVENT_WATCHDOG_RESET, 0u,
            reset_flags, 4000u);
  }
  LL_RCC_ClearResetFlags();
  refresh_ct();
}

void HAL_FLASH_EndOfOperationCallback(uint32_t return_value)
{
  (void)return_value;
  if (s_flash_async_kind != 0u) {
    s_flash_async_state = 2u;
  }
}

void HAL_FLASH_OperationErrorCallback(uint32_t return_value)
{
  (void)return_value;
  if (s_flash_async_kind != 0u) {
    s_flash_async_state = 3u;
  }
}

void H5_FaultLog_Process(uint32_t now_ms)
{
  uint32_t clear_key;
  if (s_initialized == 0u) {
    return;
  }
  track_bridge_fault(now_ms);
  track_vcp_route_invariant(now_ms);
  clear_key = get_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_CLEAR_COMMAND]);
  if (clear_key != 0u) {
    (void)persistent_fault_log_request_clear(&s_log, clear_key);
    put_u32(&s_ct[PERSISTENT_FAULT_LOG_CT_CLEAR_COMMAND], 0u);
  }
  persistent_fault_log_process(&s_log, now_ms);
  refresh_ct();
}

uint8_t H5_FaultLog_Read(uint16_t address, uint8_t *data, uint16_t length)
{
  if (data == NULL || length == 0u || address < H5_FAULT_LOG_CT_BASE ||
      (uint32_t)address + length >
          H5_FAULT_LOG_CT_BASE + H5_FAULT_LOG_CT_SIZE) {
    return 0u;
  }
  memcpy(data, &s_ct[address - H5_FAULT_LOG_CT_BASE], length);
  return 1u;
}

uint8_t H5_FaultLog_Write(uint16_t address, const uint8_t *data,
                          uint16_t length)
{
  const uint16_t query = H5_FAULT_LOG_CT_BASE +
                         PERSISTENT_FAULT_LOG_CT_QUERY_SEQUENCE;
  const uint16_t clear = H5_FAULT_LOG_CT_BASE +
                         PERSISTENT_FAULT_LOG_CT_CLEAR_COMMAND;
  if (data == NULL || length != 4u || (address != query && address != clear)) {
    return 0u;
  }
  if (address == clear && get_u32(data) != PERSISTENT_FAULT_LOG_CLEAR_KEY) {
    return 0u;
  }
  memcpy(&s_ct[address - H5_FAULT_LOG_CT_BASE], data, length);
  if (address == query) {
    s_ct[PERSISTENT_FAULT_LOG_CT_QUERY_STATUS] =
        PERSISTENT_FAULT_LOG_QUERY_BUSY;
  }
  return 1u;
}

void H5_FaultLog_RecordEthernetInitFailure(uint32_t detail)
{
  enqueue(PERSISTENT_FAULT_LOG_SEVERITY_ERROR,
          PERSISTENT_FAULT_LOG_SOURCE_ETHERNET,
          PERSISTENT_FAULT_EVENT_ETHERNET_INIT_FAILED,
          HAL_GetTick(), detail, 0u);
}

void H5_FaultLog_RecordFmcSelfTest(const w5300_fmc_test_report_t *report)
{
  if (report == NULL) { return; }
  persistent_fault_log_event_t event = {0};
  event.severity = report->result == 0 ? PERSISTENT_FAULT_LOG_SEVERITY_INFO :
                                       PERSISTENT_FAULT_LOG_SEVERITY_ERROR;
  event.source = PERSISTENT_FAULT_LOG_SOURCE_ETHERNET;
  event.uptime_ms = HAL_GetTick();
  event.firmware_version = FW_VER;
  event.event_code = PERSISTENT_FAULT_EVENT_ETHERNET_FMC_SELF_TEST;
  event.detail[0] = (uint32_t)report->result;
  event.detail[1] = report->stage;
  event.detail[2] = report->expected;
  event.detail[3] = report->actual;
  event.detail[4] = report->initial_idr;
  event.detail[5] = report->mr;
  event.detail[6] = report->elapsed_ms;
  (void)persistent_fault_log_enqueue(&s_log, &event);
}

#ifdef H5_FMC_EXPERIMENT
void H5_FaultLog_RecordFmcSweep(const uint32_t details[7])
{
  persistent_fault_log_event_t event = {0};
  event.severity = details[2] == 0u && details[3] == 0u ?
      PERSISTENT_FAULT_LOG_SEVERITY_INFO : PERSISTENT_FAULT_LOG_SEVERITY_ERROR;
  event.source = PERSISTENT_FAULT_LOG_SOURCE_ETHERNET;
  event.uptime_ms = HAL_GetTick(); event.firmware_version = FW_VER;
  event.event_code = PERSISTENT_FAULT_EVENT_ETHERNET_FMC_SWEEP;
  memcpy(event.detail, details, sizeof(event.detail));
  (void)persistent_fault_log_enqueue(&s_log, &event);
}
#endif

void H5_FaultLog_RecordNetworkStartup(w5300_startup_event_t type,
                                      const w5300_startup_failure_t *failure,
                                      uint8_t attempt, uint8_t state,
                                      uint32_t now_ms)
{
  if (s_initialized == 0u || failure == NULL) return;
  persistent_fault_log_event_t event;
  memset(&event, 0, sizeof(event));
  event.severity = type == W5300_STARTUP_EVENT_RECOVERED ?
      PERSISTENT_FAULT_LOG_SEVERITY_INFO : PERSISTENT_FAULT_LOG_SEVERITY_ERROR;
  event.source = PERSISTENT_FAULT_LOG_SOURCE_ETHERNET;
  event.uptime_ms = now_ms;
  event.firmware_version = FW_VER;
  event.event_code = type == W5300_STARTUP_EVENT_RECOVERED ?
      PERSISTENT_FAULT_EVENT_ETHERNET_RECOVERED :
      (type == W5300_STARTUP_EVENT_EXHAUSTED ?
       PERSISTENT_FAULT_EVENT_ETHERNET_RECOVERY_FAILED :
       PERSISTENT_FAULT_EVENT_ETHERNET_INIT_FAILED);
  event.detail[0] = failure->code;
  event.detail[1] = failure->reg;
  event.detail[2] = failure->actual;
  event.detail[3] = failure->expected;
  event.detail[4] = attempt;
  event.detail[5] = state;
  (void)persistent_fault_log_enqueue(&s_log, &event);
}

static void capture(uint8_t severity, uint16_t code, uint32_t *stack_frame,
                    uint32_t reason)
{
  persistent_fault_log_event_t event;
  memset(&event, 0, sizeof(event));
  event.severity = severity;
  event.source = PERSISTENT_FAULT_LOG_SOURCE_SYSTEM;
  event.uptime_ms = HAL_GetTick();
  event.firmware_version = FW_VER;
  event.event_code = code;
  if (code == PERSISTENT_FAULT_EVENT_HARD_FAULT) {
    persistent_fault_log_exception_frame_t frame;
    if (!persistent_fault_log_exception_frame_read(&frame, (uintptr_t)stack_frame,
        reason, SCB->CFSR, (uintptr_t)__fault_sram_start, (uintptr_t)__fault_sram_end))
      event.flags |= PERSISTENT_FAULT_LOG_FLAG_STACK_UNAVAILABLE;
    event.detail[0] = frame.pc;
    event.detail[1] = frame.lr;
    event.detail[2] = frame.xpsr;
  } else {
    event.detail[0] = reason;
  }
  event.detail[3] = SCB->CFSR;
  event.detail[4] = SCB->HFSR;
  event.detail[5] = SCB->MMFAR;
  event.detail[6] = SCB->BFAR;
  persistent_fault_log_capture_crash(&s_crash_capsule, &event);
  DYNAMIXEL_HUB_DCache_OpRangeOrReset(LL_DCACHE_COMMAND_CLEAN_BY_ADDR,
                                      &s_crash_capsule,
                                      sizeof(s_crash_capsule));
  __DSB();
  __ISB();
}

static void reset_after_capture(void)
{
  __DSB();
  __ISB();
  NVIC_SystemReset();
  while (1) { __NOP(); }
}

void H5_FaultLog_CaptureHardFault(uint32_t *stack_frame, uint32_t exc_return)
{
  __disable_irq();
  capture(PERSISTENT_FAULT_LOG_SEVERITY_FATAL,
          PERSISTENT_FAULT_EVENT_HARD_FAULT, stack_frame, exc_return);
  reset_after_capture();
}

void H5_FaultLog_CaptureNmi(uint32_t rcc_cifr, uint32_t flash_eccdetr,
                            uint32_t flash_eccdr)
{
  persistent_fault_log_event_t event;

  __disable_irq();
  memset(&event, 0, sizeof(event));
  event.severity = PERSISTENT_FAULT_LOG_SEVERITY_FATAL;
  event.source = PERSISTENT_FAULT_LOG_SOURCE_SYSTEM;
  event.uptime_ms = HAL_GetTick();
  event.firmware_version = FW_VER;
  event.event_code = PERSISTENT_FAULT_EVENT_NMI;
  event.detail[0] = rcc_cifr;
  event.detail[1] = flash_eccdetr;
  event.detail[2] = flash_eccdr;
  event.detail[3] = SCB->CFSR;
  event.detail[4] = SCB->HFSR;
  event.detail[5] = SCB->MMFAR;
  event.detail[6] = SCB->BFAR;
  persistent_fault_log_capture_crash(&s_crash_capsule, &event);
  DYNAMIXEL_HUB_DCache_OpRangeOrReset(LL_DCACHE_COMMAND_CLEAN_BY_ADDR,
                                      &s_crash_capsule,
                                      sizeof(s_crash_capsule));
  reset_after_capture();
}

void H5_FaultLog_CaptureErrorHandler(uint32_t reason)
{
  __disable_irq();
  capture(PERSISTENT_FAULT_LOG_SEVERITY_FATAL,
          PERSISTENT_FAULT_EVENT_ERROR_HANDLER, NULL, reason);
  reset_after_capture();
}

void H5_FaultLog_CaptureStartupFailure(h5_startup_failure_t reason)
{
  __disable_irq();
  capture(PERSISTENT_FAULT_LOG_SEVERITY_FATAL,
          PERSISTENT_FAULT_EVENT_STARTUP_FAILURE, NULL, (uint32_t)reason);
  reset_after_capture();
}

void H5_FaultLog_CaptureIntentionalReset(uint32_t reason)
{
  capture(PERSISTENT_FAULT_LOG_SEVERITY_INFO,
          PERSISTENT_FAULT_EVENT_INTENTIONAL_REBOOT, NULL, reason);
}
