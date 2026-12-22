#include "services/k1_fault_log_service.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "dxl/k1_dxl_ct.h"
#include "dxl/k1_dxl_table.h"
#include "platform/k1_stm32_eeprom_port.h"
#include "persistent_fault_log.h"
#include "persistent_fault_log_ct.h"
#include "persistent_fault_log_events.h"
#include "persistent_fault_log_recovery.h"
#include "services/bms_service.h"
#include "services/c5_dxl_boot_service.h"
#include "services/remote_crsf_service.h"
#include "services/remote_passthrough_service.h"
#include "services/k1_status_policy.h"
#include "stm32_hal.h"
#include "stm32c5xx_hal_flash.h"
#include "stm32c5xx_hal_flash_itf.h"
#include "stm32c5xx_ll_flash.h"
#include "stm32c5xx_ll_rcc.h"

#define K1_FAULT_LOG_BASE 0x08010000u
#define K1_FAULT_LOG_SIZE (24u * 1024u)
#define K1_FAULT_LOG_PAGE_SIZE (8u * 1024u)
#define K1_FAULT_LOG_FLASH_TIMEOUT_MS 1000u
#define K1_CRSF_FAULT_WINDOW_MS 1000u
#define K1_CRSF_FAULT_THRESHOLD 3u
#define K1_CRSF_RECOVERY_QUIET_MS 5000u

static persistent_fault_log_t s_log;
static hal_flash_handle_t s_flash;
static uint32_t s_flash_words[4];
static volatile uint8_t s_flash_async_state;
static uint8_t s_flash_async_kind;
static uintptr_t s_flash_erase_address;
static persistent_fault_log_read_guard_t s_read_guard = {
  .base = K1_FAULT_LOG_BASE, .size = K1_FAULT_LOG_SIZE,
};
extern uint8_t __fault_sram_start[], __fault_sram_end[];
static persistent_fault_log_crash_capsule_t s_crash_capsule
    __attribute__((section(".noinit.k1_fault_log"), aligned(8)));
static uint32_t s_query_sequence;
static uint32_t s_selected_newest_sequence;
static uint16_t s_last_status_flags;
static uint32_t s_last_crsf_error_count;
static uint32_t s_last_crsf_error_ms;
static uint32_t s_crsf_window_start_ms;
static uint32_t s_crsf_window_errors;
static uint8_t s_last_passthrough_state;
static k1_bms_comm_event_tracker_t s_bms_comm_tracker;
static uint8_t s_crsf_fault_active;
static uint8_t s_state_initialized;
static uint8_t s_initialized;

static uint32_t read32(uint16_t address)
{
  return k1_dxl_table_read32(address);
}

static void write_record_snapshot(const persistent_fault_log_record_t *record)
{
  uint8_t *table = k1_dxl_table_data();
  const uint16_t address =
      K1_CT_FAULT_LOG_BASE + PERSISTENT_FAULT_LOG_CT_SELECTED_RECORD;

  if (record == NULL) {
    memset(&table[address], 0, PERSISTENT_FAULT_LOG_RECORD_SIZE);
  } else {
    memcpy(&table[address], record, PERSISTENT_FAULT_LOG_RECORD_SIZE);
  }
}

static bool flash_range_valid(uintptr_t address, uint32_t length)
{
  const uintptr_t end = address + length;
  return length != 0u && address >= K1_FAULT_LOG_BASE && address <= end &&
         end <= K1_FAULT_LOG_BASE + K1_FAULT_LOG_SIZE;
}

static bool flash_read(uintptr_t address, void *data, uint32_t length, void *user)
{
  (void)user;
  if (data == NULL || !flash_range_valid(address, length) ||
      !persistent_fault_log_read_begin(&s_read_guard, address, length)) {
    return false;
  }
  __DSB();
  memcpy(data, (const void *)address, length);
  __DSB();
  return persistent_fault_log_read_end(&s_read_guard);
}

bool k1_fault_log_handle_ecc_nmi(void)
{
  if ((RCC->CIFR & (RCC_CIFR_HSECSSF | RCC_CIFR_LSECSSF)) != 0u ||
      !LL_FLASH_IsActiveFlag_ECCD(FLASH) || LL_FLASH_IsActiveFlag_SYSF_ECCD(FLASH) ||
      LL_FLASH_IsActiveFlag_OTP_ECCD(FLASH) || LL_FLASH_IsActiveFlag_EDATA_ECCD(FLASH))
    return false;
  const uintptr_t address = 0x08000000u +
    (LL_FLASH_IsActiveFlag_BK_ECCD(FLASH) ? 128u * 1024u : 0u) +
    ((uintptr_t)LL_FLASH_GetECCDAddressOffset(FLASH) << 4u);
  if (!persistent_fault_log_read_ecc(&s_read_guard, address)) return false;
  LL_FLASH_ClearFlag_ECCD(FLASH);
  __DSB();
  return true;
}

static bool flash_program(uintptr_t address, const void *data,
                          uint32_t length, void *user)
{
  (void)user;

  if (data == NULL || length != 16u || (address & 15u) != 0u ||
      !flash_range_valid(address, length)) {
    return false;
  }
  if (s_flash_async_state != 0u ||
      !k1_stm32_flash_try_acquire(K1_FLASH_OWNER_FAULT_LOG)) {
    return false;
  }
  memcpy(s_flash_words, data, sizeof(s_flash_words));
  if (HAL_FLASH_ITF_Unlock(HAL_FLASH) != HAL_OK) {
    k1_stm32_flash_release(K1_FLASH_OWNER_FAULT_LOG);
    return false;
  }
  LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_EOP | LL_FLASH_FLAG_ERRORS_ALL);
  if (HAL_FLASH_SetProgrammingMode(&s_flash, HAL_FLASH_PROGRAM_QUADWORD) !=
      HAL_OK) {
    (void)HAL_FLASH_ITF_Lock(HAL_FLASH);
    k1_stm32_flash_release(K1_FLASH_OWNER_FAULT_LOG);
    return false;
  }
  s_flash_async_kind = 1u;
  if (!persistent_fault_log_read_allowed(&s_read_guard, address, length)) {
    s_flash_async_state = 3u;
    return true;
  }
  s_flash_async_state = 1u;
  if (HAL_FLASH_ProgramByAddr_IT(&s_flash, (uint32_t)address, s_flash_words,
                                 sizeof(s_flash_words)) != HAL_OK) {
    s_flash_async_state = 0u;
    s_flash_async_kind = 0u;
    (void)HAL_FLASH_SetProgrammingMode(&s_flash, HAL_FLASH_PROGRAM_BYTE);
    (void)HAL_FLASH_ITF_Lock(HAL_FLASH);
    k1_stm32_flash_release(K1_FLASH_OWNER_FAULT_LOG);
    return false;
  }
  return true;
}

static hal_flash_bank_t flash_bank(uint32_t address)
{
  return address < 0x08020000u ? HAL_FLASH_BANK_1 : HAL_FLASH_BANK_2;
}

static uint32_t flash_page(uint32_t address)
{
  const uint32_t bank_base = address < 0x08020000u ? 0x08000000u : 0x08020000u;
  return (address - bank_base) / K1_FAULT_LOG_PAGE_SIZE;
}

static bool flash_erase(uintptr_t address, uint32_t length, void *user)
{
  (void)user;

  if (length != K1_FAULT_LOG_PAGE_SIZE ||
      (address % K1_FAULT_LOG_PAGE_SIZE) != 0u ||
      !flash_range_valid(address, length) || s_flash_async_state != 0u ||
      !k1_stm32_flash_try_acquire(K1_FLASH_OWNER_FAULT_LOG)) {
    return false;
  }
  if (HAL_FLASH_ITF_Unlock(HAL_FLASH) != HAL_OK) {
    k1_stm32_flash_release(K1_FLASH_OWNER_FAULT_LOG);
    return false;
  }
  LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_EOP | LL_FLASH_FLAG_ERRORS_ALL);
  s_flash_async_kind = 2u;
  s_flash_erase_address = address;
  s_flash_async_state = 1u;
  if (HAL_FLASH_ErasePage_IT(&s_flash, flash_bank((uint32_t)address),
                             flash_page((uint32_t)address), 1u) != HAL_OK) {
    s_flash_async_state = 0u;
    s_flash_async_kind = 0u;
    (void)HAL_FLASH_ITF_Lock(HAL_FLASH);
    k1_stm32_flash_release(K1_FLASH_OWNER_FAULT_LOG);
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
                                     K1_FAULT_LOG_PAGE_SIZE);
  if (s_flash_async_kind == 1u) {
    (void)HAL_FLASH_SetProgrammingMode(&s_flash, HAL_FLASH_PROGRAM_BYTE);
  }
  (void)HAL_FLASH_ITF_Lock(HAL_FLASH);
  k1_stm32_flash_release(K1_FLASH_OWNER_FAULT_LOG);
  s_flash_async_state = 0u;
  s_flash_async_kind = 0u;
  return result;
}

static bool transport_idle(void *user)
{
  (void)user;
  return LL_FLASH_IsActiveFlag_BSY(FLASH) == 0u &&
         !remote_passthrough_service_is_active() &&
         c5_dxl_boot_service_transport_idle() &&
         bms_service_transport_idle() && remote_crsf_service_tx_idle();
}

static void enqueue_event(uint8_t severity, uint8_t source, uint16_t code,
                          uint32_t now_ms, uint32_t detail0,
                          uint32_t detail1)
{
  persistent_fault_log_event_t event;

  if (s_initialized == 0u) {
    return;
  }
  memset(&event, 0, sizeof(event));
  event.severity = severity;
  event.source = source;
  event.uptime_ms = now_ms;
  event.firmware_version = K1_FIRMWARE_VERSION;
  event.event_code = code;
  event.detail[0] = detail0;
  event.detail[1] = detail1;
  (void)persistent_fault_log_enqueue(&s_log, &event);
}

static void refresh_control_table(void)
{
  persistent_fault_log_status_t status;
  persistent_fault_log_record_t record;
  uint32_t query;
  bool found;
  const uint16_t base = K1_CT_FAULT_LOG_BASE;

  persistent_fault_log_get_status(&s_log, &status);
  k1_dxl_table_write8(base + PERSISTENT_FAULT_LOG_CT_FORMAT_VERSION,
                      PERSISTENT_FAULT_LOG_FORMAT_VERSION);
  k1_dxl_table_write8(base + PERSISTENT_FAULT_LOG_CT_STATE, status.state);
  k1_dxl_table_write16(base + PERSISTENT_FAULT_LOG_CT_RECORD_COUNT,
                       status.record_count);
  k1_dxl_table_write16(base + PERSISTENT_FAULT_LOG_CT_RECORD_CAPACITY,
                       status.record_capacity);
  k1_dxl_table_write8(base + PERSISTENT_FAULT_LOG_CT_QUEUE_DEPTH,
                      status.queue_depth);
  k1_dxl_table_write8(base + PERSISTENT_FAULT_LOG_CT_QUEUE_CAPACITY,
                      status.queue_capacity);
  k1_dxl_table_write32(base + PERSISTENT_FAULT_LOG_CT_OLDEST_SEQUENCE,
                       status.oldest_sequence);
  k1_dxl_table_write32(base + PERSISTENT_FAULT_LOG_CT_NEWEST_SEQUENCE,
                       status.newest_sequence);
  k1_dxl_table_write32(base + PERSISTENT_FAULT_LOG_CT_BOOT_ID, status.boot_id);
  k1_dxl_table_write32(base + PERSISTENT_FAULT_LOG_CT_DROPPED_COUNT,
                       status.dropped_event_count);
  k1_dxl_table_write32(base + PERSISTENT_FAULT_LOG_CT_CORRUPTION_COUNT,
                       status.corruption_count);
  k1_dxl_table_write32(base + PERSISTENT_FAULT_LOG_CT_FLASH_ERROR_COUNT,
                       status.flash_error_count);
  k1_dxl_table_write32(base + PERSISTENT_FAULT_LOG_CT_DEFERRED_ERASE_COUNT,
                       status.deferred_erase_count);
  k1_dxl_table_write8(base + PERSISTENT_FAULT_LOG_CT_LAST_ERROR,
                      status.last_error);

  query = read32(base + PERSISTENT_FAULT_LOG_CT_QUERY_SEQUENCE);
  if (k1_dxl_table_read8(base + PERSISTENT_FAULT_LOG_CT_QUERY_STATUS) ==
          PERSISTENT_FAULT_LOG_QUERY_BUSY ||
      query != s_query_sequence ||
      (query == 0u && status.newest_sequence != s_selected_newest_sequence)) {
    memset(&record, 0, sizeof(record));
    found = persistent_fault_log_query(&s_log, query, &record);
    write_record_snapshot(found ? &record : NULL);
    k1_dxl_table_write8(base + PERSISTENT_FAULT_LOG_CT_QUERY_STATUS,
                        found ? PERSISTENT_FAULT_LOG_QUERY_FOUND :
                                PERSISTENT_FAULT_LOG_QUERY_NOT_FOUND);
    s_query_sequence = query;
    s_selected_newest_sequence = status.newest_sequence;
  }
}

static void process_commands(void)
{
  const uint16_t clear_address =
      K1_CT_FAULT_LOG_BASE + PERSISTENT_FAULT_LOG_CT_CLEAR_COMMAND;
  const uint32_t clear_key = k1_dxl_table_read32(clear_address);

  if (clear_key != 0u) {
    (void)persistent_fault_log_request_clear(&s_log, clear_key);
    k1_dxl_table_write32(clear_address, 0u);
  }
}

static void track_state_changes(uint32_t now_ms)
{
  remote_crsf_status_t crsf;
  k1_bms_comm_event_t bms_comm_event;
  const uint16_t flags = k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS);
  const uint8_t passthrough = k1_dxl_table_read8(K1_CT_PASSTHROUGH_STATE);
  const uint8_t bms_state = k1_dxl_table_read8(K1_CT_BMS_STATE);
  const uint16_t changed = flags ^ s_last_status_flags;

  if (s_state_initialized == 0u) {
    s_last_status_flags = flags;
    s_last_passthrough_state = passthrough;
    k1_bms_comm_event_tracker_reset(&s_bms_comm_tracker);
    (void)k1_bms_comm_event_tracker_observe(&s_bms_comm_tracker, bms_state, now_ms);
    s_state_initialized = 1u;
    return;
  }
  if ((changed & K1_STATUS_FLAG_DXL_TRANSPORT_FAULT) != 0u) {
    const bool active = (flags & K1_STATUS_FLAG_DXL_TRANSPORT_FAULT) != 0u;
    enqueue_event(active ? PERSISTENT_FAULT_LOG_SEVERITY_ERROR :
                           PERSISTENT_FAULT_LOG_SEVERITY_INFO,
                  PERSISTENT_FAULT_LOG_SOURCE_DXL,
                  active ? PERSISTENT_FAULT_EVENT_DXL_FAULT_ASSERT :
                           PERSISTENT_FAULT_EVENT_DXL_FAULT_CLEAR,
                  now_ms, flags, k1_dxl_table_read32(K1_CT_UART_RX_ERROR_COUNT));
  }
  if ((changed & K1_STATUS_FLAG_BMS_FAULT) != 0u) {
    const bool active = (flags & K1_STATUS_FLAG_BMS_FAULT) != 0u;
    enqueue_event(active ? PERSISTENT_FAULT_LOG_SEVERITY_ERROR :
                           PERSISTENT_FAULT_LOG_SEVERITY_INFO,
                  PERSISTENT_FAULT_LOG_SOURCE_BMS,
                  active ? PERSISTENT_FAULT_EVENT_BMS_FAULT_ASSERT :
                           PERSISTENT_FAULT_EVENT_BMS_FAULT_CLEAR,
                  now_ms, k1_dxl_table_read16(K1_CT_BMS_RAW_STATUS),
                  k1_dxl_table_read16(K1_CT_BMS_RAW_FAULT));
  }
  bms_comm_event = k1_bms_comm_event_tracker_observe(&s_bms_comm_tracker, bms_state, now_ms);
  if (bms_comm_event != K1_BMS_COMM_EVENT_NONE) {
    const bool lost = bms_comm_event == K1_BMS_COMM_EVENT_LOST;
    enqueue_event(lost ? PERSISTENT_FAULT_LOG_SEVERITY_WARNING :
                         PERSISTENT_FAULT_LOG_SEVERITY_INFO,
                  PERSISTENT_FAULT_LOG_SOURCE_BMS,
                  lost ? PERSISTENT_FAULT_EVENT_BMS_COMM_LOST :
                         PERSISTENT_FAULT_EVENT_BMS_COMM_RECOVERED,
                  now_ms, k1_dxl_table_read8(K1_CT_BMS_LAST_COMM_ERROR),
                  k1_dxl_table_read32(K1_CT_BMS_TIMEOUT_COUNT));
  }
  if ((passthrough == K1_PASSTHROUGH_STATE_ERROR ||
       passthrough == K1_PASSTHROUGH_STATE_TIMEOUT) &&
      passthrough != s_last_passthrough_state) {
    enqueue_event(PERSISTENT_FAULT_LOG_SEVERITY_WARNING,
                  PERSISTENT_FAULT_LOG_SOURCE_PASSTHROUGH,
                  PERSISTENT_FAULT_EVENT_PASSTHROUGH_ABORTED,
                  now_ms, passthrough, s_last_passthrough_state);
  }

  remote_crsf_service_get_status(now_ms, &crsf);
  if (crsf.uart_error_count != s_last_crsf_error_count) {
    const uint32_t delta = crsf.uart_error_count - s_last_crsf_error_count;
    s_last_crsf_error_ms = now_ms;
    if ((uint32_t)(now_ms - s_crsf_window_start_ms) >=
        K1_CRSF_FAULT_WINDOW_MS) {
      s_crsf_window_start_ms = now_ms;
      s_crsf_window_errors = 0u;
    }
    s_crsf_window_errors += delta;
    if (s_crsf_fault_active == 0u &&
        s_crsf_window_errors >= K1_CRSF_FAULT_THRESHOLD) {
      s_crsf_fault_active = 1u;
      enqueue_event(PERSISTENT_FAULT_LOG_SEVERITY_ERROR,
                    PERSISTENT_FAULT_LOG_SOURCE_CRSF,
                    PERSISTENT_FAULT_EVENT_CRSF_TRANSPORT_FAULT,
                    now_ms, crsf.uart_error_count, s_crsf_window_errors);
    }
  } else if (s_crsf_fault_active != 0u &&
             (uint32_t)(now_ms - s_last_crsf_error_ms) >=
                 K1_CRSF_RECOVERY_QUIET_MS) {
    s_crsf_fault_active = 0u;
  }
  s_last_crsf_error_count = crsf.uart_error_count;
  s_last_status_flags = flags;
  s_last_passthrough_state = passthrough;
}

void k1_fault_log_service_init(void)
{
  persistent_fault_log_config_t config;
  persistent_fault_log_event_t boot;
  const uint32_t reset_flags = RCC->RSR;

  memset(&config, 0, sizeof(config));
  if (HAL_FLASH_Init(&s_flash, HAL_FLASH) != HAL_OK) {
    return;
  }
  NVIC_SetPriority(FLASH_IRQn, 15u);
  NVIC_EnableIRQ(FLASH_IRQn);
  config.area_base = K1_FAULT_LOG_BASE;
  config.page_size = K1_FAULT_LOG_PAGE_SIZE;
  config.page_count = PERSISTENT_FAULT_LOG_PAGE_COUNT;
  config.program_unit = 16u;
  config.firmware_version = K1_FIRMWARE_VERSION;
  config.read = flash_read;
  config.program = flash_program;
  config.erase = flash_erase;
  config.flash_status = flash_status;
  config.can_program = transport_idle;
  config.can_erase = transport_idle;
  config.invalidate = k1_stm32_flash_cache_invalidate;
  if (!persistent_fault_log_init(&s_log, &config)) {
    return;
  }
  s_initialized = 1u;
  (void)persistent_fault_log_recover_crash(&s_log, &s_crash_capsule);
  memset(&boot, 0, sizeof(boot));
  boot.severity = PERSISTENT_FAULT_LOG_SEVERITY_INFO;
  boot.source = PERSISTENT_FAULT_LOG_SOURCE_SYSTEM;
  boot.firmware_version = K1_FIRMWARE_VERSION;
  boot.event_code = PERSISTENT_FAULT_EVENT_BOOT;
  boot.detail[0] = reset_flags;
  (void)persistent_fault_log_enqueue(&s_log, &boot);
  if ((reset_flags & RCC_RSR_IWDGRSTF) != 0u) {
    enqueue_event(PERSISTENT_FAULT_LOG_SEVERITY_ERROR,
                  PERSISTENT_FAULT_LOG_SOURCE_SYSTEM,
                  PERSISTENT_FAULT_EVENT_WATCHDOG_RESET, 0u,
                  reset_flags, 4000u);
  }
  HAL_RCC_ClearResetFlags();
  refresh_control_table();
}

void FLASH_IRQHandler(void)
{
  HAL_FLASH_IRQHandler(&s_flash);
}

void HAL_FLASH_ProgramCpltCallback(hal_flash_handle_t *hflash,
                                   uint32_t flash_addr,
                                   uint32_t size_byte)
{
  (void)hflash;
  (void)flash_addr;
  (void)size_byte;
  s_flash_async_state = 2u;
}

void HAL_FLASH_ErasePageCpltCallback(hal_flash_handle_t *hflash,
                                     hal_flash_bank_t bank,
                                     uint32_t page,
                                     uint32_t page_nbr)
{
  (void)hflash;
  (void)bank;
  (void)page;
  (void)page_nbr;
  s_flash_async_state = 2u;
}

void HAL_FLASH_ErrorCallback(hal_flash_handle_t *hflash,
                             hal_flash_bank_t bank)
{
  (void)hflash;
  (void)bank;
  s_flash_async_state = 3u;
}

void k1_fault_log_service_process(uint32_t now_ms)
{
  if (s_initialized == 0u) {
    return;
  }
  track_state_changes(now_ms);
  process_commands();
  persistent_fault_log_process(&s_log, now_ms);
  refresh_control_table();
}

static void capture_exception(uint8_t severity, uint16_t event_code,
                              uint32_t *stack_frame, uint32_t reason)
{
  persistent_fault_log_event_t event;

  memset(&event, 0, sizeof(event));
  event.severity = severity;
  event.source = PERSISTENT_FAULT_LOG_SOURCE_SYSTEM;
  event.uptime_ms = HAL_GetTick();
  event.firmware_version = K1_FIRMWARE_VERSION;
  event.event_code = event_code;
  if (event_code == PERSISTENT_FAULT_EVENT_HARD_FAULT) {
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
}

void k1_fault_log_capture_intentional_reset(uint32_t reason)
{
  capture_exception(PERSISTENT_FAULT_LOG_SEVERITY_INFO,
                    PERSISTENT_FAULT_EVENT_INTENTIONAL_REBOOT, NULL, reason);
}

void k1_fault_log_capture_error_handler(uint32_t reason)
{
  __disable_irq();
  capture_exception(PERSISTENT_FAULT_LOG_SEVERITY_FATAL,
                    PERSISTENT_FAULT_EVENT_ERROR_HANDLER, NULL, reason);
  NVIC_SystemReset();
  while (1) {}
}

void k1_fault_log_capture_startup_failure(uint32_t reason)
{
  __disable_irq();
  capture_exception(PERSISTENT_FAULT_LOG_SEVERITY_FATAL,
                    PERSISTENT_FAULT_EVENT_STARTUP_FAILURE, NULL, reason);
  NVIC_SystemReset();
  while (1) {}
}

void k1_fault_log_record_dxl_init_failure(uint32_t reason)
{
  enqueue_event(PERSISTENT_FAULT_LOG_SEVERITY_ERROR,
                PERSISTENT_FAULT_LOG_SOURCE_DXL,
                PERSISTENT_FAULT_EVENT_SERVICE_INIT_FAILURE,
                HAL_GetTick(), reason, 0u);
}

void k1_fault_log_capture_hardfault(uint32_t *stack_frame, uint32_t exc_return)
{
  __disable_irq();
  capture_exception(PERSISTENT_FAULT_LOG_SEVERITY_FATAL,
                    PERSISTENT_FAULT_EVENT_HARD_FAULT, stack_frame, exc_return);
  NVIC_SystemReset();
  while (1) {}
}

void k1_fault_log_capture_nmi(uint32_t reason)
{
  __disable_irq();
  capture_exception(PERSISTENT_FAULT_LOG_SEVERITY_FATAL,
                    PERSISTENT_FAULT_EVENT_NMI, NULL, reason);
  NVIC_SystemReset();
  while (1) {}
}
