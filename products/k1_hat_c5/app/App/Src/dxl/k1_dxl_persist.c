#include "dxl/k1_dxl_persist.h"

#include <stddef.h>
#include <string.h>

#include "dxl/k1_dxl_ct.h"
#include "platform/k1_stm32_eeprom_port.h"
#include "stm32_eeprom_verified.h"

static bool s_eeprom_ready;

#define STM32_EEP_NS_K1_HAT 0x1006u
#define STM32_EEP_K1_HAT_BMS_CONFIG 0x0001u
/* Key 0x0002 is reserved for the obsolete Remote 2 enable record. */
#define K1_BMS_CONFIG_MAGIC 0x4b314243u
#define K1_BMS_CONFIG_VERSION 1u

typedef struct {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t baud;
  uint16_t poll_period_ms;
  uint16_t stale_timeout_ms;
  uint8_t enable;
  uint8_t crsf_mirror_enable;
  uint8_t reserved[2];
} k1_bms_config_record_t;

_Static_assert(sizeof(k1_bms_config_record_t) == 20u,
               "K1 BMS EEPROM record layout changed");

static uint8_t sanitize_baud(uint8_t value,
                             uint8_t default_value,
                             void *user)
{
  (void)user;
  return value == K1_DXL_BAUD_DEFAULT_INDEX ? value : default_value;
}

static void persistence_limits(cyclo_persist_limits_t *limits)
{
  cyclo_persist_default_limits(limits);
  limits->min_baud_rate = K1_DXL_BAUD_DEFAULT_INDEX;
  limits->max_baud_rate = K1_DXL_BAUD_DEFAULT_INDEX;
  limits->sanitize_baud_rate = sanitize_baud;
}

static bool bms_config_valid(const k1_persist_params_t *params)
{
  return params != NULL &&
         params->bms_enable <= 1u &&
         params->bms_crsf_mirror_enable <= 1u &&
         params->bms_baud >= 1200u &&
         params->bms_baud <= 2000000u &&
         params->bms_poll_period_ms >= K1_BMS_MIN_POLL_PERIOD_MS &&
         params->bms_poll_period_ms <= 60000u &&
         params->bms_stale_timeout_ms >= K1_BMS_MIN_STALE_TIMEOUT_MS &&
         params->bms_stale_timeout_ms <= 60000u;
}

static void bms_record_from_params(k1_bms_config_record_t *record,
                                   const k1_persist_params_t *params)
{
  memset(record, 0, sizeof(*record));
  record->magic = K1_BMS_CONFIG_MAGIC;
  record->version = K1_BMS_CONFIG_VERSION;
  record->size = sizeof(*record);
  record->baud = params->bms_baud;
  record->poll_period_ms = params->bms_poll_period_ms;
  record->stale_timeout_ms = params->bms_stale_timeout_ms;
  record->enable = params->bms_enable;
  record->crsf_mirror_enable = params->bms_crsf_mirror_enable;
}

static bool bms_record_valid(const k1_bms_config_record_t *record)
{
  k1_persist_params_t params;

  if (record == NULL ||
      record->magic != K1_BMS_CONFIG_MAGIC ||
      record->version != K1_BMS_CONFIG_VERSION ||
      record->size != sizeof(*record) ||
      record->reserved[0] != 0u ||
      record->reserved[1] != 0u) {
    return false;
  }

  memset(&params, 0, sizeof(params));
  params.bms_baud = record->baud;
  params.bms_poll_period_ms = record->poll_period_ms;
  params.bms_stale_timeout_ms = record->stale_timeout_ms;
  params.bms_enable = record->enable;
  params.bms_crsf_mirror_enable = record->crsf_mirror_enable;
  return bms_config_valid(&params);
}

static bool load_bms_config(k1_persist_params_t *params)
{
  k1_bms_config_record_t record;
  uint16_t actual_len = 0u;

  memset(&record, 0, sizeof(record));
  if (!stm32_eep_get(STM32_EEP_NS_K1_HAT,
                     STM32_EEP_K1_HAT_BMS_CONFIG,
                     &record,
                     sizeof(record),
                     &actual_len)) {
    return actual_len == 0u;
  }
  if (actual_len != sizeof(record) || !bms_record_valid(&record)) {
    return false;
  }

  params->bms_baud = record.baud;
  params->bms_poll_period_ms = record.poll_period_ms;
  params->bms_stale_timeout_ms = record.stale_timeout_ms;
  params->bms_enable = record.enable;
  params->bms_crsf_mirror_enable = record.crsf_mirror_enable;
  return true;
}

static bool save_bms_config(const k1_persist_params_t *params)
{
  k1_bms_config_record_t desired;
  k1_bms_config_record_t stored;
  uint16_t actual_len = 0u;

  if (!bms_config_valid(params)) {
    return false;
  }
  bms_record_from_params(&desired, params);
  memset(&stored, 0, sizeof(stored));
  if (stm32_eep_get(STM32_EEP_NS_K1_HAT,
                    STM32_EEP_K1_HAT_BMS_CONFIG,
                    &stored,
                    sizeof(stored),
                    &actual_len) &&
      actual_len == sizeof(stored) &&
      memcmp(&stored, &desired, sizeof(stored)) == 0) {
    return true;
  }
  return stm32_eep_put_verified(STM32_EEP_NS_K1_HAT,
                                STM32_EEP_K1_HAT_BMS_CONFIG,
                                &desired, sizeof(desired), &stored).matched;
}

void k1_dxl_persist_defaults(k1_persist_params_t *params)
{
  if (params == NULL) {
    return;
  }

  memset(params, 0, sizeof(*params));
  params->dxl.id = K1_DXL_DEFAULT_ID;
  params->dxl.baud_rate = K1_DXL_BAUD_DEFAULT_INDEX;
  params->dxl.return_delay = 0u;
  params->dxl.status_return_level = 2u;
  params->bms_baud = K1_BMS_DEFAULT_BAUD;
  params->bms_poll_period_ms = K1_BMS_DEFAULT_POLL_PERIOD_MS;
  params->bms_stale_timeout_ms = K1_BMS_DEFAULT_STALE_TIMEOUT_MS;
  params->bms_enable = K1_BMS_DEFAULT_ENABLE;
  params->bms_crsf_mirror_enable = K1_BMS_DEFAULT_CRSF_MIRROR_ENABLE;
}

bool k1_dxl_persist_init(k1_persist_params_t *params)
{
  k1_persist_params_t defaults;
  cyclo_persist_limits_t limits;
  cyclo_persist_dxl_result_t result;
  cyclo_persist_dxl_commit_report_t repair_report;

  if (params == NULL) {
    return false;
  }

  k1_dxl_persist_defaults(&defaults);
  *params = defaults;
  s_eeprom_ready = k1_stm32_eeprom_port_init();
  if (!s_eeprom_ready) {
    return false;
  }

  persistence_limits(&limits);
  result = cyclo_persist_load_common_dxl_checked(&params->dxl,
                                                  &defaults.dxl,
                                                  &limits,
                                                  NULL);
  if (result == CYCLO_PERSIST_DXL_RESULT_RECOVERED ||
      result == CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED) {
    (void)cyclo_persist_save_common_dxl_report(&params->dxl, &repair_report);
    if (!cyclo_persist_dxl_commit_result_is_success(repair_report.result)) {
      return false;
    }
  }

  if (result != CYCLO_PERSIST_DXL_RESULT_NOT_FOUND &&
      result != CYCLO_PERSIST_DXL_RESULT_LOADED &&
      result != CYCLO_PERSIST_DXL_RESULT_RECOVERED &&
      result != CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED) {
    return false;
  }
  return load_bms_config(params);
}

bool k1_dxl_persist_save(const k1_persist_params_t *params)
{
  cyclo_persist_dxl_fields_t sanitized;
  k1_persist_params_t defaults;
  cyclo_persist_limits_t limits;
  cyclo_persist_dxl_commit_report_t report;

  if (!s_eeprom_ready || params == NULL || !bms_config_valid(params)) {
    return false;
  }

  sanitized = params->dxl;
  k1_dxl_persist_defaults(&defaults);
  persistence_limits(&limits);
  cyclo_persist_sanitize_dxl_fields(&sanitized, &defaults.dxl, &limits);
  if (memcmp(&sanitized, &params->dxl, sizeof(sanitized)) != 0) {
    return false;
  }

  if (!save_bms_config(params)) {
    return false;
  }
  (void)cyclo_persist_save_common_dxl_report(&sanitized, &report);
  return cyclo_persist_dxl_commit_result_is_success(report.result);
}

bool k1_dxl_persist_factory_reset(const k1_persist_params_t *params)
{
  if (!s_eeprom_ready || params == NULL || !bms_config_valid(params)) {
    return false;
  }
  if (!stm32_eep_factory_reset(STM32_EEP_NS_K1_HAT)) {
    s_eeprom_ready = false;
    return false;
  }
  if (!save_bms_config(params)) {
    return false;
  }
  return cyclo_persist_factory_reset_common_dxl(&params->dxl);
}

bool k1_dxl_persist_is_ready(void)
{
  return s_eeprom_ready;
}
