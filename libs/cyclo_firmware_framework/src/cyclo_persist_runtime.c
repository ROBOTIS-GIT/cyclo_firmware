#include "cyclo_persist_runtime.h"

#include "stm32_eeprom.h"
#include "stm32_eeprom_common_keys.h"

static cyclo_persist_dxl_result_t map_storage_result(
    stm32_eep_dxl_settings_result_t result)
{
  switch (result) {
    case STM32_EEP_DXL_SETTINGS_RESULT_NOT_FOUND:
      return CYCLO_PERSIST_DXL_RESULT_NOT_FOUND;
    case STM32_EEP_DXL_SETTINGS_RESULT_LOADED:
      return CYCLO_PERSIST_DXL_RESULT_LOADED;
    case STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED:
      return CYCLO_PERSIST_DXL_RESULT_RECOVERED;
    case STM32_EEP_DXL_SETTINGS_RESULT_LEGACY_LOADED:
      return CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED;
    case STM32_EEP_DXL_SETTINGS_RESULT_UNCHANGED:
      return CYCLO_PERSIST_DXL_RESULT_UNCHANGED;
    case STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED:
      return CYCLO_PERSIST_DXL_RESULT_COMMITTED;
    case STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED:
      return CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED;
    case STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED:
      return CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED;
    case STM32_EEP_DXL_SETTINGS_RESULT_INVALID:
    default:
      return CYCLO_PERSIST_DXL_RESULT_INVALID;
  }
}

static uint8_t clamp_u8(uint8_t value, uint8_t min_value, uint8_t max_value)
{
  if (value < min_value) {
    return min_value;
  }
  if (value > max_value) {
    return max_value;
  }
  return value;
}

static bool dxl_fields_are_equal(const cyclo_persist_dxl_fields_t *lhs,
                                 const cyclo_persist_dxl_fields_t *rhs)
{
  return lhs != NULL && rhs != NULL &&
         lhs->id == rhs->id &&
         lhs->baud_rate == rhs->baud_rate &&
         lhs->return_delay == rhs->return_delay &&
         lhs->status_return_level == rhs->status_return_level;
}

static void dxl_fields_from_storage(
    cyclo_persist_dxl_fields_t *fields,
    const stm32_eep_dxl_settings_t *stored)
{
  fields->id = stored->id;
  fields->baud_rate = stored->baud_rate;
  fields->return_delay = stored->return_delay;
  fields->status_return_level = stored->status_return_level;
}

void cyclo_persist_default_limits(cyclo_persist_limits_t *limits)
{
  if (limits == NULL) {
    return;
  }
  limits->sanitize_baud_rate = NULL;
  limits->sanitize_user = NULL;
  limits->min_id = 0u;
  limits->max_id = 252u;
  limits->min_baud_rate = 0u;
  limits->max_baud_rate = 8u;
  limits->max_return_delay = 254u;
  limits->max_status_return_level = 2u;
}

void cyclo_persist_sanitize_dxl_fields(cyclo_persist_dxl_fields_t *fields,
                                       const cyclo_persist_dxl_fields_t *defaults,
                                       const cyclo_persist_limits_t *limits)
{
  cyclo_persist_limits_t default_limits;
  uint8_t default_baud_rate = 0u;

  if (fields == NULL) {
    return;
  }

  if (limits == NULL) {
    cyclo_persist_default_limits(&default_limits);
    limits = &default_limits;
  }

  default_baud_rate = (defaults != NULL) ? defaults->baud_rate : fields->baud_rate;

  if (defaults != NULL) {
    if (fields->id < limits->min_id || fields->id > limits->max_id) {
      fields->id = defaults->id;
    }

    if (limits->sanitize_baud_rate != NULL) {
      fields->baud_rate = limits->sanitize_baud_rate(fields->baud_rate,
                                                     default_baud_rate,
                                                     limits->sanitize_user);
    } else if (fields->baud_rate < limits->min_baud_rate ||
               fields->baud_rate > limits->max_baud_rate) {
      fields->baud_rate = defaults->baud_rate;
    }

    if (fields->baud_rate < limits->min_baud_rate ||
        fields->baud_rate > limits->max_baud_rate) {
      fields->baud_rate = defaults->baud_rate;
    }
    if (fields->return_delay > limits->max_return_delay) {
      fields->return_delay = defaults->return_delay;
    }
    if (fields->status_return_level > limits->max_status_return_level) {
      fields->status_return_level = defaults->status_return_level;
    }
    return;
  }

  fields->id = clamp_u8(fields->id, limits->min_id, limits->max_id);
  if (limits->sanitize_baud_rate != NULL) {
    fields->baud_rate = limits->sanitize_baud_rate(fields->baud_rate,
                                                   default_baud_rate,
                                                   limits->sanitize_user);
  }
  fields->baud_rate = clamp_u8(fields->baud_rate,
                               limits->min_baud_rate,
                               limits->max_baud_rate);
  fields->return_delay = clamp_u8(fields->return_delay,
                                  0u,
                                  limits->max_return_delay);
  fields->status_return_level = clamp_u8(fields->status_return_level,
                                         0u,
                                         limits->max_status_return_level);
}

bool cyclo_persist_dxl_load_result_has_value(
    cyclo_persist_dxl_result_t result)
{
  return result == CYCLO_PERSIST_DXL_RESULT_LOADED ||
         result == CYCLO_PERSIST_DXL_RESULT_RECOVERED ||
         result == CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED;
}

bool cyclo_persist_dxl_commit_result_is_success(
    cyclo_persist_dxl_result_t result)
{
  return result == CYCLO_PERSIST_DXL_RESULT_UNCHANGED ||
         result == CYCLO_PERSIST_DXL_RESULT_COMMITTED ||
         result == CYCLO_PERSIST_DXL_RESULT_COMMITTED_RECOVERED;
}

cyclo_persist_dxl_result_t cyclo_persist_load_common_dxl_checked(
    cyclo_persist_dxl_fields_t *fields,
    const cyclo_persist_dxl_fields_t *defaults,
    const cyclo_persist_limits_t *limits,
    uint32_t *generation_out)
{
  stm32_eep_dxl_settings_t stored;
  stm32_eep_dxl_settings_result_t storage_result;
  cyclo_persist_dxl_result_t result;
  cyclo_persist_dxl_fields_t decoded;
  cyclo_persist_dxl_fields_t sanitized;

  if (fields == NULL || defaults == NULL) {
    if (generation_out != NULL) {
      *generation_out = 0u;
    }
    return CYCLO_PERSIST_DXL_RESULT_INVALID;
  }

  *fields = *defaults;
  storage_result =
      stm32_eep_dxl_settings_load_or_legacy(&stored, generation_out);
  result = map_storage_result(storage_result);
  if (cyclo_persist_dxl_load_result_has_value(result)) {
    dxl_fields_from_storage(&decoded, &stored);
    sanitized = decoded;
    cyclo_persist_sanitize_dxl_fields(&sanitized, defaults, limits);
    if (!dxl_fields_are_equal(&decoded, &sanitized)) {
      /*
       * A target-specific constraint rejected durable bytes.  Keep the known
       * default tuple as a recoverable maintenance endpoint; do not silently
       * run a sanitized value that differs from what the next boot will read.
       */
      *fields = *defaults;
      return CYCLO_PERSIST_DXL_RESULT_TARGET_INVALID;
    }
    *fields = decoded;
    return result;
  }
  cyclo_persist_sanitize_dxl_fields(fields, defaults, limits);
  return result;
}

cyclo_persist_dxl_result_t cyclo_persist_save_common_dxl_report(
    const cyclo_persist_dxl_fields_t *fields,
    cyclo_persist_dxl_commit_report_t *report)
{
  stm32_eep_dxl_settings_t stored;
  stm32_eep_dxl_settings_t durable;
  stm32_eep_dxl_settings_result_t storage_result;
  stm32_eep_dxl_settings_result_t load_result;
  cyclo_persist_dxl_fields_t durable_fields;
  uint32_t generation = 0u;

  if (report == NULL) {
    return CYCLO_PERSIST_DXL_RESULT_INVALID;
  }

  report->result = CYCLO_PERSIST_DXL_RESULT_INVALID;
  report->initial_result = CYCLO_PERSIST_DXL_RESULT_INVALID;
  report->durable_fields.id = 0u;
  report->durable_fields.baud_rate = 0u;
  report->durable_fields.return_delay = 0u;
  report->durable_fields.status_return_level = 0u;
  report->generation = 0u;
  report->durable_fields_valid = false;
  if (fields == NULL) {
    return report->result;
  }

  stored.id = fields->id;
  stored.baud_rate = fields->baud_rate;
  stored.return_delay = fields->return_delay;
  stored.status_return_level = fields->status_return_level;
  storage_result = stm32_eep_dxl_settings_commit(&stored, &generation);
  report->initial_result = map_storage_result(storage_result);
  report->result = report->initial_result;
  report->generation = generation;

  if (report->initial_result == CYCLO_PERSIST_DXL_RESULT_UNCHANGED ||
      report->initial_result == CYCLO_PERSIST_DXL_RESULT_COMMITTED) {
    report->durable_fields = *fields;
    report->durable_fields_valid = true;
    return report->result;
  }

  if (report->initial_result != CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED &&
      report->initial_result != CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED) {
    return report->result;
  }

  /*
   * A flash driver failure is not proof that the transaction did not cross
   * its commit point.  Reload the durable tuple and classify the postcondition
   * before the caller changes live link settings or constructs its response.
   */
  load_result = stm32_eep_dxl_settings_load(&durable, &generation);
  if (load_result != STM32_EEP_DXL_SETTINGS_RESULT_LOADED &&
      load_result != STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED) {
    report->result = CYCLO_PERSIST_DXL_RESULT_OUTCOME_UNKNOWN;
    report->generation = 0u;
    return report->result;
  }

  dxl_fields_from_storage(&durable_fields, &durable);
  report->durable_fields = durable_fields;
  report->durable_fields_valid = true;
  report->generation = generation;
  report->result = dxl_fields_are_equal(&durable_fields, fields)
                       ? CYCLO_PERSIST_DXL_RESULT_COMMITTED_RECOVERED
                       : CYCLO_PERSIST_DXL_RESULT_PREVIOUS_RETAINED;
  return report->result;
}

cyclo_persist_dxl_result_t cyclo_persist_save_common_dxl_checked(
    const cyclo_persist_dxl_fields_t *fields,
    uint32_t *generation_out)
{
  cyclo_persist_dxl_commit_report_t report;
  cyclo_persist_dxl_result_t result =
      cyclo_persist_save_common_dxl_report(fields, &report);

  if (generation_out != NULL) {
    *generation_out = report.generation;
  }
  return result;
}

bool cyclo_persist_load_common_dxl(cyclo_persist_dxl_fields_t *fields,
                                   const cyclo_persist_dxl_fields_t *defaults,
                                   const cyclo_persist_limits_t *limits)
{
  return cyclo_persist_dxl_load_result_has_value(
      cyclo_persist_load_common_dxl_checked(
          fields, defaults, limits, NULL));
}

bool cyclo_persist_save_common_dxl(const cyclo_persist_dxl_fields_t *fields)
{
  return cyclo_persist_dxl_commit_result_is_success(
      cyclo_persist_save_common_dxl_checked(fields, NULL));
}

bool cyclo_persist_factory_reset_common_dxl(const cyclo_persist_dxl_fields_t *defaults)
{
  if (defaults == NULL) {
    return false;
  }
  /*
   * Factory defaults are themselves a transaction.  Erasing the namespace
   * first would create a power-loss window with no committed tuple.
   */
  return cyclo_persist_save_common_dxl(defaults);
}
