#ifndef CYCLO_PERSIST_RUNTIME_H_
#define CYCLO_PERSIST_RUNTIME_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t id;
  uint8_t baud_rate;
  uint8_t return_delay;
  uint8_t status_return_level;
} cyclo_persist_dxl_fields_t;

typedef struct {
  uint8_t min_id;
  uint8_t max_id;
  uint8_t min_baud_rate;
  uint8_t max_baud_rate;
  uint8_t max_return_delay;
  uint8_t max_status_return_level;
  uint8_t (*sanitize_baud_rate)(uint8_t value, uint8_t default_value, void *user);
  void *sanitize_user;
} cyclo_persist_limits_t;

typedef enum {
  CYCLO_PERSIST_DXL_RESULT_INVALID = 0,
  CYCLO_PERSIST_DXL_RESULT_NOT_FOUND,
  CYCLO_PERSIST_DXL_RESULT_LOADED,
  CYCLO_PERSIST_DXL_RESULT_RECOVERED,
  CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED,
  CYCLO_PERSIST_DXL_RESULT_TARGET_INVALID,
  CYCLO_PERSIST_DXL_RESULT_UNCHANGED,
  CYCLO_PERSIST_DXL_RESULT_COMMITTED,
  CYCLO_PERSIST_DXL_RESULT_COMMITTED_RECOVERED,
  CYCLO_PERSIST_DXL_RESULT_PREVIOUS_RETAINED,
  CYCLO_PERSIST_DXL_RESULT_OUTCOME_UNKNOWN,
  CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED,
  CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED,
} cyclo_persist_dxl_result_t;

typedef struct {
  /*
   * result is the reconciled durable outcome.  initial_result preserves the
   * direct storage operation result so a recovered write/readback anomaly is
   * never hidden by a successful follow-up load.
   */
  cyclo_persist_dxl_result_t result;
  cyclo_persist_dxl_result_t initial_result;
  cyclo_persist_dxl_fields_t durable_fields;
  uint32_t generation;
  bool durable_fields_valid;
} cyclo_persist_dxl_commit_report_t;

void cyclo_persist_default_limits(cyclo_persist_limits_t *limits);
void cyclo_persist_sanitize_dxl_fields(cyclo_persist_dxl_fields_t *fields,
                                       const cyclo_persist_dxl_fields_t *defaults,
                                       const cyclo_persist_limits_t *limits);
bool cyclo_persist_dxl_load_result_has_value(
    cyclo_persist_dxl_result_t result);
bool cyclo_persist_dxl_commit_result_is_success(
    cyclo_persist_dxl_result_t result);
cyclo_persist_dxl_result_t cyclo_persist_load_common_dxl_checked(
    cyclo_persist_dxl_fields_t *fields,
    const cyclo_persist_dxl_fields_t *defaults,
    const cyclo_persist_limits_t *limits,
    uint32_t *generation_out);
cyclo_persist_dxl_result_t cyclo_persist_save_common_dxl_checked(
    const cyclo_persist_dxl_fields_t *fields,
    uint32_t *generation_out);
cyclo_persist_dxl_result_t cyclo_persist_save_common_dxl_report(
    const cyclo_persist_dxl_fields_t *fields,
    cyclo_persist_dxl_commit_report_t *report);

/*
 * Compatibility wrappers collapse detailed storage evidence to bool.  New
 * production callers must use the checked APIs above and retain the result.
 */
bool cyclo_persist_load_common_dxl(cyclo_persist_dxl_fields_t *fields,
                                   const cyclo_persist_dxl_fields_t *defaults,
                                   const cyclo_persist_limits_t *limits);
bool cyclo_persist_save_common_dxl(const cyclo_persist_dxl_fields_t *fields);
bool cyclo_persist_factory_reset_common_dxl(const cyclo_persist_dxl_fields_t *defaults);

#ifdef __cplusplus
}
#endif

#endif
