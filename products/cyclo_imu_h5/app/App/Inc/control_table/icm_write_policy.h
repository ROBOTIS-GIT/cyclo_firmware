/* SPDX-License-Identifier: Apache-2.0 */
#ifndef ICM_WRITE_POLICY_H
#define ICM_WRITE_POLICY_H

#include "dxl_control_table.h"
#include "icm_dxl_ct.h"

/* Storage remains owned by the single table instance for its entire life. */
typedef struct {
  uint8_t access[ICM_CT_SIZE];
  dxl_ct_indirect_map_entry_t indirect[ICM_CT_INDIRECT_DATA_COUNT];
} icm_write_map_t;

typedef struct {
  bool link_pending;
  bool backup_reboot_required;
  bool sample_in_progress;
  bool calibration_admitted;
  bool calibration_running;
  bool mount_collecting;
  bool precision_level_active;
  bool trim_clear_required;
} icm_write_state_t;

typedef struct {
  bool persistent;
  bool mount_changed;
  bool trim_changed;
  bool apply_led;
} icm_write_plan_t;

bool icm_write_map_init(dxl_control_table_t *ct, icm_write_map_t *map);

/* No callbacks, live table writes or storage access. Only use the plan on
 * success. A later application of the plan remains a foreground operation. */
bool icm_plan_write(const dxl_control_table_t *ct, const icm_write_state_t *state,
                    uint16_t address, const uint8_t *data, uint16_t length,
                    icm_write_plan_t *plan);

#endif
