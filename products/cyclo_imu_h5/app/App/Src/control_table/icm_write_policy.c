/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_write_policy.h"

#include <string.h>

#include "cyclo_dxl_indirect.h"
#include "cyclo_status_led.h"
#include "dxl_protocol.h"
#include "imu_service_policy.h"

#ifndef ICM_MOUNT_ALIGNMENT_WORKFLOW
#error "The board must select its mount workflow"
#endif

/* Indirect data is committed one mapped byte at a time. Protect commands and
 * persistent link settings from partial, side-effecting sparse transactions. */
static const cyclo_dxl_protected_range_t direct_only[] = {
  {ICM_CT_ID, 3u},
  {ICM_CT_STATUS_RETURN_LEVEL, 1u},
  {ICM_CT_GYRO_CAL_COMMAND, 1u},
  {ICM_CT_MOUNT_ALIGNMENT_COMMAND, 1u},
  {ICM_CT_ACCEL_CAL_COMMAND, 1u},
  {ICM_CT_MANUAL_TRIM_COMMAND, 1u},
  {ICM_CT_CAL_BACKUP_COMMAND, 4u},
};

/* Keep each item separate. The same ordered list sets byte permissions at
 * boot and visits only the fields intersected by a direct write. */
static const cyclo_dxl_protected_range_t writable[] = {
  {ICM_CT_ID, 1u},
  {ICM_CT_BAUD_RATE, 1u},
  {ICM_CT_RETURN_DELAY, 1u},
  {ICM_CT_CAL_BACKUP_COMMAND, 4u},
  {ICM_CT_LED, 1u},
  {ICM_CT_STATUS_RETURN_LEVEL, 1u},
  {ICM_CT_GYRO_LPF_CUTOFF_HZ, 2u},
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  {ICM_CT_MOUNT_ROLL_STAGING_CDEG, 2u},
  {ICM_CT_MOUNT_PITCH_STAGING_CDEG, 2u},
#endif
  {ICM_CT_GYRO_CAL_COMMAND, 1u},
  {ICM_CT_MOUNT_ALIGNMENT_COMMAND, 1u},
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  {ICM_CT_MOUNT_YAW_STAGING_CDEG, 2u},
#endif
  {ICM_CT_ACCEL_CAL_COMMAND, 1u},
  {ICM_CT_ACCEL_CAL_TARGET_POSE, 1u},
  {ICM_CT_INDIRECT_ADDRESS_BASE, ICM_CT_INDIRECT_ADDRESS_LEN},
  {ICM_CT_INDIRECT_DATA_BASE, ICM_CT_INDIRECT_DATA_LEN},
  {ICM_CT_MANUAL_TRIM_COMMAND, 1u},
  {ICM_CT_MANUAL_TRIM_ROLL_STAGING_CDEG, 2u},
  {ICM_CT_MANUAL_TRIM_PITCH_STAGING_CDEG, 2u},
};

bool icm_write_map_init(dxl_control_table_t *ct, icm_write_map_t *map)
{
  if (ct == NULL || ct->data == NULL || ct->size != ICM_CT_SIZE || map == NULL) {
    return false;
  }
  uint32_t end = 0u;
  memset(map->access, DXL_ACCESS_R, sizeof(map->access));
  for (size_t i = 0; i < sizeof(writable) / sizeof(writable[0]); ++i) {
    if (writable[i].address < end) return false;
    end = (uint32_t)writable[i].address + writable[i].length;
    if (end > ct->size) return false;
    memset(map->access + writable[i].address, DXL_ACCESS_RW, writable[i].length);
  }
  dxl_ct_set_access_map(ct, map->access);
  const cyclo_dxl_indirect_config_t config = {
    .address_base = ICM_CT_INDIRECT_ADDRESS_BASE,
    .address_count = ICM_CT_INDIRECT_ADDRESS_COUNT,
    .data_base = ICM_CT_INDIRECT_DATA_BASE,
    .data_count = ICM_CT_INDIRECT_DATA_COUNT,
    .map = map->indirect,
    .map_count = ICM_CT_INDIRECT_DATA_COUNT,
  };
  return cyclo_dxl_configure_indirect(ct, &config);
}

static bool backup_allowed(const dxl_control_table_t *ct, const icm_write_state_t *s,
                           uint16_t address, const uint8_t *data, uint16_t length)
{
  if (address != ICM_CT_CAL_BACKUP_COMMAND || length != 4u ||
      dxl_ct_read32(ct, address) != 0u || s->link_pending || s->calibration_admitted ||
      s->mount_collecting || s->precision_level_active) {
    return false;
  }
  const uint32_t command = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
  return command == ICM_CAL_BACKUP_CMD_SAVE || command == ICM_CAL_BACKUP_CMD_RESTORE ||
         command == ICM_CAL_BACKUP_CMD_CLEAR;
}

static bool command_allowed(const uint8_t *ct, const icm_write_state_t *s,
                            uint16_t field, uint8_t value)
{
  /* Nonzero command bytes belong to deferred handlers until they run. */
  const bool calibration_pending = ct[ICM_CT_GYRO_CAL_COMMAND] || ct[ICM_CT_ACCEL_CAL_COMMAND];
  const bool busy = s->sample_in_progress || calibration_pending || s->mount_collecting;
  const bool pending_mount = ct[ICM_CT_MOUNT_ALIGNMENT_COMMAND] != ICM_MOUNT_CMD_NONE;
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  const bool pending_trim = ct[ICM_CT_MANUAL_TRIM_COMMAND] != ICM_MANUAL_TRIM_CMD_NONE;
#endif
  uint8_t limit;
  switch (field) {
    case ICM_CT_GYRO_CAL_COMMAND:
    case ICM_CT_ACCEL_CAL_COMMAND:
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
      if (value && (s->mount_collecting || pending_mount || pending_trim)) return false;
#endif
      limit = field == ICM_CT_GYRO_CAL_COMMAND ? ICM_GYRO_CAL_CMD_CLEAR_SAVED :
                                                ICM_ACCEL_CAL_CMD_SOLVE_AND_SAVE;
      break;
    case ICM_CT_MANUAL_TRIM_COMMAND:
      if (value && (busy || pending_mount || s->precision_level_active ||
                    (s->trim_clear_required && value != ICM_MANUAL_TRIM_CMD_CHECKED_CLEAR))) {
        return false;
      }
      limit = ICM_MANUAL_TRIM_CMD_CHECKED_CLEAR;
      break;
    case ICM_CT_MOUNT_ALIGNMENT_COMMAND:
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
      if (value && (busy || pending_trim)) return false;
      if (s->precision_level_active && value && value != ICM_MOUNT_CMD_CAPTURE_NEXT_POSE &&
          value != ICM_MOUNT_CMD_CANCEL_PRECISION_LEVEL) return false;
      if ((value == ICM_MOUNT_CMD_CAPTURE_LEVEL || value == ICM_MOUNT_CMD_BEGIN_PRECISION_LEVEL) &&
          (s->calibration_admitted || s->calibration_running)) return false;
      limit = ICM_MOUNT_CMD_CANCEL_PRECISION_LEVEL;
#else
      limit = ICM_MOUNT_CMD_STAGE_MANUAL_RPY;
#endif
      break;
    default:
      return false;
  }
  return imu_service_control_command_write_allowed(ct[field], value, limit);
}

static bool angle_allowed(const uint8_t *current, const icm_write_state_t *s,
                          uint16_t field, uint16_t begin, const uint8_t *data, uint16_t end,
                          icm_write_plan_t *plan)
{
  const bool trim = field == ICM_CT_MANUAL_TRIM_ROLL_STAGING_CDEG ||
                    field == ICM_CT_MANUAL_TRIM_PITCH_STAGING_CDEG;
  const uint16_t command = trim ? ICM_CT_MANUAL_TRIM_COMMAND : ICM_CT_MOUNT_ALIGNMENT_COMMAND;
  if (s->mount_collecting || s->precision_level_active || current[command] ||
      (trim && s->trim_clear_required)) return false;

  /* A byte write is valid if the resulting signed angle is in range. */
  const uint8_t lo = begin <= field ? data[field - begin] : current[field];
  const uint8_t hi = end > field + 1u ? data[field + 1u - begin] : current[field + 1u];
  const int16_t value = (int16_t)((uint16_t)lo | ((uint16_t)hi << 8));
  const int limit = trim ? 1000 : field == ICM_CT_MOUNT_PITCH_STAGING_CDEG ? 9000 : 18000;
  if (value < -limit || value > limit) return false;
  if (lo != current[field] || hi != current[field + 1u]) {
    if (trim) plan->trim_changed = true;
    else plan->mount_changed = true;
  }
  return true;
}

bool icm_plan_write(const dxl_control_table_t *ct, const icm_write_state_t *state,
                    uint16_t address, const uint8_t *data, uint16_t length,
                    icm_write_plan_t *plan)
{
  const uint32_t end = (uint32_t)address + length;
  if (ct == NULL || ct->data == NULL || ct->size != ICM_CT_SIZE || ct->access_map == NULL ||
      !state || !data || !plan || length == 0u || end > ct->size) return false;
  if (state->backup_reboot_required && !(address == ICM_CT_LED && length == 1u)) return false;

  *plan = (icm_write_plan_t){0};
  /* The slave resolves indirect data before calling this policy. Validate
   * the whole direct request, including partial registers, before commit. */
  for (uint16_t at = address; at < end; ++at) {
    if (!(ct->access_map[at] & DXL_ACCESS_W)) return false;
  }

  for (size_t i = 0; i < sizeof(writable) / sizeof(writable[0]); ++i) {
    const uint16_t field = writable[i].address;
    if (field >= end) break;
    if (field + writable[i].length <= address) continue;
    const uint8_t value = field < address ? ct->data[field] : data[field - address];
    switch (field) {
      case ICM_CT_ID:
        if (value > DXL_MAX_ID) return false;
        plan->persistent = true;
        break;
      case ICM_CT_BAUD_RATE:
        if (!cyclo_dxl_baud_index_supported(value, ICM_DXL_BAUD_SUPPORTED_MASK)) return false;
        plan->persistent = true;
        break;
      case ICM_CT_RETURN_DELAY:
        if (value > 254u) return false;
        plan->persistent = true;
        break;
      case ICM_CT_STATUS_RETURN_LEVEL:
        if (value > 2u) return false;
        plan->persistent = true;
        break;
      case ICM_CT_LED:
        if (value > CYCLO_LED_MODE_AUTO) return false;
        plan->apply_led = true;
        break;
      case ICM_CT_GYRO_CAL_COMMAND:
      case ICM_CT_ACCEL_CAL_COMMAND:
      case ICM_CT_MANUAL_TRIM_COMMAND:
      case ICM_CT_MOUNT_ALIGNMENT_COMMAND:
        if (!command_allowed(ct->data, state, field, value)) return false;
        break;
      case ICM_CT_CAL_BACKUP_COMMAND:
        return backup_allowed(ct, state, address, data, length);
      case ICM_CT_MOUNT_ROLL_STAGING_CDEG:
      case ICM_CT_MOUNT_PITCH_STAGING_CDEG:
      case ICM_CT_MOUNT_YAW_STAGING_CDEG:
      case ICM_CT_MANUAL_TRIM_ROLL_STAGING_CDEG:
      case ICM_CT_MANUAL_TRIM_PITCH_STAGING_CDEG:
        if (!angle_allowed(ct->data, state, field, address, data, (uint16_t)end, plan)) return false;
        break;
      case ICM_CT_INDIRECT_ADDRESS_BASE:
        if (!cyclo_dxl_indirect_mapping_write_valid(
                ct, address, data, length, direct_only, sizeof(direct_only) / sizeof(direct_only[0]))) {
          return false;
        }
        break;
      default:
        break;
    }
  }
  /* An acknowledged link change owns the only rollback tuple until applied. */
  return !(plan->persistent && state->link_pending);
}
