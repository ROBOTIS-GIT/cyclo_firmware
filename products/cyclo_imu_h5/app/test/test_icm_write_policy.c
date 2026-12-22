/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_write_policy.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "dxl_protocol.h"

static uint8_t bytes[ICM_CT_SIZE];
static dxl_control_table_t ct;
static icm_write_map_t map;
static icm_write_state_t state;
static icm_write_plan_t plan;

static bool admit(uint16_t field, const uint8_t *value, uint16_t size)
{
  uint8_t before[ICM_CT_SIZE];
  memcpy(before, bytes, sizeof(bytes));
  bool ok = icm_plan_write(&ct, &state, field, value, size, &plan);
  assert(memcmp(before, bytes, sizeof(bytes)) == 0);
  return ok;
}

static bool put8(uint16_t field, uint8_t value)
{
  return admit(field, &value, 1u);
}

static bool put16(uint16_t field, uint16_t value)
{
  const uint8_t data[] = {(uint8_t)value, (uint8_t)(value >> 8)};
  return admit(field, data, sizeof(data));
}

static void permissions_and_link(void)
{
  const uint8_t settings[] = {DXL_MAX_ID, 8u, 254u, 0u};
  assert(!admit(ICM_CT_ID, settings, 0u));
  assert(!admit(ICM_CT_ID, NULL, 1u));
  assert(!admit(UINT16_MAX, settings, 2u));
  assert(!admit(ICM_CT_SIZE, settings, 1u));
  assert(!admit(ICM_CT_ID, settings, sizeof(settings))); /* read-only suffix */
  assert(admit(ICM_CT_ID, settings, 3u) && plan.persistent);
  assert(!put8(ICM_CT_ID, DXL_MAX_ID + 1u));
  for (uint8_t rate = 0; rate < 9u; ++rate) {
    assert(put8(ICM_CT_BAUD_RATE, rate) && plan.persistent);
  }
  assert(!put8(ICM_CT_BAUD_RATE, 9u));
  assert(!put8(ICM_CT_RETURN_DELAY, 255u));
  assert(!put8(ICM_CT_STATUS_RETURN_LEVEL, 3u));
  assert(put8(ICM_CT_STATUS_RETURN_LEVEL, 2u) && plan.persistent);
  state.link_pending = true;
  assert(!put8(ICM_CT_ID, 1u));
  assert(!put8(ICM_CT_RETURN_DELAY, 0u));
  assert(put8(ICM_CT_LED, 2u) && plan.apply_led && !plan.persistent);
  assert(!put8(ICM_CT_LED, 3u));
  assert(put8(ICM_CT_GYRO_LPF_CUTOFF_HZ + 1u, 1u));
  state.link_pending = false;
}

static void backup_must_be_one_direct_write(void)
{
  const uint8_t cmd[] = {'S', 'A', 'V', 'E'};
  const uint16_t field = ICM_CT_CAL_BACKUP_COMMAND;
  assert(!admit(field, cmd, 3u));
  assert(!put8(field + 3u, 0u));
  assert(!admit(field, (const uint8_t *)"NONE", 4u));
  assert(admit(field, cmd, sizeof(cmd)));
  bytes[field + 3u] = 1u;
  assert(!admit(field, cmd, sizeof(cmd)));
  bytes[field + 3u] = 0u;
  state.calibration_admitted = true;
  assert(!admit(field, cmd, sizeof(cmd)));
  state.calibration_admitted = false;
  state.backup_reboot_required = true;
  assert(!admit(field, cmd, sizeof(cmd)));
  assert(!put8(ICM_CT_RETURN_DELAY, 0u));
  assert(put8(ICM_CT_LED, 1u));
  state.backup_reboot_required = false;
}

static void staging_angles(void)
{
  const uint16_t roll = ICM_CT_MANUAL_TRIM_ROLL_STAGING_CDEG;
  assert(put16(roll, (uint16_t)-1000) && plan.trim_changed);
  assert(!put16(roll, (uint16_t)-1001));
  assert(put16(roll + 2u, 1000u) && !plan.mount_changed);
  assert(!put16(roll + 2u, 1001u));
  bytes[roll + 1u] = 3u;
  assert(put8(roll, 232u) && plan.trim_changed);
  assert(!put8(roll, 233u));
  assert(put8(roll + 1u, 3u) && !plan.trim_changed);
  state.trim_clear_required = true;
  assert(!put8(roll, 0u));
  assert(!put8(ICM_CT_MANUAL_TRIM_COMMAND, ICM_MANUAL_TRIM_CMD_STAGE));
  assert(put8(ICM_CT_MANUAL_TRIM_COMMAND, ICM_MANUAL_TRIM_CMD_CHECKED_CLEAR));
  state.trim_clear_required = false;
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  const uint16_t mount = ICM_CT_MOUNT_ROLL_STAGING_CDEG;
  assert(put8(mount, 0u) && !plan.mount_changed);
  assert(put16(mount, 18000u) && plan.mount_changed);
  assert(!put16(mount, 18001u));
  assert(put16(ICM_CT_MOUNT_YAW_STAGING_CDEG, (uint16_t)-18000));
  assert(!put16(ICM_CT_MOUNT_YAW_STAGING_CDEG, (uint16_t)-18001));
  const uint8_t angles[] = {0u, 0u, 0x28u, 0x23u};
  assert(admit(mount, angles, 4u) && plan.mount_changed);
  assert(admit(mount + 1u, angles + 1u, 3u) && plan.mount_changed);
  assert(!put16(mount + 2u, 9001u));
  bytes[mount + 2u] = 0x28u;
  bytes[mount + 3u] = 0x23u;
  assert(put8(mount + 3u, 0x23u) && !plan.mount_changed);
  assert(!put8(mount + 3u, 0x24u));
  assert(!admit(mount, &bytes[mount], ICM_CT_MOUNT_YAW_STAGING_CDEG + 2u - mount));
#else
  assert(!put8(ICM_CT_MOUNT_ROLL_STAGING_CDEG, 0u));
#endif
}

static void commands_and_indirection(void)
{
  const uint16_t mount = ICM_CT_MOUNT_ALIGNMENT_COMMAND;
  const uint16_t trim = ICM_CT_MANUAL_TRIM_COMMAND;
  const uint16_t map0 = ICM_CT_INDIRECT_ADDRESS_BASE;
  bytes[trim] = ICM_MANUAL_TRIM_CMD_STAGE;
  assert(!put8(trim, 0u));
  assert(!put8(ICM_CT_MANUAL_TRIM_ROLL_STAGING_CDEG, 1u));
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  assert(!put8(ICM_CT_ACCEL_CAL_COMMAND, 1u));
  assert(!put8(ICM_CT_GYRO_CAL_COMMAND, 1u));
  assert(!put8(mount, ICM_MOUNT_CMD_CAPTURE_LEVEL));
#endif
  bytes[trim] = 0u;
  state.sample_in_progress = true;
  assert(!put8(trim, ICM_MANUAL_TRIM_CMD_STAGE));
  state.sample_in_progress = false;
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  state.calibration_running = true;
  assert(!put8(mount, ICM_MOUNT_CMD_BEGIN_PRECISION_LEVEL));
  state.calibration_running = false;
  state.precision_level_active = true;
  assert(!put8(mount, ICM_MOUNT_CMD_SAVE_CANDIDATE));
  assert(put8(mount, ICM_MOUNT_CMD_CAPTURE_NEXT_POSE));
  assert(put8(mount, ICM_MOUNT_CMD_CANCEL_PRECISION_LEVEL));
  state.precision_level_active = false;
  state.mount_collecting = true;
  assert(!put8(trim, ICM_MANUAL_TRIM_CMD_STAGE));
  assert(!put8(ICM_CT_ACCEL_CAL_COMMAND, 1u));
  state.mount_collecting = false;
#endif
  assert(put16(map0, ICM_CT_LED));
  assert(put16(map0, ICM_CT_QUAT_W_Q30));
  assert(!put16(map0, ICM_CT_ID));
  assert(!put16(map0, mount));
  assert(!put16(map0, trim));
  assert(!put16(map0, ICM_CT_CAL_BACKUP_COMMAND + 3u));
  bytes[map0] = ICM_CT_RETURN_DELAY;
  assert(!put8(map0 + 1u, 0u));
  assert(put8(map0 + 1u, 1u));
}

int main(void)
{
  assert(dxl_ct_init(&ct, bytes, sizeof(bytes)));
  assert(icm_write_map_init(&ct, &map));
  permissions_and_link();
  backup_must_be_one_direct_write();
  staging_angles();
  commands_and_indirection();
  puts("IMU write admission tests passed");
  return 0;
}
