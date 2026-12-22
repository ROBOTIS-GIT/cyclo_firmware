#ifndef ICM_REV07_REALTIME_SNAPSHOT_H
#define ICM_REV07_REALTIME_SNAPSHOT_H

#include "cyclo_ct_snapshot.h"
#include "icm_dxl_ct.h"
#include <assert.h>
#include <string.h>

/* The application and host tests share the exact wire-visible segment layout. */
typedef struct {
  uint32_t sequence;
  uint8_t production_imu[CT_PRODUCTION_IMU_LEN];
  uint8_t raw_native[ICM_CT_RAW_NATIVE_LEN];
  uint8_t primary_imu[CT_PRIMARY_IMU_LEN];
  uint8_t sensor_diag[CT_SENSOR_DIAG_LEN];
  uint8_t gyro_cal[CT_GYRO_CAL_LEN];
  uint8_t hw_error;
#if ICM_CT_DEBUG_DIAGNOSTICS
  uint8_t orientation_diag[CT_ORIENTATION_DIAG_LEN];
#endif
} icm_realtime_snapshot_t;

static const cyclo_ct_snapshot_segment_layout_t realtime_snapshot_segment_layout[] = {
  {ICM_CT_HW_ERROR, 1u, offsetof(icm_realtime_snapshot_t, hw_error)},
  {ICM_CT_RAW_NATIVE_BASE, ICM_CT_RAW_NATIVE_LEN,
   offsetof(icm_realtime_snapshot_t, raw_native)},
  {CT_PRIMARY_IMU_ADDR, CT_PRIMARY_IMU_LEN,
   offsetof(icm_realtime_snapshot_t, primary_imu)},
  {CT_SENSOR_DIAG_ADDR, CT_SENSOR_DIAG_LEN,
   offsetof(icm_realtime_snapshot_t, sensor_diag)},
  {CT_GYRO_CAL_ADDR, CT_GYRO_CAL_LEN,
   offsetof(icm_realtime_snapshot_t, gyro_cal)},
  {CT_PRODUCTION_IMU_ADDR, CT_PRODUCTION_IMU_LEN,
   offsetof(icm_realtime_snapshot_t, production_imu)},
#if ICM_CT_DEBUG_DIAGNOSTICS
  {CT_ORIENTATION_DIAG_ADDR, CT_ORIENTATION_DIAG_LEN,
   offsetof(icm_realtime_snapshot_t, orientation_diag)},
#endif
};

enum {
  ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT =
      sizeof(realtime_snapshot_segment_layout) /
      sizeof(realtime_snapshot_segment_layout[0])
};

/* A direct or contiguous indirect range backed entirely by one published
 * sample. Mixed, inaccessible and callback-backed ranges use normal CT reads. */
static inline bool icm_snapshot_capture_offset(const dxl_control_table_t *ct,
                                               uint16_t address, uint16_t length,
                                               size_t *offset)
{
  if (!dxl_ct_can_read(ct, address, length) || length == 0u) return false;
  if (dxl_ct_range_overlaps_indirect_data(ct, address, length) &&
      !dxl_ct_indirect_data_contiguous_source(ct, address, length, &address)) {
    return false;
  }
  for (size_t i = 0; i < ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT; ++i) {
    const cyclo_ct_snapshot_segment_layout_t *field = &realtime_snapshot_segment_layout[i];
    if (address >= field->address &&
        (uint32_t)address + length <= (uint32_t)field->address + field->length) {
      /* Hardware Error includes faults latched independently of IMU publication. */
      if (field->address == ICM_CT_HW_ERROR) return false;
      *offset = field->data_offset + address - field->address;
      return true;
    }
  }
  return false;
}

/* These three fields are adjacent on both sides. Keep separate descriptors
 * for fast reads, but copy the complete range once when mirroring a sample. */
static inline void icm_realtime_snapshot_copy_to_ct(
    const icm_realtime_snapshot_t *snapshot, uint8_t ct[ICM_CT_SIZE], uint8_t sticky)
{
  static_assert(CT_PRIMARY_IMU_ADDR + CT_PRIMARY_IMU_LEN == CT_SENSOR_DIAG_ADDR &&
                 CT_SENSOR_DIAG_ADDR + CT_SENSOR_DIAG_LEN == CT_GYRO_CAL_ADDR,
                 "Mirrored CT ranges must be adjacent");
  static_assert(offsetof(icm_realtime_snapshot_t, primary_imu) + CT_PRIMARY_IMU_LEN ==
                 offsetof(icm_realtime_snapshot_t, sensor_diag) &&
                 offsetof(icm_realtime_snapshot_t, sensor_diag) + CT_SENSOR_DIAG_LEN ==
                 offsetof(icm_realtime_snapshot_t, gyro_cal),
                 "Snapshot ranges must be adjacent");
  static_assert(ICM_CT_HW_ERROR < ICM_CT_SIZE &&
                 CT_GYRO_CAL_ADDR + CT_GYRO_CAL_LEN <= ICM_CT_SIZE &&
                 CT_PRODUCTION_IMU_ADDR + CT_PRODUCTION_IMU_LEN <= ICM_CT_SIZE &&
                 ICM_CT_RAW_NATIVE_END <= ICM_CT_SIZE, "CT mirror exceeds table");
  ct[ICM_CT_HW_ERROR] = snapshot->hw_error | sticky;
  memcpy(ct + ICM_CT_RAW_NATIVE_BASE, snapshot->raw_native, sizeof(snapshot->raw_native));
  memcpy(ct + CT_PRIMARY_IMU_ADDR,
         (const uint8_t *)snapshot + offsetof(icm_realtime_snapshot_t, primary_imu),
         CT_PRIMARY_IMU_LEN + CT_SENSOR_DIAG_LEN + CT_GYRO_CAL_LEN);
  memcpy(ct + CT_PRODUCTION_IMU_ADDR, snapshot->production_imu, sizeof(snapshot->production_imu));
#if ICM_CT_DEBUG_DIAGNOSTICS
  static_assert(CT_ORIENTATION_DIAG_ADDR + CT_ORIENTATION_DIAG_LEN <= ICM_CT_SIZE,
                 "Diagnostic mirror exceeds table");
  memcpy(ct + CT_ORIENTATION_DIAG_ADDR, snapshot->orientation_diag, sizeof(snapshot->orientation_diag));
#endif
}

/* Foreground owns both the active bank and the read gate. A delayed copy
 * must preserve faults latched after this sample was packed. */
static inline bool icm_realtime_snapshot_flush_ct(
    cyclo_ct_publish_gate_t *gate, const icm_realtime_snapshot_t *snapshot,
    uint8_t ct[ICM_CT_SIZE])
{
  if (!cyclo_ct_publish_gate_can_publish(gate)) {
    return false;
  }
  const uint8_t sticky = ct[ICM_CT_HW_ERROR] & (ICM_HW_ERR_PERSISTENCE | ICM_HW_ERR_CONTROL_SERVICE);
  icm_realtime_snapshot_copy_to_ct(snapshot, ct, sticky);
  (void)cyclo_ct_publish_gate_note_publish(gate);
  return true;
}

/* A configured Optimized Sync Read can consume the currently published table. */
dxl_dispatch_decision_t icm_dxl_realtime_dispatch_policy(
    dxl_slave_t *slave, dxl_dispatch_context_t context, uint8_t packet_id,
    uint8_t instruction, const uint8_t *packet, uint16_t packet_length,
    uint16_t total_length, void *user_data);

static inline bool icm_dxl_sample_can_service_chain(const dxl_slave_t *slave)
{
  return dxl_slave_is_deferred_fast(slave) && !dxl_slave_has_pending_status(slave);
}

#endif
