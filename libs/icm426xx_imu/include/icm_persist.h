#ifndef ICM_PERSIST_H
#define ICM_PERSIST_H

#include <stdbool.h>
#include <stdint.h>

#include "cyclo_persist_runtime.h"

typedef enum {
    ICM_MOUNT_ALIGNMENT_SOURCE_NONE = 0,
    ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL = 1,
    ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL = 2,
    ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL = 3
} icm_mount_alignment_source_t;

typedef enum {
    ICM_CAL_SOURCE_NONE = 0,
    ICM_CAL_SOURCE_ACTIVE_EEPROM = 1,
    ICM_CAL_SOURCE_RETAINED = 2
} icm_calibration_source_t;

typedef struct {
    uint8_t id;
    uint8_t baud_rate;
    uint8_t return_delay;
    uint8_t status_return_level;
    bool gyro_cal_valid;
    uint8_t gyro_cal_source;
    uint16_t gyro_cal_saved_version;
    int32_t gyro_bias_q20[3];
    bool accel_cal_valid;
    uint8_t accel_cal_source;
    uint8_t accel_cal_pose_mask;
    uint16_t accel_cal_saved_version;
    int32_t accel_bias_q20[3];
    int32_t accel_scale_q20[3];
    bool mount_alignment_valid;
    uint8_t mount_alignment_source;
    uint16_t mount_alignment_saved_version;
    uint32_t mount_board_transform_id;
    int32_t mount_q_robot_from_board_q30[4];
    /*
     * A level-derived alignment is meaningful only with the exact
     * accelerometer calibration used to observe gravity. Manual alignment is
     * independent and keeps these provenance fields zero.
     */
    uint16_t mount_accel_cal_saved_version;
    uint8_t mount_accel_cal_pose_mask;
    int32_t mount_accel_bias_q20[3];
    int32_t mount_accel_scale_q20[3];
    bool manual_trim_valid;
    uint16_t manual_trim_saved_version;
    uint32_t manual_trim_board_transform_id;
    int32_t manual_trim_q_robot_from_base_q30[4];
    uint8_t manual_trim_base_source;
    uint16_t manual_trim_base_saved_version;
    int32_t manual_trim_base_q_robot_from_board_q30[4];
} icm_persist_params_t;

typedef enum {
    ICM_PERSIST_CAL_SAVE_OK = 0,
    ICM_PERSIST_CAL_SAVE_NOT_READY,
    ICM_PERSIST_CAL_SAVE_INVALID_RECORD,
    ICM_PERSIST_CAL_SAVE_WRITE_FAILED,
    ICM_PERSIST_CAL_SAVE_WRITE_FAILED_QUARANTINED,
    ICM_PERSIST_CAL_SAVE_READBACK_FAILED,
    ICM_PERSIST_CAL_SAVE_READBACK_LENGTH_MISMATCH,
    ICM_PERSIST_CAL_SAVE_READBACK_SEMANTIC_INVALID,
    ICM_PERSIST_CAL_SAVE_READBACK_DATA_MISMATCH,
    ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED
} icm_persist_calibration_save_result_t;

typedef struct {
    bool eeprom_ready;
    cyclo_persist_dxl_result_t common_load_result;
    cyclo_persist_dxl_result_t common_save_result;
    cyclo_persist_dxl_result_t common_save_initial_result;
    cyclo_persist_dxl_fields_t durable_common_fields;
    uint32_t common_generation;
    bool durable_common_fields_valid;
    bool legacy_migration_attempted;
    bool legacy_migration_failed;
    bool redundancy_repair_attempted;
    bool redundancy_repair_failed;
    bool storage_anomaly_latched;
    bool outcome_unknown_latched;
    bool auxiliary_save_failed;
    bool namespace_reset_failed;
    bool eeprom_scan_anomaly;
    bool gyro_calibration_record_present;
    bool gyro_calibration_rejected;
    bool accel_calibration_record_present;
    bool accel_calibration_rejected;
    bool mount_alignment_record_present;
    bool mount_alignment_rejected;
    bool mount_alignment_dependency_mismatch;
    bool manual_trim_record_present;
    bool manual_trim_rejected;
    bool manual_trim_dependency_mismatch;
    bool calibration_restore_incomplete;
} icm_persist_storage_status_t;

typedef enum {
    ICM_CAL_BACKUP_OK = 0,
    ICM_CAL_BACKUP_NOT_READY,
    ICM_CAL_BACKUP_NOT_FOUND,
    ICM_CAL_BACKUP_INVALID,
    ICM_CAL_BACKUP_WRONG_DEVICE,
    ICM_CAL_BACKUP_WRITE_FAILED,
    ICM_CAL_BACKUP_VERIFY_FAILED
} icm_cal_backup_result_t;

typedef struct {
    uint32_t generation;
    uint32_t board_transform_id;
    uint32_t crc32;
    uint8_t uid[12];
    uint16_t firmware_version;
    uint8_t components; /* gyro=1, accel=2, optional mount=4, optional trim=8 */
} icm_cal_backup_info_t;

/* Maintenance only: foreground, serialized with other EEPROM users. Save reads
 * durable coefficients, never a RAM candidate. Restore does not change live
 * state or reboot; a later explicit reboot loads the restored records. */
icm_cal_backup_result_t icm_persist_cal_backup_info(
    const uint8_t uid[12], icm_cal_backup_info_t *info);
icm_cal_backup_result_t icm_persist_cal_backup_save(
    const uint8_t uid[12], uint16_t firmware_version);
icm_cal_backup_result_t icm_persist_cal_backup_restore(const uint8_t uid[12]);
icm_cal_backup_result_t icm_persist_cal_backup_clear(void);
/* Startup-only; migrate a valid legacy backup without deleting the source. */
icm_cal_backup_result_t icm_persist_cal_backup_migrate(const uint8_t uid[12]);

void icm_persist_defaults(icm_persist_params_t *params);
bool icm_persist_load(icm_persist_params_t *params);
/* REV07 startup only. Read-only fallback for absent sensor records; never
 * replaces valid active records, rejected records or an interrupted restore.
 * Optional mount/trim are loaded only from active EEPROM, not the backup. */
bool icm_persist_load_with_sensor_backup(icm_persist_params_t *params,
                                         const uint8_t uid[12]);
bool icm_persist_save(const icm_persist_params_t *params);
void icm_persist_get_storage_status(icm_persist_storage_status_t *status);
/*
 * Checked saves succeed only after exact, semantically valid readback.
 * A post-write verification failure quarantines the key with a tombstone.
 * Checked clears likewise succeed only when readback proves the key absent;
 * their result uses the same transaction-result enum and returns only OK,
 * NOT_READY, or INVALIDATION_FAILED.
 */
icm_persist_calibration_save_result_t
icm_persist_save_gyro_calibration_checked(const icm_persist_params_t *params);
bool icm_persist_save_gyro_calibration(const icm_persist_params_t *params);
icm_persist_calibration_save_result_t
icm_persist_clear_gyro_calibration_checked(void);
bool icm_persist_clear_gyro_calibration(void);
icm_persist_calibration_save_result_t
icm_persist_save_accel_calibration_checked(const icm_persist_params_t *params);
bool icm_persist_save_accel_calibration(const icm_persist_params_t *params);
icm_persist_calibration_save_result_t
icm_persist_clear_accel_calibration_checked(void);
bool icm_persist_clear_accel_calibration(void);
icm_persist_calibration_save_result_t
icm_persist_save_mount_alignment_checked(const icm_persist_params_t *params);
bool icm_persist_save_mount_alignment(const icm_persist_params_t *params);
icm_persist_calibration_save_result_t
icm_persist_clear_mount_alignment_checked(void);
bool icm_persist_clear_mount_alignment(void);
icm_persist_calibration_save_result_t
icm_persist_save_manual_trim_checked(const icm_persist_params_t *params);
bool icm_persist_save_manual_trim(const icm_persist_params_t *params);
icm_persist_calibration_save_result_t
icm_persist_clear_manual_trim_checked(void);
bool icm_persist_clear_manual_trim(void);
bool icm_persist_factory_reset(const icm_persist_params_t *defaults);

#endif
