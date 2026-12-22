#include "icm_persist.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "cyclo_persist_runtime.h"
#include "icm_board_profile.h"
/* The application supplies its control-table defaults and supported rates. */
#include "icm_dxl_ct.h"
#include "icm_eeprom_keys.h"
#include "icm_stm32_eeprom_port.h"
#include "imu_accel_calibration.h"
#include "imu_gyro_calibration.h"
#include "imu_math_route.h"
#include "stm32_eeprom_verified.h"
#if ICM_PERSIST_DEDICATED_BACKUP
#include "retained_storage.h"
extern retained_store_t ICM_Retained_Backup_Store(void);
#endif

#define ICM_ACCEL_CAL_MAGIC 0x41434331u
#define ICM_ACCEL_CAL_VERSION 1u
#define ICM_ACCEL_CAL_Q20_ONE 1048576
#define ICM_ACCEL_CAL_BIAS_Q20_MAX \
    ((int32_t)(IMU_ACCEL_CAL_MAX_ABS_BIAS_G * (float)ICM_ACCEL_CAL_Q20_ONE))
#define ICM_ACCEL_CAL_SCALE_Q20_MIN (ICM_ACCEL_CAL_Q20_ONE / 2)
#define ICM_ACCEL_CAL_SCALE_Q20_MAX ((ICM_ACCEL_CAL_Q20_ONE * 3) / 2)
#define ICM_GYRO_CAL_MAGIC 0x47595231u
#define ICM_GYRO_CAL_VERSION 1u
#define ICM_CAL_Q20_SCALE 1048576.0f
#define ICM_MOUNT_ALIGNMENT_MAGIC UINT32_C(0x31544e4d)
#define ICM_MOUNT_ALIGNMENT_VERSION_V1 UINT16_C(1)
#define ICM_MOUNT_ALIGNMENT_VERSION UINT16_C(2)
#define ICM_MOUNT_ALIGNMENT_Q30_ONE INT32_C(1073741824)
#define ICM_MOUNT_ALIGNMENT_FLAG_ACCEL_DEPENDENCY UINT8_C(0x01)
#define ICM_MANUAL_TRIM_MAGIC UINT32_C(0x314d5254)
#define ICM_MANUAL_TRIM_VERSION UINT16_C(1)
#define ICM_MANUAL_TRIM_MAX_AXIS_RAD (0.17453292519943295769f)
#define ICM_MANUAL_TRIM_ZERO_YAW_TOLERANCE_RAD (0.0001f)

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    int32_t bias_q20[3];
    int32_t scale_q20[3];
    uint8_t pose_mask;
    uint8_t reserved8;
    uint16_t reserved16;
} icm_accel_cal_record_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    int32_t bias_q20[3];
} icm_gyro_cal_record_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t record_size;
    uint32_t board_transform_id;
    uint8_t source;
    uint8_t flags;
    uint16_t reserved16;
    int32_t q_robot_from_board_q30[4];
    uint16_t accel_cal_saved_version;
    uint8_t accel_cal_pose_mask;
    uint8_t reserved8;
    int32_t accel_bias_q20[3];
    int32_t accel_scale_q20[3];
    uint32_t reserved32;
} icm_mount_alignment_record_t;

_Static_assert(sizeof(icm_mount_alignment_record_t) == 64u,
               "mount-alignment persistence record must stay fixed");

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t record_size;
    uint32_t board_transform_id;
    uint8_t base_source;
    uint8_t flags;
    uint16_t base_saved_version;
    int32_t q_robot_from_base_q30[4];
    int32_t base_q_robot_from_board_q30[4];
    uint32_t reserved32;
} icm_manual_trim_record_t;

_Static_assert(sizeof(icm_manual_trim_record_t) == 52u,
               "manual-trim persistence record must stay fixed");

static bool eep_ready;
static icm_persist_storage_status_t storage_status;

static bool eeprom_scan_has_anomaly(
    const stm32_eep_scan_diagnostics_t *diagnostics)
{
    return diagnostics != NULL &&
           (diagnostics->invalid_area_header_count != 0u ||
            diagnostics->simultaneous_valid_area_count != 0u ||
            diagnostics->invalid_record_header_count != 0u ||
            diagnostics->truncated_record_count != 0u ||
            diagnostics->invalid_record_payload_count != 0u ||
            diagnostics->invalid_record_flags_count != 0u);
}

static void storage_status_reset(void)
{
    memset(&storage_status, 0, sizeof(storage_status));
    storage_status.common_load_result = CYCLO_PERSIST_DXL_RESULT_INVALID;
    storage_status.common_save_result = CYCLO_PERSIST_DXL_RESULT_INVALID;
    storage_status.common_save_initial_result =
        CYCLO_PERSIST_DXL_RESULT_INVALID;
}

static void storage_status_record_commit(
    const cyclo_persist_dxl_commit_report_t *report)
{
    if (report == NULL) {
        storage_status.common_save_result =
            CYCLO_PERSIST_DXL_RESULT_OUTCOME_UNKNOWN;
        storage_status.common_save_initial_result =
            CYCLO_PERSIST_DXL_RESULT_INVALID;
        storage_status.durable_common_fields_valid = false;
        storage_status.storage_anomaly_latched = true;
        storage_status.outcome_unknown_latched = true;
        return;
    }

    storage_status.common_save_result = report->result;
    storage_status.common_save_initial_result = report->initial_result;
    storage_status.common_generation = report->generation;
    storage_status.durable_common_fields = report->durable_fields;
    storage_status.durable_common_fields_valid =
        report->durable_fields_valid;
    if (report->initial_result == CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED ||
        report->initial_result == CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED ||
        report->result == CYCLO_PERSIST_DXL_RESULT_COMMITTED_RECOVERED ||
        report->result == CYCLO_PERSIST_DXL_RESULT_PREVIOUS_RETAINED ||
        report->result == CYCLO_PERSIST_DXL_RESULT_OUTCOME_UNKNOWN) {
        storage_status.storage_anomaly_latched = true;
    }
    if (report->result == CYCLO_PERSIST_DXL_RESULT_OUTCOME_UNKNOWN) {
        storage_status.outcome_unknown_latched = true;
    }
}

static uint8_t sanitize_common_baud(uint8_t value, uint8_t default_value, void *user)
{
    (void)user;
    return cyclo_dxl_baud_sanitize_index(value,
                                         default_value,
                                         ICM_DXL_BAUD_SUPPORTED_MASK);
}


static bool accel_cal_record_valid(const icm_accel_cal_record_t *record)
{
    if (record == NULL ||
        record->magic != ICM_ACCEL_CAL_MAGIC ||
        record->version != ICM_ACCEL_CAL_VERSION ||
        record->pose_mask != IMU_ACCEL_CAL_POSE_MASK_ALL) {
        return false;
    }

    for (uint8_t i = 0u; i < 3u; i++) {
        if (record->bias_q20[i] < -ICM_ACCEL_CAL_BIAS_Q20_MAX ||
            record->bias_q20[i] > ICM_ACCEL_CAL_BIAS_Q20_MAX ||
            record->scale_q20[i] < ICM_ACCEL_CAL_SCALE_Q20_MIN ||
            record->scale_q20[i] > ICM_ACCEL_CAL_SCALE_Q20_MAX) {
            return false;
        }
    }

    return true;
}

static bool gyro_cal_record_valid(const icm_gyro_cal_record_t *record)
{
    const float restore_max_norm =
        IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S +
        IMU_GYRO_CAL_Q20_RESTORE_NORM_TOLERANCE_RAD_S;
    float bias_rad_s[3];
    float norm_squared = 0.0f;

    if (record == NULL ||
        record->magic != ICM_GYRO_CAL_MAGIC ||
        record->version != ICM_GYRO_CAL_VERSION) {
        return false;
    }

    for (uint8_t i = 0u; i < 3u; i++) {
        bias_rad_s[i] =
            (float)record->bias_q20[i] / ICM_CAL_Q20_SCALE;
        if (!isfinite(bias_rad_s[i]) ||
            fabsf(bias_rad_s[i]) > restore_max_norm) {
            return false;
        }
        norm_squared += bias_rad_s[i] * bias_rad_s[i];
    }

    /*
     * Match the exact restoration admission envelope used by
     * imu_gyro_calibration_set_bias(). Values in the documented Q20 rounding
     * allowance are normalized inward by that routine before use.
     */
    return isfinite(norm_squared) &&
           norm_squared <= restore_max_norm * restore_max_norm;
}

static bool q30_quaternion_is_canonical_and_unit(const int32_t q[4])
{
    const uint64_t target_norm_squared = UINT64_C(1) << 60;
    const uint64_t minimum_norm_squared =
        (target_norm_squared / UINT64_C(100)) * UINT64_C(98);
    const uint64_t maximum_norm_squared =
        (target_norm_squared / UINT64_C(100)) * UINT64_C(102);
    uint64_t norm_squared = 0u;
    bool first_nonzero_seen = false;

    if (q == NULL || q[0] < 0) {
        return false;
    }
    for (uint8_t i = 0u; i < 4u; i++) {
        const int64_t component = q[i];
        const uint64_t magnitude =
            (component < 0) ? (uint64_t)(-component) :
                              (uint64_t)component;

        if (magnitude > (uint64_t)ICM_MOUNT_ALIGNMENT_Q30_ONE) {
            return false;
        }
        norm_squared += magnitude * magnitude;
    }

    /*
     * q and -q represent the same rotation. Require one representation so
     * exact EEPROM readback, change detection, and fleet diagnostics remain
     * deterministic, including the 180-degree (w == 0) case.
     */
    if (q[0] == 0) {
        for (uint8_t i = 1u; i < 4u; i++) {
            if (!first_nonzero_seen && q[i] != 0) {
                first_nonzero_seen = true;
                if (q[i] < 0) {
                    return false;
                }
            }
        }
    }
    return first_nonzero_seen || q[0] != 0 ?
           norm_squared >= minimum_norm_squared &&
               norm_squared <= maximum_norm_squared :
           false;
}

static bool mount_accel_dependency_valid(
    const icm_mount_alignment_record_t *record)
{
    icm_accel_cal_record_t dependency;

    if (record == NULL) {
        return false;
    }
    memset(&dependency, 0, sizeof(dependency));
    dependency.magic = ICM_ACCEL_CAL_MAGIC;
    dependency.version = record->accel_cal_saved_version;
    dependency.pose_mask = record->accel_cal_pose_mask;
    memcpy(dependency.bias_q20,
           record->accel_bias_q20,
           sizeof(dependency.bias_q20));
    memcpy(dependency.scale_q20,
           record->accel_scale_q20,
           sizeof(dependency.scale_q20));
    return accel_cal_record_valid(&dependency);
}

static bool mount_alignment_record_valid(
    const icm_mount_alignment_record_t *record)
{
    bool provenance_is_zero;

    if (record == NULL ||
        record->magic != ICM_MOUNT_ALIGNMENT_MAGIC ||
        (record->version != ICM_MOUNT_ALIGNMENT_VERSION_V1 &&
         record->version != ICM_MOUNT_ALIGNMENT_VERSION) ||
        record->record_size != sizeof(*record) ||
        record->board_transform_id == 0u ||
        record->reserved16 != 0u ||
        record->reserved8 != 0u ||
        record->reserved32 != 0u ||
        !q30_quaternion_is_canonical_and_unit(
            record->q_robot_from_board_q30)) {
        return false;
    }

    provenance_is_zero =
        record->accel_cal_saved_version == 0u &&
        record->accel_cal_pose_mask == 0u;
    for (uint8_t i = 0u; i < 3u; i++) {
        provenance_is_zero =
            provenance_is_zero &&
            record->accel_bias_q20[i] == 0 &&
            record->accel_scale_q20[i] == 0;
    }

    if (record->source == ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL ||
        (record->version == ICM_MOUNT_ALIGNMENT_VERSION &&
         record->source ==
             ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL)) {
        return record->flags ==
                   ICM_MOUNT_ALIGNMENT_FLAG_ACCEL_DEPENDENCY &&
               mount_accel_dependency_valid(record);
    }
    if (record->source == ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL) {
        return record->flags == 0u && provenance_is_zero;
    }
    return false;
}

static bool mount_dependency_matches_loaded_accel(
    const icm_mount_alignment_record_t *record,
    const icm_persist_params_t *params)
{
    if (record == NULL || params == NULL) {
        return false;
    }
    if (record->source == ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL) {
        return true;
    }
    return params->accel_cal_valid &&
           params->accel_cal_saved_version ==
               record->accel_cal_saved_version &&
           params->accel_cal_pose_mask ==
               record->accel_cal_pose_mask &&
           memcmp(params->accel_bias_q20,
                  record->accel_bias_q20,
                  sizeof(record->accel_bias_q20)) == 0 &&
           memcmp(params->accel_scale_q20,
                  record->accel_scale_q20,
                  sizeof(record->accel_scale_q20)) == 0;
}

static bool manual_trim_quaternion_valid(const int32_t q[4])
{
    float normalized[4];
    float norm;
    float roll;
    float pitch;
    float yaw;
    float sin_pitch;

    if (!q30_quaternion_is_canonical_and_unit(q)) {
        return false;
    }
    norm = sqrtf(
        (float)q[0] * (float)q[0] +
        (float)q[1] * (float)q[1] +
        (float)q[2] * (float)q[2] +
        (float)q[3] * (float)q[3]);
    if (!isfinite(norm) || norm <= 0.0f) {
        return false;
    }
    for (uint8_t i = 0u; i < 4u; ++i) {
        normalized[i] = (float)q[i] / norm;
    }
    if (!imu_math_atan2_finite(
            2.0f * (normalized[0] * normalized[1] +
                    normalized[2] * normalized[3]),
            1.0f - 2.0f *
                (normalized[1] * normalized[1] +
                 normalized[2] * normalized[2]),
            &roll)) {
        return false;
    }
    sin_pitch =
        2.0f * (normalized[0] * normalized[2] -
                normalized[3] * normalized[1]);
    if (sin_pitch > 1.0f) {
        sin_pitch = 1.0f;
    } else if (sin_pitch < -1.0f) {
        sin_pitch = -1.0f;
    }
    if (!imu_math_asin_unit(sin_pitch, &pitch) ||
        !imu_math_atan2_finite(
            2.0f * (normalized[0] * normalized[3] +
                    normalized[1] * normalized[2]),
            1.0f - 2.0f *
                (normalized[2] * normalized[2] +
                 normalized[3] * normalized[3]),
            &yaw)) {
        return false;
    }
    return isfinite(roll) && isfinite(pitch) && isfinite(yaw) &&
           fabsf(roll) <= ICM_MANUAL_TRIM_MAX_AXIS_RAD &&
           fabsf(pitch) <= ICM_MANUAL_TRIM_MAX_AXIS_RAD &&
           fabsf(yaw) <= ICM_MANUAL_TRIM_ZERO_YAW_TOLERANCE_RAD;
}

static bool manual_trim_base_source_valid(uint8_t source)
{
    return source == ICM_MOUNT_ALIGNMENT_SOURCE_NONE ||
           source == ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL ||
           source == ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL ||
           source == ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL;
}

static bool manual_trim_record_valid(
    const icm_manual_trim_record_t *record)
{
    if (record == NULL ||
        record->magic != ICM_MANUAL_TRIM_MAGIC ||
        record->version != ICM_MANUAL_TRIM_VERSION ||
        record->record_size != sizeof(*record) ||
        record->board_transform_id == 0u ||
        record->flags != 0u ||
        record->reserved32 != 0u ||
        !manual_trim_base_source_valid(record->base_source) ||
        !manual_trim_quaternion_valid(
            record->q_robot_from_base_q30) ||
        !q30_quaternion_is_canonical_and_unit(
            record->base_q_robot_from_board_q30)) {
        return false;
    }
    if (record->base_source ==
        ICM_MOUNT_ALIGNMENT_SOURCE_NONE) {
        return record->base_saved_version == 0u &&
               record->base_q_robot_from_board_q30[0] ==
                   ICM_MOUNT_ALIGNMENT_Q30_ONE &&
               record->base_q_robot_from_board_q30[1] == 0 &&
               record->base_q_robot_from_board_q30[2] == 0 &&
               record->base_q_robot_from_board_q30[3] == 0;
    }
    return record->base_saved_version ==
               ICM_MOUNT_ALIGNMENT_VERSION_V1 ||
           record->base_saved_version ==
               ICM_MOUNT_ALIGNMENT_VERSION;
}

static bool manual_trim_dependency_matches_base(
    const icm_manual_trim_record_t *record,
    const icm_persist_params_t *params)
{
    if (record == NULL || params == NULL ||
        record->board_transform_id !=
            ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID) {
        return false;
    }
    if (!params->mount_alignment_valid) {
        return record->base_source ==
                   ICM_MOUNT_ALIGNMENT_SOURCE_NONE &&
               record->base_saved_version == 0u &&
               record->base_q_robot_from_board_q30[0] ==
                   ICM_MOUNT_ALIGNMENT_Q30_ONE &&
               record->base_q_robot_from_board_q30[1] == 0 &&
               record->base_q_robot_from_board_q30[2] == 0 &&
               record->base_q_robot_from_board_q30[3] == 0;
    }
    return record->base_source ==
               params->mount_alignment_source &&
           record->base_saved_version ==
               params->mount_alignment_saved_version &&
           memcmp(record->base_q_robot_from_board_q30,
                  params->mount_q_robot_from_board_q30,
                  sizeof(record->base_q_robot_from_board_q30)) == 0;
}

/*
 * A put can report success before a subsequent read exposes a silent program,
 * cache, or lookup failure. Append a tombstone so a reboot cannot accept that
 * unverified record. The outer EEPROM layer CRC-protects the tombstone itself.
 */
static bool invalidate_unverified_calibration(uint16_t key)
{
    uint8_t probe[sizeof(icm_mount_alignment_record_t)];
    uint16_t actual_len = 0u;

    /*
     * The flash HAL can report failure after the tombstone crossed its
     * physical commit point. Reconcile the durable postcondition instead of
     * trusting the transport result alone: absence is success, while any
     * surviving payload (including an oversized one) is failure.
     */
    (void)stm32_eep_delete(STM32_EEP_NS_ICM, key);

    memset(&probe, 0, sizeof(probe));
    return !stm32_eep_get(STM32_EEP_NS_ICM,
                          key,
                          &probe,
                          sizeof(probe),
                          &actual_len) &&
           actual_len == 0u;
}

static icm_persist_calibration_save_result_t
invalidate_after_verification_failure(
    uint16_t key,
    icm_persist_calibration_save_result_t verification_result)
{
    if (!invalidate_unverified_calibration(key)) {
        return ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED;
    }
    return verification_result;
}

typedef bool (*icm_persist_record_validator_t)(const void *record);

static bool gyro_cal_record_valid_generic(const void *record)
{
    return gyro_cal_record_valid(
        (const icm_gyro_cal_record_t *)record);
}

static bool accel_cal_record_valid_generic(const void *record)
{
    return accel_cal_record_valid(
        (const icm_accel_cal_record_t *)record);
}

static bool mount_alignment_record_valid_generic(const void *record)
{
    return mount_alignment_record_valid(
        (const icm_mount_alignment_record_t *)record);
}

static bool manual_trim_record_valid_generic(const void *record)
{
    return manual_trim_record_valid(
        (const icm_manual_trim_record_t *)record);
}

/*
 * Configuration records all use the same fail-closed durability transaction:
 * program, read back exact length/content/semantics, and tombstone anything
 * that cannot be proven durable. Keep one non-inlined implementation so
 * adding a new record type cannot silently drift from that contract and so
 * the production image does not carry three copies of the control flow.
 */
static __attribute__((noinline))
icm_persist_calibration_save_result_t save_record_checked(
    uint16_t key,
    const void *record,
    void *readback,
    uint16_t record_size,
    bool skip_exact_unchanged,
    icm_persist_record_validator_t validator)
{
    uint8_t previous[sizeof(icm_mount_alignment_record_t)];
    uint16_t previous_len = 0u;
    bool previous_read;
    bool previous_valid;
    bool previous_absent;
    icm_persist_calibration_save_result_t verification_result;

    if (record == NULL || readback == NULL ||
        record_size == 0u ||
        record_size > sizeof(previous) ||
        validator == NULL) {
        return ICM_PERSIST_CAL_SAVE_INVALID_RECORD;
    }

    memset(previous, 0, sizeof(previous));
    previous_read = stm32_eep_get(STM32_EEP_NS_ICM,
                                  key,
                                  previous,
                                  record_size,
                                  &previous_len);
    previous_valid = previous_read &&
                     previous_len == record_size &&
                     validator(previous);
    previous_absent = !previous_read && previous_len == 0u;
    if (skip_exact_unchanged &&
        previous_valid &&
        memcmp(previous, record, record_size) == 0) {
        return ICM_PERSIST_CAL_SAVE_OK;
    }

    const stm32_eep_verification_t result = stm32_eep_put_verified(
        STM32_EEP_NS_ICM, key, record, record_size, readback);
    if (result.matched && validator(readback)) {
        return ICM_PERSIST_CAL_SAVE_OK;
    }

    if (!result.write_ok) {
        const bool previous_retained =
            previous_valid &&
            result.read_ok &&
            result.length == record_size &&
            validator(readback) &&
            memcmp(readback, previous, record_size) == 0;
        const bool absence_retained =
            previous_absent && !result.read_ok && result.length == 0u;

        if (previous_retained || absence_retained) {
            return ICM_PERSIST_CAL_SAVE_WRITE_FAILED;
        }
        return invalidate_after_verification_failure(
            key,
            ICM_PERSIST_CAL_SAVE_WRITE_FAILED_QUARANTINED);
    }

    if (!result.read_ok) {
        verification_result =
            ICM_PERSIST_CAL_SAVE_READBACK_FAILED;
    } else if (result.length != record_size) {
        verification_result =
            ICM_PERSIST_CAL_SAVE_READBACK_LENGTH_MISMATCH;
    } else if (!validator(readback)) {
        verification_result =
            ICM_PERSIST_CAL_SAVE_READBACK_SEMANTIC_INVALID;
    } else {
        verification_result =
            ICM_PERSIST_CAL_SAVE_READBACK_DATA_MISMATCH;
    }
    return invalidate_after_verification_failure(
        key, verification_result);
}

static bool load_gyro_calibration(icm_persist_params_t *params)
{
    icm_gyro_cal_record_t record;
    uint16_t actual_len = 0u;

    memset(&record, 0, sizeof(record));
    if (!stm32_eep_get(STM32_EEP_NS_ICM,
                       STM32_EEP_ICM_GYRO_CALIBRATION,
                       &record,
                       sizeof(record),
                       &actual_len)) {
        if (actual_len != 0u) {
            storage_status.gyro_calibration_record_present = true;
            storage_status.gyro_calibration_rejected = true;
            storage_status.storage_anomaly_latched = true;
        }
        return false;
    }

    storage_status.gyro_calibration_record_present = true;
    if (actual_len != sizeof(record) ||
        !gyro_cal_record_valid(&record)) {
        storage_status.gyro_calibration_rejected = true;
        storage_status.storage_anomaly_latched = true;
        return false;
    }

    params->gyro_cal_valid = true;
    params->gyro_cal_source = ICM_CAL_SOURCE_ACTIVE_EEPROM;
    params->gyro_cal_saved_version = record.version;
    memcpy(params->gyro_bias_q20, record.bias_q20, sizeof(params->gyro_bias_q20));
    return true;
}

static bool load_accel_calibration(icm_persist_params_t *params)
{
    icm_accel_cal_record_t record;
    uint16_t actual_len = 0u;

    memset(&record, 0, sizeof(record));
    if (!stm32_eep_get(STM32_EEP_NS_ICM,
                       STM32_EEP_ICM_ACCEL_CALIBRATION,
                       &record,
                       sizeof(record),
                       &actual_len)) {
        if (actual_len != 0u) {
            storage_status.accel_calibration_record_present = true;
            storage_status.accel_calibration_rejected = true;
            storage_status.storage_anomaly_latched = true;
        }
        return false;
    }

    storage_status.accel_calibration_record_present = true;
    if (actual_len != sizeof(record) ||
        !accel_cal_record_valid(&record)) {
        storage_status.accel_calibration_rejected = true;
        storage_status.storage_anomaly_latched = true;
        return false;
    }

    params->accel_cal_valid = true;
    params->accel_cal_source = ICM_CAL_SOURCE_ACTIVE_EEPROM;
    params->accel_cal_pose_mask = record.pose_mask;
    params->accel_cal_saved_version = record.version;
    memcpy(params->accel_bias_q20, record.bias_q20, sizeof(params->accel_bias_q20));
    memcpy(params->accel_scale_q20, record.scale_q20, sizeof(params->accel_scale_q20));
    return true;
}

static bool load_mount_alignment(icm_persist_params_t *params)
{
    icm_mount_alignment_record_t record;
    uint16_t actual_len = 0u;

    memset(&record, 0, sizeof(record));
    if (!stm32_eep_get(STM32_EEP_NS_ICM,
                       STM32_EEP_ICM_MOUNT_ALIGNMENT,
                       &record,
                       sizeof(record),
                       &actual_len)) {
        /*
         * stm32_eep_get() reports the stored payload length before rejecting
         * an undersized output buffer.  Distinguish that malformed,
         * oversized record from a genuinely absent key so mount alignment can
         * never fall back to identity without visible fault evidence.
         */
        if (actual_len != 0u) {
            storage_status.mount_alignment_record_present = true;
            storage_status.mount_alignment_rejected = true;
            storage_status.storage_anomaly_latched = true;
        }
        return false;
    }

    storage_status.mount_alignment_record_present = true;
    if (actual_len != sizeof(record) ||
        !mount_alignment_record_valid(&record) ||
        record.board_transform_id !=
            ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID) {
        storage_status.mount_alignment_rejected = true;
        storage_status.storage_anomaly_latched = true;
        return false;
    }
    if (!mount_dependency_matches_loaded_accel(&record, params)) {
        storage_status.mount_alignment_rejected = true;
        storage_status.mount_alignment_dependency_mismatch = true;
        storage_status.storage_anomaly_latched = true;
        return false;
    }

    params->mount_alignment_valid = true;
    params->mount_alignment_source = record.source;
    params->mount_alignment_saved_version = record.version;
    params->mount_board_transform_id = record.board_transform_id;
    memcpy(params->mount_q_robot_from_board_q30,
           record.q_robot_from_board_q30,
           sizeof(params->mount_q_robot_from_board_q30));
    params->mount_accel_cal_saved_version =
        record.accel_cal_saved_version;
    params->mount_accel_cal_pose_mask =
        record.accel_cal_pose_mask;
    memcpy(params->mount_accel_bias_q20,
           record.accel_bias_q20,
           sizeof(params->mount_accel_bias_q20));
    memcpy(params->mount_accel_scale_q20,
           record.accel_scale_q20,
           sizeof(params->mount_accel_scale_q20));
    return true;
}

static bool load_manual_trim(icm_persist_params_t *params)
{
    icm_manual_trim_record_t record;
    uint16_t actual_len = 0u;

    memset(&record, 0, sizeof(record));
    if (!stm32_eep_get(STM32_EEP_NS_ICM,
                       STM32_EEP_ICM_MANUAL_TRIM,
                       &record,
                       sizeof(record),
                       &actual_len)) {
        if (actual_len != 0u) {
            storage_status.manual_trim_record_present = true;
            storage_status.manual_trim_rejected = true;
            storage_status.storage_anomaly_latched = true;
        }
        return false;
    }

    storage_status.manual_trim_record_present = true;
    if (actual_len != sizeof(record) ||
        !manual_trim_record_valid(&record) ||
        record.board_transform_id !=
            ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID) {
        storage_status.manual_trim_rejected = true;
        storage_status.storage_anomaly_latched = true;
        return false;
    }
    if (!manual_trim_dependency_matches_base(&record, params)) {
        storage_status.manual_trim_rejected = true;
        storage_status.manual_trim_dependency_mismatch = true;
        storage_status.storage_anomaly_latched = true;
        return false;
    }

    params->manual_trim_valid = true;
    params->manual_trim_saved_version = record.version;
    params->manual_trim_board_transform_id =
        record.board_transform_id;
    memcpy(params->manual_trim_q_robot_from_base_q30,
           record.q_robot_from_base_q30,
           sizeof(params->manual_trim_q_robot_from_base_q30));
    params->manual_trim_base_source = record.base_source;
    params->manual_trim_base_saved_version =
        record.base_saved_version;
    memcpy(params->manual_trim_base_q_robot_from_board_q30,
           record.base_q_robot_from_board_q30,
           sizeof(params->manual_trim_base_q_robot_from_board_q30));
    return true;
}

void icm_persist_defaults(icm_persist_params_t *params)
{
    if (params == NULL) {
        return;
    }

    memset(params, 0, sizeof(*params));
    params->id = ICM_DXL_DEFAULT_ID;
    params->baud_rate = ICM_DXL_BAUD_DEFAULT_INDEX;
    params->return_delay = 0u;
    params->status_return_level = 2u;
    params->gyro_cal_valid = false;
    params->gyro_cal_saved_version = 0u;
    params->accel_cal_valid = false;
    params->accel_cal_pose_mask = 0u;
    params->accel_cal_saved_version = 0u;
    params->accel_scale_q20[0] = ICM_ACCEL_Q20_ONE;
    params->accel_scale_q20[1] = ICM_ACCEL_Q20_ONE;
    params->accel_scale_q20[2] = ICM_ACCEL_Q20_ONE;
    params->mount_alignment_valid = false;
    params->mount_alignment_source = ICM_MOUNT_ALIGNMENT_SOURCE_NONE;
    params->mount_alignment_saved_version = 0u;
    params->mount_board_transform_id =
        ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID;
    params->mount_q_robot_from_board_q30[0] =
        ICM_MOUNT_ALIGNMENT_Q30_ONE;
    params->manual_trim_valid = false;
    params->manual_trim_saved_version = 0u;
    params->manual_trim_board_transform_id =
        ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID;
    params->manual_trim_q_robot_from_base_q30[0] =
        ICM_MOUNT_ALIGNMENT_Q30_ONE;
    params->manual_trim_base_source =
        ICM_MOUNT_ALIGNMENT_SOURCE_NONE;
    params->manual_trim_base_saved_version = 0u;
    params->manual_trim_base_q_robot_from_board_q30[0] =
        ICM_MOUNT_ALIGNMENT_Q30_ONE;
}

static bool load_retained_sensor_calibration(icm_persist_params_t *params,
                                              const uint8_t uid[12]);
static bool block_retained_sensor_fallback(uint16_t key);

static bool persist_load(icm_persist_params_t *params, const uint8_t uid[12])
{
    bool loaded = false;
    stm32_eep_scan_diagnostics_t scan_diagnostics;
    cyclo_persist_dxl_result_t load_result;
    cyclo_persist_dxl_commit_report_t repair_report;
    cyclo_persist_dxl_fields_t fields;
    cyclo_persist_dxl_fields_t defaults;
    cyclo_persist_limits_t limits;
    uint32_t generation = 0u;

    storage_status_reset();
    if (params == NULL) {
        return false;
    }
    icm_persist_defaults(params);
    eep_ready = ICM_STM32_EEPROM_Port_Init();
    storage_status.eeprom_ready = eep_ready;
    memset(&scan_diagnostics, 0, sizeof(scan_diagnostics));
    stm32_eep_get_scan_diagnostics(&scan_diagnostics);
    storage_status.eeprom_scan_anomaly =
        eeprom_scan_has_anomaly(&scan_diagnostics);
    if (storage_status.eeprom_scan_anomaly) {
        /*
         * Keep independently CRC-valid, semantically valid last-known-good
         * keys usable while making the recovered storage state visible. A
         * global scan anomaly may belong to an unrelated key; only the
         * key-specific loaders below reject a calibration/alignment record.
         */
        storage_status.storage_anomaly_latched = true;
    }
    if (!eep_ready) {
        storage_status.storage_anomaly_latched = true;
        return false;
    }

    defaults.id = params->id;
    defaults.baud_rate = params->baud_rate;
    defaults.return_delay = params->return_delay;
    defaults.status_return_level = params->status_return_level;

    cyclo_persist_default_limits(&limits);
    limits.sanitize_baud_rate = sanitize_common_baud;
    load_result = cyclo_persist_load_common_dxl_checked(
        &fields, &defaults, &limits, &generation);
    storage_status.common_load_result = load_result;
    storage_status.common_generation = generation;
    loaded = cyclo_persist_dxl_load_result_has_value(load_result);
    params->id = fields.id;
    params->baud_rate = fields.baud_rate;
    params->return_delay = fields.return_delay;
    params->status_return_level = fields.status_return_level;

    if (load_result == CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED) {
        storage_status.legacy_migration_attempted = true;
        (void)cyclo_persist_save_common_dxl_report(&fields, &repair_report);
        storage_status_record_commit(&repair_report);
        if (!cyclo_persist_dxl_commit_result_is_success(
                repair_report.result)) {
            storage_status.legacy_migration_failed = true;
            storage_status.storage_anomaly_latched = true;
        }
    } else if (load_result == CYCLO_PERSIST_DXL_RESULT_RECOVERED) {
        storage_status.redundancy_repair_attempted = true;
        storage_status.storage_anomaly_latched = true;
        (void)cyclo_persist_save_common_dxl_report(&fields, &repair_report);
        storage_status_record_commit(&repair_report);
        if (!cyclo_persist_dxl_commit_result_is_success(
                repair_report.result)) {
            storage_status.redundancy_repair_failed = true;
        }
    } else if (load_result == CYCLO_PERSIST_DXL_RESULT_INVALID ||
               load_result == CYCLO_PERSIST_DXL_RESULT_TARGET_INVALID) {
        storage_status.storage_anomaly_latched = true;
    }

    {
        uint32_t marker;
        uint16_t length = 0u;
        const bool present = stm32_eep_get(STM32_EEP_NS_ICM,
            STM32_EEP_ICM_CAL_RESTORE_PENDING, &marker, sizeof(marker), &length);
        if (present || length != 0u) {
            /* A torn restore must never expose a mixture of calibration sets. */
            storage_status.calibration_restore_incomplete = true;
            storage_status.storage_anomaly_latched = true;
            return loaded;
        }
    }
    loaded = load_gyro_calibration(params) || loaded;
    loaded = load_accel_calibration(params) || loaded;
    if (uid != NULL) {
        loaded = load_retained_sensor_calibration(params, uid) || loaded;
    }
    loaded = load_mount_alignment(params) || loaded;
    loaded = load_manual_trim(params) || loaded;

    return loaded;
}

bool icm_persist_load(icm_persist_params_t *params)
{
    return persist_load(params, NULL);
}

bool icm_persist_load_with_sensor_backup(icm_persist_params_t *params,
                                         const uint8_t uid[12])
{
    return persist_load(params, uid);
}

bool icm_persist_save(const icm_persist_params_t *params)
{
    bool ok = true;
    cyclo_persist_dxl_commit_report_t report;
    cyclo_persist_dxl_fields_t fields;

    if (params == NULL || !eep_ready) {
        storage_status.common_save_result = CYCLO_PERSIST_DXL_RESULT_INVALID;
        storage_status.common_save_initial_result =
            CYCLO_PERSIST_DXL_RESULT_INVALID;
        storage_status.storage_anomaly_latched = true;
        return false;
    }

    fields.id = params->id;
    fields.baud_rate = sanitize_common_baud(params->baud_rate,
                                            ICM_DXL_BAUD_DEFAULT_INDEX,
                                            NULL);
    fields.return_delay = params->return_delay;
    fields.status_return_level = params->status_return_level;
    (void)cyclo_persist_save_common_dxl_report(&fields, &report);
    storage_status_record_commit(&report);
    ok = cyclo_persist_dxl_commit_result_is_success(report.result);
    if (!ok) {
        return false;
    }

    return ok;
}

void icm_persist_get_storage_status(icm_persist_storage_status_t *status)
{
    if (status != NULL) {
        *status = storage_status;
    }
}

icm_persist_calibration_save_result_t
icm_persist_save_gyro_calibration_checked(const icm_persist_params_t *params)
{
    icm_gyro_cal_record_t record;
    icm_gyro_cal_record_t readback;

    if (params == NULL || !eep_ready || storage_status.calibration_restore_incomplete ||
        !params->gyro_cal_valid) {
        return ICM_PERSIST_CAL_SAVE_NOT_READY;
    }

    memset(&record, 0, sizeof(record));
    record.magic = ICM_GYRO_CAL_MAGIC;
    record.version = ICM_GYRO_CAL_VERSION;
    memcpy(record.bias_q20, params->gyro_bias_q20, sizeof(record.bias_q20));

    if (!gyro_cal_record_valid(&record)) {
        return ICM_PERSIST_CAL_SAVE_INVALID_RECORD;
    }
    if (!block_retained_sensor_fallback(STM32_EEP_ICM_GYRO_CALIBRATION)) {
        return ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED;
    }

    return save_record_checked(
        STM32_EEP_ICM_GYRO_CALIBRATION,
        &record,
        &readback,
        (uint16_t)sizeof(record),
        true,
        gyro_cal_record_valid_generic);
}

bool icm_persist_save_gyro_calibration(const icm_persist_params_t *params)
{
    return icm_persist_save_gyro_calibration_checked(params) ==
           ICM_PERSIST_CAL_SAVE_OK;
}

icm_persist_calibration_save_result_t
icm_persist_clear_gyro_calibration_checked(void)
{
    if (!eep_ready || storage_status.calibration_restore_incomplete) {
        return ICM_PERSIST_CAL_SAVE_NOT_READY;
    }
    if (!block_retained_sensor_fallback(STM32_EEP_ICM_GYRO_CALIBRATION)) {
        return ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED;
    }

    if (!invalidate_unverified_calibration(
            STM32_EEP_ICM_GYRO_CALIBRATION)) {
        return ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED;
    }
    return ICM_PERSIST_CAL_SAVE_OK;
}

bool icm_persist_clear_gyro_calibration(void)
{
    return icm_persist_clear_gyro_calibration_checked() ==
           ICM_PERSIST_CAL_SAVE_OK;
}

icm_persist_calibration_save_result_t
icm_persist_save_accel_calibration_checked(const icm_persist_params_t *params)
{
    icm_accel_cal_record_t record;
    icm_accel_cal_record_t readback;

    if (params == NULL || !eep_ready || storage_status.calibration_restore_incomplete ||
        !params->accel_cal_valid) {
        return ICM_PERSIST_CAL_SAVE_NOT_READY;
    }

    memset(&record, 0, sizeof(record));
    record.magic = ICM_ACCEL_CAL_MAGIC;
    record.version = ICM_ACCEL_CAL_VERSION;
    memcpy(record.bias_q20, params->accel_bias_q20, sizeof(record.bias_q20));
    memcpy(record.scale_q20, params->accel_scale_q20, sizeof(record.scale_q20));
    record.pose_mask = params->accel_cal_pose_mask;

    if (!accel_cal_record_valid(&record)) {
        return ICM_PERSIST_CAL_SAVE_INVALID_RECORD;
    }
    if (!block_retained_sensor_fallback(STM32_EEP_ICM_ACCEL_CALIBRATION)) {
        return ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED;
    }

    return save_record_checked(
        STM32_EEP_ICM_ACCEL_CALIBRATION,
        &record,
        &readback,
        (uint16_t)sizeof(record),
        true,
        accel_cal_record_valid_generic);
}

bool icm_persist_save_accel_calibration(const icm_persist_params_t *params)
{
    return icm_persist_save_accel_calibration_checked(params) ==
           ICM_PERSIST_CAL_SAVE_OK;
}

icm_persist_calibration_save_result_t
icm_persist_clear_accel_calibration_checked(void)
{
    if (!eep_ready || storage_status.calibration_restore_incomplete) {
        return ICM_PERSIST_CAL_SAVE_NOT_READY;
    }
    if (!block_retained_sensor_fallback(STM32_EEP_ICM_ACCEL_CALIBRATION)) {
        return ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED;
    }

    if (!invalidate_unverified_calibration(
            STM32_EEP_ICM_ACCEL_CALIBRATION)) {
        return ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED;
    }
    return ICM_PERSIST_CAL_SAVE_OK;
}

bool icm_persist_clear_accel_calibration(void)
{
    return icm_persist_clear_accel_calibration_checked() ==
           ICM_PERSIST_CAL_SAVE_OK;
}

static bool mount_alignment_record_from_params(
    const icm_persist_params_t *params,
    icm_mount_alignment_record_t *record)
{
    if (params == NULL || record == NULL ||
        !params->mount_alignment_valid ||
        params->mount_board_transform_id !=
            ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID) {
        return false;
    }

    memset(record, 0, sizeof(*record));
    record->magic = ICM_MOUNT_ALIGNMENT_MAGIC;
    record->version = ICM_MOUNT_ALIGNMENT_VERSION;
    record->record_size = (uint16_t)sizeof(*record);
    record->board_transform_id = params->mount_board_transform_id;
    record->source = params->mount_alignment_source;
    memcpy(record->q_robot_from_board_q30,
           params->mount_q_robot_from_board_q30,
           sizeof(record->q_robot_from_board_q30));

    if (record->source == ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL ||
        record->source ==
            ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL) {
        record->flags =
            ICM_MOUNT_ALIGNMENT_FLAG_ACCEL_DEPENDENCY;
        record->accel_cal_saved_version =
            params->mount_accel_cal_saved_version;
        record->accel_cal_pose_mask =
            params->mount_accel_cal_pose_mask;
        memcpy(record->accel_bias_q20,
               params->mount_accel_bias_q20,
               sizeof(record->accel_bias_q20));
        memcpy(record->accel_scale_q20,
               params->mount_accel_scale_q20,
               sizeof(record->accel_scale_q20));
    }

    return mount_alignment_record_valid(record) &&
           mount_dependency_matches_loaded_accel(record, params);
}

icm_persist_calibration_save_result_t
icm_persist_save_mount_alignment_checked(const icm_persist_params_t *params)
{
    icm_mount_alignment_record_t record;
    icm_mount_alignment_record_t readback;

    if (params == NULL || !eep_ready || storage_status.calibration_restore_incomplete ||
        !params->mount_alignment_valid) {
        return ICM_PERSIST_CAL_SAVE_NOT_READY;
    }
    if (!mount_alignment_record_from_params(params, &record)) {
        return ICM_PERSIST_CAL_SAVE_INVALID_RECORD;
    }

    /*
     * An exact existing mount record is a flash-endurance no-op. Any
     * uncertainty in that advisory read falls through to a normal write and
     * the same mandatory verification used for every calibration record.
     */
    return save_record_checked(
        STM32_EEP_ICM_MOUNT_ALIGNMENT,
        &record,
        &readback,
        (uint16_t)sizeof(record),
        true,
        mount_alignment_record_valid_generic);
}

bool icm_persist_save_mount_alignment(
    const icm_persist_params_t *params)
{
    return icm_persist_save_mount_alignment_checked(params) ==
           ICM_PERSIST_CAL_SAVE_OK;
}

icm_persist_calibration_save_result_t
icm_persist_clear_mount_alignment_checked(void)
{
    uint8_t probe[sizeof(icm_mount_alignment_record_t)];
    uint16_t actual_len = 0u;

    if (!eep_ready || storage_status.calibration_restore_incomplete) {
        return ICM_PERSIST_CAL_SAVE_NOT_READY;
    }

    /*
     * Identity is represented by absence of the optional record.  Avoid
     * spending one append-only flash record every time an already-clear
     * identity configuration is saved.  A non-zero reported length means an
     * oversized record exists even though it did not fit in the probe, so it
     * must still be tombstoned.
     */
    memset(&probe, 0, sizeof(probe));
    if (!stm32_eep_get(STM32_EEP_NS_ICM,
                       STM32_EEP_ICM_MOUNT_ALIGNMENT,
                       &probe,
                       sizeof(probe),
                       &actual_len) &&
        actual_len == 0u) {
        return ICM_PERSIST_CAL_SAVE_OK;
    }

    if (!invalidate_unverified_calibration(
            STM32_EEP_ICM_MOUNT_ALIGNMENT)) {
        return ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED;
    }
    return ICM_PERSIST_CAL_SAVE_OK;
}

bool icm_persist_clear_mount_alignment(void)
{
    return icm_persist_clear_mount_alignment_checked() ==
           ICM_PERSIST_CAL_SAVE_OK;
}

static bool manual_trim_record_from_params(
    const icm_persist_params_t *params,
    icm_manual_trim_record_t *record)
{
    if (params == NULL || record == NULL ||
        !params->manual_trim_valid ||
        params->manual_trim_board_transform_id !=
            ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID) {
        return false;
    }

    memset(record, 0, sizeof(*record));
    record->magic = ICM_MANUAL_TRIM_MAGIC;
    record->version = ICM_MANUAL_TRIM_VERSION;
    record->record_size = (uint16_t)sizeof(*record);
    record->board_transform_id =
        params->manual_trim_board_transform_id;
    record->base_source = params->manual_trim_base_source;
    record->base_saved_version =
        params->manual_trim_base_saved_version;
    memcpy(record->q_robot_from_base_q30,
           params->manual_trim_q_robot_from_base_q30,
           sizeof(record->q_robot_from_base_q30));
    memcpy(record->base_q_robot_from_board_q30,
           params->manual_trim_base_q_robot_from_board_q30,
           sizeof(record->base_q_robot_from_board_q30));

    return manual_trim_record_valid(record) &&
           manual_trim_dependency_matches_base(record, params);
}

icm_persist_calibration_save_result_t
icm_persist_save_manual_trim_checked(
    const icm_persist_params_t *params)
{
    icm_manual_trim_record_t record;
    icm_manual_trim_record_t readback;

    if (params == NULL || !eep_ready || storage_status.calibration_restore_incomplete ||
        !params->manual_trim_valid) {
        return ICM_PERSIST_CAL_SAVE_NOT_READY;
    }
    if (!manual_trim_record_from_params(params, &record)) {
        return ICM_PERSIST_CAL_SAVE_INVALID_RECORD;
    }
    return save_record_checked(
        STM32_EEP_ICM_MANUAL_TRIM,
        &record,
        &readback,
        (uint16_t)sizeof(record),
        true,
        manual_trim_record_valid_generic);
}

bool icm_persist_save_manual_trim(
    const icm_persist_params_t *params)
{
    return icm_persist_save_manual_trim_checked(params) ==
           ICM_PERSIST_CAL_SAVE_OK;
}

icm_persist_calibration_save_result_t
icm_persist_clear_manual_trim_checked(void)
{
    uint8_t probe[sizeof(icm_manual_trim_record_t)];
    uint16_t actual_len = 0u;

    if (!eep_ready || storage_status.calibration_restore_incomplete) {
        return ICM_PERSIST_CAL_SAVE_NOT_READY;
    }
    memset(&probe, 0, sizeof(probe));
    if (!stm32_eep_get(STM32_EEP_NS_ICM,
                       STM32_EEP_ICM_MANUAL_TRIM,
                       &probe,
                       sizeof(probe),
                       &actual_len) &&
        actual_len == 0u) {
        return ICM_PERSIST_CAL_SAVE_OK;
    }
    if (!invalidate_unverified_calibration(
            STM32_EEP_ICM_MANUAL_TRIM)) {
        return ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED;
    }
    return ICM_PERSIST_CAL_SAVE_OK;
}

bool icm_persist_clear_manual_trim(void)
{
    return icm_persist_clear_manual_trim_checked() ==
           ICM_PERSIST_CAL_SAVE_OK;
}

bool icm_persist_factory_reset(const icm_persist_params_t *defaults)
{
    if (defaults == NULL) {
        storage_status.storage_anomaly_latched = true;
        return false;
    }

    /*
     * Factory reset is the explicit recovery command.  A previous failed
     * namespace reset quarantines the in-memory store because the EEPROM API
     * requires reinitialization before retry.  Re-open it here, and only here,
     * so an operator can retry recovery without power-cycling while ordinary
     * configuration and calibration writes remain fail-closed.
     */
    if (!eep_ready) {
        eep_ready = ICM_STM32_EEPROM_Port_Init();
        storage_status.eeprom_ready = eep_ready;
        if (!eep_ready) {
            storage_status.storage_anomaly_latched = true;
            return false;
        }
    }

    /*
     * Remove calibration/estimator records before changing the durable link
     * tuple.  If namespace cleanup fails, the device remains reachable at its
     * existing ID/baud and the reset is reported as failed.
     */
    if (!stm32_eep_factory_reset(STM32_EEP_NS_ICM)) {
        /*
         * stm32_eep_factory_reset() documents that any false result requires
         * reinitialization before the store may be inspected or written
         * again.  Fail closed for the remainder of this boot instead of
         * allowing a later configuration command to operate on ambiguous
         * active-area state.
         */
        eep_ready = false;
        storage_status.eeprom_ready = false;
        storage_status.namespace_reset_failed = true;
        storage_status.storage_anomaly_latched = true;
        return false;
    }
    storage_status.calibration_restore_incomplete = false;
    return icm_persist_save(defaults);
}

#define ICM_CAL_BACKUP_MAGIC UINT32_C(0x31424349)
#define ICM_CAL_BACKUP_VERSION 1u
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint32_t generation;
    uint32_t board_transform_id;
    uint8_t uid[12];
    uint16_t firmware_version;
    uint8_t components;
    uint8_t reserved;
    icm_gyro_cal_record_t gyro;
    icm_accel_cal_record_t accel;
    icm_mount_alignment_record_t mount;
    icm_manual_trim_record_t trim;
    uint32_t crc32;
} icm_cal_backup_record_t;

_Static_assert(sizeof(icm_cal_backup_record_t) == 208u,
               "calibration backup storage format changed");

static uint32_t cal_backup_crc(const icm_cal_backup_record_t *record)
{
    const uint8_t *bytes = (const uint8_t *)record;
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0u; i < offsetof(icm_cal_backup_record_t, crc32); ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0xedb88320) : 0u);
        }
    }
    return ~crc;
}

static bool cal_backup_uid_valid(const uint8_t uid[12])
{
    bool nonzero = false;
    bool non_ff = false;
    if (uid == NULL) return false;
    for (unsigned i = 0u; i < 12u; ++i) {
        nonzero = nonzero || uid[i] != 0u;
        non_ff = non_ff || uid[i] != 255u;
    }
    return nonzero && non_ff;
}

static bool cal_backup_record_valid(const icm_cal_backup_record_t *record)
{
    icm_persist_params_t params;
    if (record->magic != ICM_CAL_BACKUP_MAGIC ||
        record->version != ICM_CAL_BACKUP_VERSION || record->size != sizeof(*record) ||
        record->board_transform_id != ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID ||
        record->reserved != 0u || (record->components & 3u) != 3u ||
        (record->components & ~15u) != 0u ||
        !cal_backup_uid_valid(record->uid) || record->crc32 != cal_backup_crc(record) ||
        !gyro_cal_record_valid(&record->gyro) || !accel_cal_record_valid(&record->accel)) {
        return false;
    }
    icm_persist_defaults(&params);
    params.accel_cal_valid = true;
    params.accel_cal_saved_version = record->accel.version;
    params.accel_cal_pose_mask = record->accel.pose_mask;
    memcpy(params.accel_bias_q20, record->accel.bias_q20, sizeof(params.accel_bias_q20));
    memcpy(params.accel_scale_q20, record->accel.scale_q20, sizeof(params.accel_scale_q20));
    if ((record->components & 4u) != 0u) {
        if (!mount_alignment_record_valid(&record->mount) ||
            record->mount.board_transform_id != record->board_transform_id ||
            !mount_dependency_matches_loaded_accel(&record->mount, &params)) return false;
        params.mount_alignment_valid = true;
        params.mount_alignment_source = record->mount.source;
        params.mount_alignment_saved_version = record->mount.version;
        memcpy(params.mount_q_robot_from_board_q30, record->mount.q_robot_from_board_q30,
               sizeof(params.mount_q_robot_from_board_q30));
    }
    if ((record->components & 8u) != 0u &&
        (!manual_trim_record_valid(&record->trim) ||
         record->trim.board_transform_id != record->board_transform_id ||
         !manual_trim_dependency_matches_base(&record->trim, &params))) return false;
    return true;
}

static icm_cal_backup_result_t cal_backup_read(const uint8_t uid[12],
                                              icm_cal_backup_record_t *record)
{
    uint16_t length = 0u;
    if (!eep_ready || !cal_backup_uid_valid(uid)) return ICM_CAL_BACKUP_NOT_READY;
#if ICM_PERSIST_DEDICATED_BACKUP
    const retained_store_t store = ICM_Retained_Backup_Store();
    retained_info_t info;
    const retained_result_t result = retained_read(&store, record, sizeof(*record), &info);
    if (result == RETAINED_EMPTY && info.deleted) return ICM_CAL_BACKUP_NOT_FOUND;
    if (result == RETAINED_VALID || result == RETAINED_RECOVERED) {
        length = info.length;
    } else if (result != RETAINED_EMPTY) {
        return result == RETAINED_IO_ERROR ? ICM_CAL_BACKUP_NOT_READY : ICM_CAL_BACKUP_INVALID;
    } else
#endif
    if (!stm32_eep_get(STM32_EEP_NS_IMU_CAL_BACKUP, STM32_EEP_IMU_CAL_BACKUP,
                      record, sizeof(*record), &length)) {
        return length == 0u ? ICM_CAL_BACKUP_NOT_FOUND : ICM_CAL_BACKUP_INVALID;
    }
    if (length != sizeof(*record) || !cal_backup_record_valid(record)) return ICM_CAL_BACKUP_INVALID;
    if (memcmp(record->uid, uid, sizeof(record->uid)) != 0) return ICM_CAL_BACKUP_WRONG_DEVICE;
    return ICM_CAL_BACKUP_OK;
}

#if ICM_PERSIST_DEDICATED_BACKUP
#define CAL_FALLBACK_BLOCK_MAGIC UINT32_C(0x43414c00)
static bool sensor_fallback_block_mask(uint32_t *mask)
{
    uint32_t record = 0u;
    uint16_t length = 0u;
    const bool found = stm32_eep_get(STM32_EEP_NS_ICM,
        STM32_EEP_ICM_CAL_FALLBACK_BLOCK, &record, sizeof(record), &length);
    if (!found && length == 0u) {
        *mask = 0u;
        return true;
    }
    if (!found || length != sizeof(record) ||
        (record & ~UINT32_C(3)) != CAL_FALLBACK_BLOCK_MAGIC) {
        storage_status.storage_anomaly_latched = true;
        return false;
    }
    *mask = record & 3u;
    return true;
}
#endif

static bool block_retained_sensor_fallback(uint16_t key)
{
#if ICM_PERSIST_DEDICATED_BACKUP
    uint32_t mask, verify = 0u;
    const uint32_t bit = key == STM32_EEP_ICM_GYRO_CALIBRATION ? 1u : 2u;
    if (!sensor_fallback_block_mask(&mask)) return false;
    if ((mask & bit) != 0u) return true;
    const uint32_t record = CAL_FALLBACK_BLOCK_MAGIC | mask | bit;
    /* Commit suppression before any edit, including a failed save that may
     * quarantine its active key. Factory reset removes this policy record. */
    if (!stm32_eep_put_verified(STM32_EEP_NS_ICM, STM32_EEP_ICM_CAL_FALLBACK_BLOCK,
                                &record, sizeof(record), &verify).matched) {
        storage_status.storage_anomaly_latched = true;
        return false;
    }
#else
    (void)key;
#endif
    return true;
}

static bool load_retained_sensor_calibration(icm_persist_params_t *params,
                                              const uint8_t uid[12])
{
#if ICM_PERSIST_DEDICATED_BACKUP
    uint32_t blocked;
    icm_cal_backup_record_t record;
    if (!eep_ready || storage_status.storage_anomaly_latched ||
        storage_status.calibration_restore_incomplete || !sensor_fallback_block_mask(&blocked)) return false;
    const bool gyro = !params->gyro_cal_valid && !storage_status.gyro_calibration_record_present && (blocked & 1u) == 0u;
    const bool accel = !params->accel_cal_valid && !storage_status.accel_calibration_record_present && (blocked & 2u) == 0u;
    if (!gyro && !accel) return false;
    const icm_cal_backup_result_t result = cal_backup_read(uid, &record);
    if (result != ICM_CAL_BACKUP_OK) {
        if (result != ICM_CAL_BACKUP_NOT_FOUND) storage_status.storage_anomaly_latched = true;
        return false;
    }
    /* Boot-only RAM load. Do not rewrite EEPROM or restore installation data. */
    if (gyro) {
        params->gyro_cal_valid = true;
        params->gyro_cal_source = ICM_CAL_SOURCE_RETAINED;
        params->gyro_cal_saved_version = record.gyro.version;
        memcpy(params->gyro_bias_q20, record.gyro.bias_q20, sizeof(params->gyro_bias_q20));
    }
    if (accel) {
        params->accel_cal_valid = true;
        params->accel_cal_source = ICM_CAL_SOURCE_RETAINED;
        params->accel_cal_saved_version = record.accel.version;
        params->accel_cal_pose_mask = record.accel.pose_mask;
        memcpy(params->accel_bias_q20, record.accel.bias_q20, sizeof(params->accel_bias_q20));
        memcpy(params->accel_scale_q20, record.accel.scale_q20, sizeof(params->accel_scale_q20));
    }
    return true;
#else
    (void)params; (void)uid;
    return false;
#endif
}

icm_cal_backup_result_t icm_persist_cal_backup_migrate(const uint8_t uid[12])
{
#if ICM_PERSIST_DEDICATED_BACKUP
    const retained_store_t store = ICM_Retained_Backup_Store();
    icm_cal_backup_record_t record;
    retained_info_t info;
    retained_result_t result = retained_read(&store, &record, sizeof(record), &info);
    if (result != RETAINED_EMPTY || info.deleted) {
        return result == RETAINED_VALID || result == RETAINED_RECOVERED ||
            (result == RETAINED_EMPTY && info.deleted) ? ICM_CAL_BACKUP_OK : ICM_CAL_BACKUP_INVALID;
    }
    icm_cal_backup_result_t loaded = cal_backup_read(uid, &record);
    if (loaded == ICM_CAL_BACKUP_NOT_FOUND) return ICM_CAL_BACKUP_OK;
    if (loaded != ICM_CAL_BACKUP_OK) return loaded;
    /* Startup-only migration. The legacy namespace remains intact. */
    result = retained_write(&store, &record, sizeof(record), false);
    return result == RETAINED_VALID ? ICM_CAL_BACKUP_OK : ICM_CAL_BACKUP_WRITE_FAILED;
#else
    (void)uid;
    return ICM_CAL_BACKUP_OK;
#endif
}

icm_cal_backup_result_t icm_persist_cal_backup_info(const uint8_t uid[12],
                                                   icm_cal_backup_info_t *info)
{
    icm_cal_backup_record_t record;
    icm_cal_backup_result_t result;
    if (info == NULL) return ICM_CAL_BACKUP_INVALID;
    memset(info, 0, sizeof(*info));
    result = cal_backup_read(uid, &record);
    if (result == ICM_CAL_BACKUP_OK) {
        info->generation = record.generation;
        info->board_transform_id = record.board_transform_id;
        info->crc32 = record.crc32;
        memcpy(info->uid, record.uid, sizeof(info->uid));
        info->firmware_version = record.firmware_version;
        info->components = record.components;
    }
    return result;
}

static bool cal_backup_get_component(uint16_t key, void *data, uint16_t size,
                                     bool required, bool *present)
{
    uint16_t length = 0u;
    *present = stm32_eep_get(STM32_EEP_NS_ICM, key, data, size, &length);
    return *present ? length == size : !required && length == 0u;
}

static icm_cal_backup_result_t cal_backup_put_checked(uint16_t ns, uint16_t key,
                                                     const void *data, uint16_t size)
{
    uint8_t verify[sizeof(icm_cal_backup_record_t)];
    if (size > sizeof(verify)) return ICM_CAL_BACKUP_INVALID;
    const stm32_eep_verification_t result =
        stm32_eep_put_verified(ns, key, data, size, verify);
    if (result.matched) return ICM_CAL_BACKUP_OK;
    return result.write_ok ? ICM_CAL_BACKUP_VERIFY_FAILED : ICM_CAL_BACKUP_WRITE_FAILED;
}

static icm_cal_backup_result_t cal_backup_delete_checked(uint16_t ns, uint16_t key)
{
    uint8_t probe;
    uint16_t length = 0u;
    if (!stm32_eep_delete(ns, key)) return ICM_CAL_BACKUP_WRITE_FAILED;
    if (stm32_eep_get(ns, key, &probe, sizeof(probe), &length) || length != 0u)
        return ICM_CAL_BACKUP_VERIFY_FAILED;
    return ICM_CAL_BACKUP_OK;
}

icm_cal_backup_result_t icm_persist_cal_backup_save(const uint8_t uid[12],
                                                   uint16_t firmware_version)
{
    icm_cal_backup_record_t record;
    icm_cal_backup_record_t previous;
    icm_cal_backup_result_t result;
    bool present;
    if (!eep_ready || storage_status.storage_anomaly_latched ||
        storage_status.calibration_restore_incomplete || !cal_backup_uid_valid(uid))
        return ICM_CAL_BACKUP_NOT_READY;
    result = cal_backup_read(uid, &previous);
    if (result != ICM_CAL_BACKUP_OK && result != ICM_CAL_BACKUP_NOT_FOUND) return result;
    memset(&record, 0, sizeof(record));
    record.magic = ICM_CAL_BACKUP_MAGIC;
    record.version = ICM_CAL_BACKUP_VERSION;
    record.size = sizeof(record);
    record.generation = result == ICM_CAL_BACKUP_OK ? previous.generation + 1u : 1u;
    record.board_transform_id = ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID;
    memcpy(record.uid, uid, sizeof(record.uid));
    record.firmware_version = firmware_version;
    record.components = 3u;
    if (!cal_backup_get_component(STM32_EEP_ICM_GYRO_CALIBRATION, &record.gyro,
                                 sizeof(record.gyro), true, &present) ||
        !cal_backup_get_component(STM32_EEP_ICM_ACCEL_CALIBRATION, &record.accel,
                                 sizeof(record.accel), true, &present)) return ICM_CAL_BACKUP_INVALID;
    if (!cal_backup_get_component(STM32_EEP_ICM_MOUNT_ALIGNMENT, &record.mount,
                                 sizeof(record.mount), false, &present)) return ICM_CAL_BACKUP_INVALID;
    if (present) record.components |= 4u;
    if (!cal_backup_get_component(STM32_EEP_ICM_MANUAL_TRIM, &record.trim,
                                 sizeof(record.trim), false, &present)) return ICM_CAL_BACKUP_INVALID;
    if (present) record.components |= 8u;
    record.crc32 = cal_backup_crc(&record);
    if (!cal_backup_record_valid(&record)) return ICM_CAL_BACKUP_INVALID;
#if ICM_PERSIST_DEDICATED_BACKUP
    const retained_store_t store = ICM_Retained_Backup_Store();
    return retained_write(&store, &record, sizeof(record), false) == RETAINED_VALID ?
        ICM_CAL_BACKUP_OK : ICM_CAL_BACKUP_WRITE_FAILED;
#else
    return cal_backup_put_checked(STM32_EEP_NS_IMU_CAL_BACKUP, STM32_EEP_IMU_CAL_BACKUP,
                                  &record, sizeof(record));
#endif
}

icm_cal_backup_result_t icm_persist_cal_backup_restore(const uint8_t uid[12])
{
    icm_cal_backup_record_t record;
    icm_cal_backup_result_t result = cal_backup_read(uid, &record);
    const uint32_t marker = ICM_CAL_BACKUP_MAGIC;
    if (result != ICM_CAL_BACKUP_OK) return result;
    /* Commit the fail-closed gate before touching any active coefficient. The
     * final tombstone is the commit point for the entire multi-record restore. */
    storage_status.calibration_restore_incomplete = true;
    result = cal_backup_put_checked(STM32_EEP_NS_ICM, STM32_EEP_ICM_CAL_RESTORE_PENDING,
                                    &marker, sizeof(marker));
    if (result != ICM_CAL_BACKUP_OK) return result;
    const uint16_t keys[] = {STM32_EEP_ICM_GYRO_CALIBRATION, STM32_EEP_ICM_ACCEL_CALIBRATION,
                            STM32_EEP_ICM_MOUNT_ALIGNMENT, STM32_EEP_ICM_MANUAL_TRIM};
    const void *records[] = {&record.gyro, &record.accel, &record.mount, &record.trim};
    const uint16_t sizes[] = {sizeof(record.gyro), sizeof(record.accel),
                             sizeof(record.mount), sizeof(record.trim)};
    for (unsigned i = 0u; i < 4u; ++i) {
        result = (record.components & (1u << i)) != 0u ?
            cal_backup_put_checked(STM32_EEP_NS_ICM, keys[i], records[i], sizes[i]) :
            cal_backup_delete_checked(STM32_EEP_NS_ICM, keys[i]);
        if (result != ICM_CAL_BACKUP_OK) return result;
    }
    result = cal_backup_delete_checked(STM32_EEP_NS_ICM, STM32_EEP_ICM_CAL_RESTORE_PENDING);
    if (result == ICM_CAL_BACKUP_OK) storage_status.calibration_restore_incomplete = false;
    return result;
}

icm_cal_backup_result_t icm_persist_cal_backup_clear(void)
{
    if (!eep_ready || storage_status.calibration_restore_incomplete) return ICM_CAL_BACKUP_NOT_READY;
#if ICM_PERSIST_DEDICATED_BACKUP
    const retained_store_t store = ICM_Retained_Backup_Store();
    /* A committed tombstone suppresses fallback to the legacy namespace. */
    return retained_write(&store, NULL, 0u, true) == RETAINED_VALID ?
        ICM_CAL_BACKUP_OK : ICM_CAL_BACKUP_WRITE_FAILED;
#else
    return cal_backup_delete_checked(STM32_EEP_NS_IMU_CAL_BACKUP, STM32_EEP_IMU_CAL_BACKUP);
#endif
}
