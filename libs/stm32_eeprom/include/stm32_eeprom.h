#ifndef STM32_EEPROM_H_
#define STM32_EEPROM_H_

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STM32_EEP_FORMAT_VERSION       1u
#define STM32_EEP_RECORD_MAGIC         0x45505231u
#define STM32_EEP_AREA_MAGIC           0x45504131u
#define STM32_EEP_MAX_PAYLOAD_SIZE     512u

#define STM32_EEP_NS_ALL               0xffffu

#define STM32_EEP_FLAG_DELETED             0x0001u

/*
 * Persistent DYNAMIXEL settings are committed as one versioned tuple.  The
 * baud_rate member is the one-byte DYNAMIXEL baud-rate index stored in the
 * control table, not a baud value in bit/s.
 */
#define STM32_EEP_DXL_SETTINGS_FORMAT_VERSION  1u
#define STM32_EEP_DXL_MAX_ID                   252u
#define STM32_EEP_DXL_MAX_BAUD_INDEX           8u
#define STM32_EEP_DXL_MAX_RETURN_DELAY         254u
#define STM32_EEP_DXL_MAX_STATUS_RETURN_LEVEL  2u

typedef struct {
    uintptr_t area0_base;
    uint32_t area0_size;
    uintptr_t area1_base;
    uint32_t area1_size;
    uint32_t flash_program_unit;
    bool (*erase)(uintptr_t address, uint32_t length);
    bool (*program)(uintptr_t address, const void *data, uint32_t length);
    void (*invalidate_cache)(uintptr_t address, uint32_t length);
} stm32_eep_config_t;

typedef struct {
    uint32_t magic;
    uint16_t format_version;
    uint16_t header_size;
    uint32_t sequence;
    uint16_t namespace_id;
    uint16_t key_id;
    uint16_t payload_len;
    uint16_t flags;
    uint32_t payload_crc32;
    uint32_t header_crc32;
} stm32_eep_record_header_t;

typedef struct {
    uint8_t id;
    uint8_t baud_rate;
    uint8_t return_delay;
    uint8_t status_return_level;
} stm32_eep_dxl_settings_t;

/*
 * Read-only evidence collected while opening the EEPROM areas.  The storage
 * engine can safely recover an older CRC-valid append-only record after a
 * torn/corrupt newer record, but callers still need to know that recovery
 * happened instead of silently treating the skipped record as "not found".
 *
 * Counters are reset on every stm32_eep_init() attempt and remain available
 * even when initialization fails.  Existing users do not need to consume
 * them; adding this query does not change read/write behavior or layout.
 */
typedef struct {
    uint32_t invalid_area_header_count;
    uint32_t simultaneous_valid_area_count;
    uint32_t invalid_record_header_count;
    uint32_t truncated_record_count;
    uint32_t invalid_record_payload_count;
    uint32_t invalid_record_flags_count;
} stm32_eep_scan_diagnostics_t;

/*
 * Results are deliberately explicit: callers must not turn a storage failure
 * into a successful DYNAMIXEL status packet or silently substitute defaults.
 */
typedef enum {
    STM32_EEP_DXL_SETTINGS_RESULT_INVALID = 0,
    STM32_EEP_DXL_SETTINGS_RESULT_NOT_FOUND,
    STM32_EEP_DXL_SETTINGS_RESULT_LOADED,
    STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED,
    STM32_EEP_DXL_SETTINGS_RESULT_LEGACY_LOADED,
    STM32_EEP_DXL_SETTINGS_RESULT_UNCHANGED,
    STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED,
    STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED,
    STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED
} stm32_eep_dxl_settings_result_t;

/*
 * Initializes virgin (fully erased) storage, or opens one valid area.  If both
 * areas contain data but neither header is valid, initialization fails without
 * erasing evidence; recovery/factory reset must be an explicit caller action.
 */
bool stm32_eep_init(const stm32_eep_config_t *cfg);
void stm32_eep_get_scan_diagnostics(
    stm32_eep_scan_diagnostics_t *diagnostics);
bool stm32_eep_get(uint16_t ns, uint16_t key, void *out, uint16_t out_len, uint16_t *actual_len);
bool stm32_eep_put(uint16_t ns, uint16_t key, const void *data, uint16_t len);
bool stm32_eep_get_u8(uint16_t ns, uint16_t key, uint8_t *out);
bool stm32_eep_put_u8(uint16_t ns, uint16_t key, uint8_t value);
bool stm32_eep_delete(uint16_t ns, uint16_t key);
/*
 * Rewrites the latest valid records into the inactive area and erases the
 * previous area.  This is intended for platform-level recovery after a
 * correctable storage fault was observed while scanning the active area.
 */
bool stm32_eep_repair(void);
/*
 * Returns false for any erase/program/verification failure, including failure
 * to erase an obsolete area after the replacement area was safely selected.
 * After false, reinitialize before inspecting or retrying the operation.
 */
bool stm32_eep_factory_reset(uint16_t ns);

/*
 * Load or synchronously commit the transactional settings tuple.
 *
 * A successful commit writes and verifies the inactive slot first, then writes
 * and verifies that slot's commit record.  A power loss may therefore expose
 * either the previous committed tuple or the new committed tuple, never a
 * mixture of fields.  Identical settings in a healthy A/B state return
 * UNCHANGED without programming or erasing flash.  If load reports RECOVERED,
 * committing the loaded tuple intentionally rebuilds the inactive pair with a
 * new generation.  generation_out may be NULL.
 *
 * These calls use the library's fixed internal storage and are not re-entrant.
 * Serialize writers and call them from foreground code, not an interrupt.
 */
stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_load(
    stm32_eep_dxl_settings_t *out,
    uint32_t *generation_out);
stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_commit(
    const stm32_eep_dxl_settings_t *settings,
    uint32_t *generation_out);

/*
 * Migration helper.  It reads the four legacy scalar keys only when all four
 * exist and form a valid tuple; partial legacy state is INVALID.  The combined
 * helper falls back only when no committed transactional tuple exists.  A
 * LEGACY_LOADED result is intentionally visible so the caller can immediately
 * migrate it with stm32_eep_dxl_settings_commit().
 */
stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_load_legacy(
    stm32_eep_dxl_settings_t *out);
stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_load_or_legacy(
    stm32_eep_dxl_settings_t *out,
    uint32_t *generation_out);

#ifdef __cplusplus
}
#endif

#endif
