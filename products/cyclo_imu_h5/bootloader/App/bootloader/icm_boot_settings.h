#ifndef ICM_BOOT_SETTINGS_H_
#define ICM_BOOT_SETTINGS_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Recovery transport is intentionally invariant across application settings.
 * The bootloader ignores the persisted application baud index and always uses
 * this UART rate.
 */
#define ICM_BOOT_RECOVERY_UART_BAUD    115200u

typedef enum {
    ICM_BOOT_SETTINGS_SOURCE_TRANSACTIONAL = 0,
    ICM_BOOT_SETTINGS_SOURCE_LEGACY,
    ICM_BOOT_SETTINGS_SOURCE_EMPTY_DEFAULT,
    ICM_BOOT_SETTINGS_SOURCE_RECOVERED_REPAIRED,
    ICM_BOOT_SETTINGS_SOURCE_RECOVERY_REPAIR_FAILED,
    ICM_BOOT_SETTINGS_SOURCE_INVALID_RECOVERY,
    ICM_BOOT_SETTINGS_SOURCE_STORAGE_RECOVERY
} icm_boot_settings_source_t;

typedef struct {
    bool force_recovery;
    icm_boot_settings_source_t source;
    uint32_t generation;
} icm_boot_settings_selection_t;

/*
 * Checks application settings integrity after icm_boot_flash_init().
 *
 * Application settings never select the loader address.
 * Empty storage may boot the application.
 * A recoverable transactional pair is scrubbed by recommitting its
 * authoritative tuple and reloading it.  The application runs only after that
 * repair is verified.  Failed repair, invalid/corrupt state, or unavailable
 * storage forces the protocol loop at ID 1 and 115200 baud.
 */
icm_boot_settings_selection_t icm_boot_settings_load(bool storage_ready);

#ifdef __cplusplus
}
#endif

#endif
