#ifndef ICM_APP_BOOT_ENTRY_H_
#define ICM_APP_BOOT_ENTRY_H_

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Persist the bootloader-entry request only. The caller must first quiesce
 * board peripherals that cannot safely survive an MCU-only reset, then issue
 * the reset itself.
 */
void ICM_ArmBootloaderEntry(void);

#ifdef __cplusplus
}
#endif

#endif
