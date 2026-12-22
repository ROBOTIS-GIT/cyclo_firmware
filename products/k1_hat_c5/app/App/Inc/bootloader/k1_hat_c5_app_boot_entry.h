#ifndef K1_HAT_C5_APP_BOOT_ENTRY_H
#define K1_HAT_C5_APP_BOOT_ENTRY_H

#ifdef __cplusplus
extern "C" {
#endif

void k1_hat_c5_arm_bootloader_return(void);
void k1_hat_c5_request_bootloader_and_reset(void);

#ifdef __cplusplus
}
#endif

#endif
