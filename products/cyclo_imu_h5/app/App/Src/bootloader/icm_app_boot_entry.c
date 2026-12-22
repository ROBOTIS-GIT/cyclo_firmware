#include "icm_app_boot_entry.h"

#include "bootloader_entry.h"
#include "main.h"

void ICM_ArmBootloaderEntry(void)
{
    bl_entry_request_write(BL_ENTRY_REQUEST_ADDR_H5,
                           BL_ENTRY_REQUEST_COMMAND_BOOTLOADER);
    __DSB();
    __ISB();
}
