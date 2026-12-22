#ifndef INC_DXL_CTBL_BRIDGE_H_
#define INC_DXL_CTBL_BRIDGE_H_

#include "cyclo_dxl_device.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DXL_BRIDGE_SOURCE_VCP = 0,
    DXL_BRIDGE_SOURCE_ETHERNET = 1,
} dxl_bridge_source_t;

bool DXL_Bridge_Init(dxl_bridge_source_t source, dxl_slave_t *slave,
                     dxl_hal_t *hal, dxl_control_table_t *ct,
                     dxl_reboot_cb_t reboot, dxl_bootloader_entry_cb_t enter_loader,
                     cyclo_dxl_device_config_t *device);
typedef void (*dxl_bridge_write_observer_t)(uint16_t address,
                                            uint16_t length,
                                            void *user_data);
bool DXL_Bridge_RegisterWriteObserver(dxl_bridge_write_observer_t callback,
                                      void *user_data);

#ifdef __cplusplus
}
#endif

#endif /* INC_DXL_CTBL_BRIDGE_H_ */
