/**
 * vcp_dxl_app.h - Top-level Dynamixel 2.0 slave running on the USB
 * VCP, exposing the project's control table (hub_settings) for read /
 * write / ping by a Dynamixel master on the USB host side.
 */

#ifndef INC_VCP_DXL_APP_H_
#define INC_VCP_DXL_APP_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Build the HAL adapter, control-table bridge, and slave instance.
 * Must be called after VCP_Init() and hub_settings_init(). */
void VCP_Dxl_Init(void);

/* Pump RX/TX -- call from the main loop alongside net_app_run(). */
void VCP_Dxl_Process(void);

#ifdef __cplusplus
}
#endif

#endif /* INC_VCP_DXL_APP_H_ */
