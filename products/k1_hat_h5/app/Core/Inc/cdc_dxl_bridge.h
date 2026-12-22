#ifndef CDC_DXL_BRIDGE_H_
#define CDC_DXL_BRIDGE_H_

#include <stdint.h>

#define K1_VCP_ROUTE_BASE_ADDR 68U
#define K1_VCP_ROUTE_STATUS_SIZE 12U
#define K1_VCP_ROUTE_REQUESTED_ADDR 68U

enum {
    K1_VCP_DEFAULT_MASK = 0x1FU,
    K1_VCP_VALID_MASK = 0x3FU,
};

enum {
    K1_VCP_ROUTE_STATE_READY = 0U,
    K1_VCP_ROUTE_STATE_SWITCHING = 1U,
    K1_VCP_ROUTE_STATE_ERROR = 2U,
};

enum {
    K1_VCP_ROUTE_ERROR_NONE = 0U,
    K1_VCP_ROUTE_ERROR_INVALID = 1U,
    K1_VCP_ROUTE_ERROR_DATA_PORT_OPEN = 2U,
    K1_VCP_ROUTE_ERROR_TX_BUSY = 3U,
    K1_VCP_ROUTE_ERROR_RX_PENDING = 4U,
    K1_VCP_ROUTE_ERROR_BACKEND = 5U,
};

void CDC_Dxl_Init(void);
void CDC_Dxl_Process(void);
uint32_t CDC_Dxl_BaudTimeoutMs(uint32_t old_baud, uint16_t pending_bytes);
uint8_t CDC_Dxl_SetLineCoding(uint32_t baud_hz);
void CDC_Dxl_CancelLineCoding(void);
void CDC_Dxl_SetControlLineState(uint16_t state);
uint8_t CDC_Dxl_Receive(const uint8_t *data, uint16_t length);
void CDC_Dxl_TransmitComplete(void);
uint8_t CDC_Dxl_ReadRouteStatus(uint16_t address, uint8_t *data,
                                uint16_t length);
uint8_t CDC_Dxl_RequestRoute(uint8_t route);
void CDC_Dxl_GetRouteDiagnostics(uint8_t *state, uint8_t *last_error,
                                 uint32_t *reject_count);

#endif
