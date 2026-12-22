#ifndef BOOTLOADER_VCP_H_
#define BOOTLOADER_VCP_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BL_VCP_RX_RING_SIZE 2048u

typedef struct {
    bool (*is_configured)(void *user);
    bool (*tx_busy)(void *user);
    bool (*start_tx)(const uint8_t *data, uint16_t len, void *user);
    uint16_t max_tx_len;
    void *user;
} bl_vcp_config_t;

void bl_vcp_init(const bl_vcp_config_t *cfg);
void bl_vcp_rx_push(const uint8_t *data, uint32_t len);
uint16_t bl_vcp_read(uint8_t *out, uint16_t len);
void bl_vcp_flush_rx(void);
uint16_t bl_vcp_write(const uint8_t *data, uint16_t len);
bool bl_vcp_tx_busy(void);
void bl_vcp_tx_complete(void);
void bl_vcp_notify_control_line_state(uint16_t w_value);
bool bl_vcp_host_ready(void);

#ifdef __cplusplus
}
#endif

#endif
