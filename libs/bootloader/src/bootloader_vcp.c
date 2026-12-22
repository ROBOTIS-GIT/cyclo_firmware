#include "bootloader_vcp.h"

#include <string.h>

static bl_vcp_config_t vcp_cfg;
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile bool tx_in_progress;
static volatile bool host_ready;
static uint8_t rx_ring[BL_VCP_RX_RING_SIZE];

void bl_vcp_init(const bl_vcp_config_t *cfg)
{
    if (cfg != NULL) {
        vcp_cfg = *cfg;
    } else {
        memset(&vcp_cfg, 0, sizeof(vcp_cfg));
    }
    rx_head = 0u;
    rx_tail = 0u;
    tx_in_progress = false;
    host_ready = false;
}

void bl_vcp_rx_push(const uint8_t *data, uint32_t len)
{
    if (data == NULL) {
        return;
    }

    for (uint32_t i = 0u; i < len; i++) {
        uint16_t next = (uint16_t)((rx_head + 1u) % BL_VCP_RX_RING_SIZE);
        if (next == rx_tail) {
            break;
        }
        rx_ring[rx_head] = data[i];
        rx_head = next;
    }
}

uint16_t bl_vcp_read(uint8_t *out, uint16_t len)
{
    if (out == NULL) {
        return 0u;
    }

    uint16_t count = 0u;
    while (count < len && rx_tail != rx_head) {
        out[count++] = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1u) % BL_VCP_RX_RING_SIZE);
    }
    return count;
}

void bl_vcp_flush_rx(void)
{
    rx_tail = rx_head;
}

uint16_t bl_vcp_write(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0u) {
        return 0u;
    }
    if (vcp_cfg.max_tx_len == 0u || len > vcp_cfg.max_tx_len) {
        return 0u;
    }
    if (vcp_cfg.is_configured != NULL && !vcp_cfg.is_configured(vcp_cfg.user)) {
        return 0u;
    }
    if (bl_vcp_tx_busy()) {
        return 0u;
    }
    if (vcp_cfg.start_tx == NULL) {
        return 0u;
    }

    tx_in_progress = true;
    if (!vcp_cfg.start_tx(data, len, vcp_cfg.user)) {
        tx_in_progress = false;
        return 0u;
    }
    return len;
}

bool bl_vcp_tx_busy(void)
{
    if (tx_in_progress) {
        return true;
    }
    if (vcp_cfg.tx_busy != NULL && vcp_cfg.tx_busy(vcp_cfg.user)) {
        return true;
    }
    return false;
}

void bl_vcp_tx_complete(void)
{
    tx_in_progress = false;
}

void bl_vcp_notify_control_line_state(uint16_t w_value)
{
    host_ready = ((w_value & 0x0001u) != 0u);
}

bool bl_vcp_host_ready(void)
{
    return host_ready;
}
