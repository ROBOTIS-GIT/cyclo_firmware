// SPDX-License-Identifier: Apache-2.0
#ifndef HUB_SETTINGS_H
#define HUB_SETTINGS_H

#include <stdbool.h>
#include <stdint.h>

#define MODEL_NUM 210u
#define FW_VER 1u

enum {
    HUB_ID = 7, HUB_BAUD = 8, HUB_RETURN_DELAY = 9,
    HUB_DHCP = 19, HUB_IP = 20, HUB_MASK = 24, HUB_GATEWAY = 28,
    HUB_PROTOCOL = 34, HUB_PORT = 40, HUB_CHANNEL_BAUD = 54,
    HUB_CHANNELS = 6, HUB_SETTINGS_SIZE = HUB_CHANNEL_BAUD + HUB_CHANNELS
};

extern uint8_t hub_settings[HUB_SETTINGS_SIZE];

void hub_settings_init(void);
bool hub_settings_persistent(uint16_t address);
bool hub_settings_write(uint16_t address, const uint8_t *data, uint16_t size);
bool hub_settings_prepare_reset(bool keep_id, bool keep_baud);
void hub_settings_apply_reset(void);

#endif
