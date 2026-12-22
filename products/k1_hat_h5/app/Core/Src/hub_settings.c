// SPDX-License-Identifier: Apache-2.0
#include "hub_settings.h"
#include "cyclo_dxl_baud.h"
#include "cyclo_persist_runtime.h"
#include "dynamixel_hub_eeprom_keys.h"
#include "stm32_eeprom_verified.h"
#include "stm32_eeprom_port.h"

#include <string.h>

#ifndef K1_H5_DEFAULT_IP
#define K1_H5_DEFAULT_IP 0xC0A8C8C8u
#endif
#ifndef K1_H5_DEFAULT_GATEWAY
#define K1_H5_DEFAULT_GATEWAY 0xC0A8C801u
#endif

static const cyclo_persist_dxl_fields_t defaults = {
    .id = 1, .baud_rate = CYCLO_DXL_BAUD_6M_INDEX,
    .return_delay = 250, .status_return_level = 2
};

uint8_t hub_settings[HUB_SETTINGS_SIZE];
static uint8_t reset_image[HUB_SETTINGS_SIZE];
static bool ready;
static bool staged;
static bool network_uncertain;

static void set_link(uint8_t *ct, const cyclo_persist_dxl_fields_t *link)
{
    ct[HUB_ID] = link->id;
    ct[HUB_BAUD] = link->baud_rate;
    ct[HUB_RETURN_DELAY] = link->return_delay;
}

static void factory_defaults(uint8_t *ct)
{
    memset(ct, 0, HUB_SETTINGS_SIZE);
    ct[0] = (uint8_t)MODEL_NUM;
    ct[1] = MODEL_NUM >> 8;
#ifdef __DEBUG_FW_NOT_RELEASED
    ct[2] = 1;
#endif
    ct[6] = FW_VER;
    set_link(ct, &defaults);
    for (unsigned i = 0; i < 4; ++i) {
        ct[HUB_IP+i] = (uint8_t)(K1_H5_DEFAULT_IP >> (24 - 8*i));
        ct[HUB_GATEWAY+i] = (uint8_t)(K1_H5_DEFAULT_GATEWAY >> (24 - 8*i));
    }
    memset(ct + HUB_MASK, 255, 3);
    for (unsigned i = 0; i < HUB_CHANNELS; ++i) {
        const unsigned port = 5001 + i;
        ct[HUB_PROTOCOL+i] = 1;
        ct[HUB_PORT+2*i] = (uint8_t)port;
        ct[HUB_PORT+2*i+1] = port >> 8;
        ct[HUB_CHANNEL_BAUD+i] = defaults.baud_rate;
    }
}

bool hub_settings_persistent(uint16_t address)
{
    return (address >= HUB_ID && address <= HUB_RETURN_DELAY) ||
           (address >= HUB_DHCP && address < HUB_GATEWAY + 4) ||
           (address >= HUB_PROTOCOL && address < HUB_PORT + 2*HUB_CHANNELS) ||
           (address >= HUB_CHANNEL_BAUD && address < HUB_SETTINGS_SIZE);
}

static bool valid(const uint8_t *ct)
{
    if (ct[HUB_ID] > 252 || ct[HUB_BAUD] >= CYCLO_DXL_BAUD_INDEX_COUNT ||
        ct[HUB_RETURN_DELAY] > 254 || ct[HUB_DHCP] > 1) return false;
    for (unsigned i = 0; i < HUB_CHANNELS; ++i) {
        if (ct[HUB_PROTOCOL+i] > 1 ||
            ct[HUB_CHANNEL_BAUD+i] >= CYCLO_DXL_BAUD_INDEX_COUNT) return false;
    }
    return true;
}

/* A mixed write stages both network images. The common DXL tuple is the
 * commit point. Collapse the record before a later link-only change. */
enum { NET_SIZE = HUB_SETTINGS_SIZE - HUB_DHCP, LINK_SIZE = 3 };
typedef struct {
    uint8_t next[NET_SIZE];
    uint8_t previous[NET_SIZE];
    uint8_t target[LINK_SIZE];
} network_record_t;

static void network_image(uint8_t *out, const uint8_t *ct)
{
    for (unsigned i = HUB_DHCP; i < HUB_SETTINGS_SIZE; ++i)
        out[i-HUB_DHCP] = hub_settings_persistent(i) ? ct[i] : 0;
}

void hub_settings_init(void)
{
    factory_defaults(hub_settings);
    staged = false;
    network_uncertain = false;
    ready = STM32_EEPROM_Port_Init();
    if (!ready) return;

    cyclo_persist_dxl_fields_t link;
    if (cyclo_persist_dxl_load_result_has_value(
            cyclo_persist_load_common_dxl_checked(&link, &defaults, NULL, NULL)))
        set_link(hub_settings, &link);

    network_record_t record;
    uint16_t length;
    if (!stm32_eep_get(STM32_EEP_NS_DYNAMIXEL_HUB, STM32_EEP_KEY_HUB_NETWORK,
                       &record, sizeof(record), &length)) return;
    staged = length == sizeof(record);
    if (!staged && length != NET_SIZE) return;
    const uint8_t *net = staged && memcmp(record.target, hub_settings + HUB_ID, LINK_SIZE)
                           ? record.previous : record.next;
    uint8_t image[HUB_SETTINGS_SIZE];
    memcpy(image, hub_settings, sizeof(image));
    memcpy(image + HUB_DHCP, net, NET_SIZE);
    if (valid(image)) network_image(hub_settings + HUB_DHCP, image);
}

static bool save_network(const network_record_t *record, uint16_t size)
{
    network_record_t check;
    return stm32_eep_put_verified(STM32_EEP_NS_DYNAMIXEL_HUB,
                                  STM32_EEP_KEY_HUB_NETWORK,
                                  record, size, &check).matched;
}

static bool commit(const uint8_t *ct)
{
    const bool link_changed = memcmp(ct + HUB_ID, hub_settings + HUB_ID, LINK_SIZE) != 0;
    network_record_t record;
    network_image(record.next, ct);
    network_image(record.previous, hub_settings);
    const bool net_changed = memcmp(record.next, record.previous, NET_SIZE) != 0;
    if (!link_changed && !net_changed && !network_uncertain) return true;
    if (!ready) return false;
    if (net_changed || staged || network_uncertain) {
        const bool mixed = link_changed && net_changed;
        memcpy(record.target, ct + HUB_ID, LINK_SIZE);
        if (!save_network(&record, mixed ? sizeof(record) : NET_SIZE)) {
            /* A failed readback may still have installed a staged record. */
            network_uncertain = true;
            return false;
        }
        network_uncertain = false;
        staged = mixed;
    }
    if (!link_changed) return true;
    const cyclo_persist_dxl_fields_t link = {
        .id = ct[HUB_ID], .baud_rate = ct[HUB_BAUD],
        .return_delay = ct[HUB_RETURN_DELAY], .status_return_level = 2
    };
    return cyclo_persist_dxl_commit_result_is_success(
        cyclo_persist_save_common_dxl_checked(&link, NULL));
}

static bool splits_port(unsigned address)
{
    return address >= HUB_PORT && address < HUB_PORT + 2*HUB_CHANNELS && (address & 1u);
}

bool hub_settings_write(uint16_t address, const uint8_t *data, uint16_t size)
{
    if (!data || !size || address < HUB_ID || (unsigned)address + size > HUB_SETTINGS_SIZE ||
        splits_port(address) || splits_port(address + size)) return false;
    if (!network_uncertain && !memcmp(hub_settings + address, data, size)) return true;
    uint8_t image[HUB_SETTINGS_SIZE];
    memcpy(image, hub_settings, sizeof(image));
    memcpy(image + address, data, size);
    if (!valid(image) || !commit(image)) return false;
    memcpy(hub_settings + address, image + address, size);
    return true;
}

bool hub_settings_prepare_reset(bool keep_id, bool keep_baud)
{
    if (!ready) return false;
    factory_defaults(reset_image);
    if (keep_id) reset_image[HUB_ID] = hub_settings[HUB_ID];
    if (keep_baud) reset_image[HUB_BAUD] = hub_settings[HUB_BAUD];
    return commit(reset_image);
}

void hub_settings_apply_reset(void)
{
    memcpy(hub_settings, reset_image, sizeof(reset_image));
}
