#include "boot_udp.h"
#include "hat_mac.h"
#include "boot_udp_session.h"
#include "main.h"
#include "fmc.h"
#include "wizchip_conf.h"
#include "w5300.h"
#include "socket.h"
#include "w5300_startup.h"
#include <string.h>

#define FMC_RST_GPIO_Port GPIOE
#define FMC_RST_Pin LL_GPIO_PIN_3
#include "w5300_startup_bus.h"

static bool can_init(void *ctx) { (void)ctx; return true; }

static bool static_network(void *ctx, w5300_startup_failure_t *failure)
{
    (void)failure;
    uint8_t mac[6];
    hat_mac_from_uid(mac, ctx);
    uint8_t ip[4] = {192,168,200,200}, gateway[4] = {192,168,200,1};
    uint8_t subnet[4] = {255,255,255,0}, readback[6];
    setSHAR(mac);
    setSUBR(subnet);
    setGAR(gateway);
    setSIPR(ip);
    getSHAR(readback);
    if (memcmp(readback, mac, 6)) return false;
    getSUBR(readback);
    if (memcmp(readback, subnet, 4)) return false;
    getGAR(readback);
    if (memcmp(readback, gateway, 4)) return false;
    getSIPR(readback);
    return !memcmp(readback, ip, 4);
}

static bool usb_present(void)
{
    return LL_GPIO_IsInputPinSet(GPIOH, LL_GPIO_PIN_15) != 0;
}

static bool ethernet_init(uint8_t uid[12])
{
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOD | LL_AHB2_GRP1_PERIPH_GPIOE |
                            LL_AHB2_GRP1_PERIPH_GPIOF | LL_AHB2_GRP1_PERIPH_GPIOG);
    LL_GPIO_ResetOutputPin(FMC_RST_GPIO_Port, FMC_RST_Pin);
    LL_GPIO_SetPinMode(FMC_RST_GPIO_Port, FMC_RST_Pin, LL_GPIO_MODE_OUTPUT);
    MX_FMC_Init();
    const w5300_startup_config_t config = {
        .context = uid,
        .read = startup_read_register, .write = startup_write_register,
        .reset = startup_reset, .can_initialize = can_init, .initialize = static_network,
        .tx_kb = {8,8,8,8,8,8,8,8}, .rx_kb = {8,8,8,8,8,8,8,8},
        .max_attempts = 3, .reset_low_ms = 10, .reset_release_ms = 100,
        .soft_reset_settle_ms = 2, .soft_reset_timeout_ms = 100,
        .retry_backoff_ms = 100, .max_wait_polls = 5000000,
    };
    w5300_startup_t net;
    if (!w5300_startup_init(&net, &config)) return false;
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < 1500u && net.state != W5300_STARTUP_EXHAUSTED) {
        if (usb_present()) return false;
        w5300_startup_process(&net, HAL_GetTick());
        if (net.state == W5300_STARTUP_READY) return true;
        __WFI();
    }
    return false;
}

bool boot_udp_service(bl_context_t *bl, uint8_t *rx, uint8_t *tx)
{
    const uint8_t sn = 7;
    const uint16_t port = 5008;
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOH);
    LL_GPIO_SetPinMode(GPIOH, LL_GPIO_PIN_15, LL_GPIO_MODE_INPUT);
    HAL_Delay(30u); /* Let VBUS settle before selecting the maintenance transport. */
    if (usb_present()) return false;
    if (!ethernet_init(bl->cfg.device_uid)) return !usb_present() && bl_app_metadata_valid(bl);
    if (socket(sn, Sn_MR_UDP, port, SF_IO_NONBLOCK) != sn) return bl_app_metadata_valid(bl);
    socket_set_bounded_rx_counter(sn, 1);

    boot_udp_session_t session = {0};
    uint32_t last = HAL_GetTick();
    while (!usb_present() && getSn_SR(sn) == SOCK_UDP) {
        if (HAL_GetTick() - last >= 30000u) {
            if (bl_app_metadata_valid(bl)) return true;
            if (session.locked) NVIC_SystemReset();
            last = HAL_GetTick();
        }
        uint8_t ip[4] = {0};
        uint16_t peer = 0, remaining = 0;
        int32_t n = recvfrom_W5x00(sn, rx, BL_MAX_PACKET_SIZE, ip, &peer);
        if (n < 0) break;
        if (!n) {
            __WFI();
            continue;
        }
        if (getsockopt(sn, SO_REMAINSIZE, &remaining) != SOCK_OK) break;
        /* Only the first read of a split datagram carries peer information. */
        uint64_t endpoint = peer;
        for (unsigned i = 0; peer && i < 4; ++i) endpoint = (endpoint << 8) | ip[i];
        uint16_t len = boot_udp_packet(&session, bl, endpoint, rx, (uint16_t)n, remaining, tx);
        if (!len) continue;
        if (tx[8] == BL_RESULT_OK) last = HAL_GetTick();
        bool sent = sendto_W5x00(sn, tx, len, ip, peer) == len;
        if (sent && bl->run_requested) return true;
        bl->run_requested = false;
        if (!sent) break;
    }
    /* Never hand a partially received Ethernet update to the USB parser. */
    if (session.locked) NVIC_SystemReset();
    return !usb_present() && bl_app_metadata_valid(bl);
}
