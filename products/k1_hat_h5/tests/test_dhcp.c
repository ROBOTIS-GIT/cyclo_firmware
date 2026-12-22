// SPDX-License-Identifier: Apache-2.0
#include "Internet/DHCP/dhcp.c"
#include "hat_mac.h"

static unsigned renewals;
void wiznet_async_tx_w5300_init(wiznet_async_tx_w5300_t *tx, uint8_t sn)
{
    tx->socket_number = sn;
    wiznet_async_tx_reset(&tx->core);
}
bool wiznet_async_tx_submit(wiznet_async_tx_t *tx, wiznet_async_tx_protocol_t protocol,
                            const uint8_t *data, uint16_t size, const uint8_t addr[4],
                            uint16_t port, uint32_t timeout)
{
    assert(protocol == WIZNET_ASYNC_TX_UDP && size == RIP_MSG_SIZE && data && addr);
    assert(port == 67 && timeout && tx->state == WIZNET_ASYNC_TX_IDLE);
    ++renewals;
    tx->state = WIZNET_ASYNC_TX_WAIT_RESULT;
    return true;
}
bool wiznet_async_tx_busy(const wiznet_async_tx_t *tx) { return tx->state != WIZNET_ASYNC_TX_IDLE; }
void wiznet_async_tx_reset(wiznet_async_tx_t *tx) { tx->state = WIZNET_ASYNC_TX_IDLE; }
static bool pending;
wiznet_async_tx_poll_result_t wiznet_async_tx_poll_progress(wiznet_async_tx_t *tx, uint8_t limit)
{
    assert(wiznet_async_tx_busy(tx) && limit == 4);
    return pending ? WIZNET_ASYNC_TX_POLL_PENDING : WIZNET_ASYNC_TX_POLL_COMPLETE;
}

static void reply_with(uint8_t type)
{
    memset(reply, 0, sizeof(reply));
    reply[0] = 2; reply[1] = 1; reply[2] = 6;
    for (unsigned i = 0; i < 4; ++i) reply[4+i] = DHCP_XID >> (24 - 8*i);
    reply[16] = 10; reply[19] = 5;
    memcpy(reply + 28, DHCP_CHADDR, 6);
    uint8_t options[] = {99,130,83,99, 53,1,type, 51,4,0,0,0,8, 255};
    memcpy(reply + 236, options, sizeof(options));
    received = 236 + sizeof(options);
}
static void tick(unsigned seconds)
{
    while (seconds--) DHCP_time_handler();
}
static unsigned leases;
static void assigned(void) { ++leases; }
int main(void)
{
    uint8_t uid[12] = {0}, a[6], b[6];
    hat_mac_from_uid(a, uid);
    assert((a[0] & 3) == 2);
    for (int i = 0; i < 12; ++i) {
        uid[i] = 1;
        hat_mac_from_uid(b, uid);
        assert(memcmp(a, b, 6));
        uid[i] = 0;
    }
    _Alignas(4) uint8_t buf[RIP_MSG_SIZE];
    DHCP_init(6, buf);
    reg_dhcp_cbfunc(assigned, assigned, NULL);
    DHCP_run();
    for (int i = -1; i < 250; ++i) {
        reply_with(DHCP_OFFER);
        received = i;
        assert(parseDHCPMSG() == 0 && dhcp_lease_time == INFINITE_LEASETIME);
    }
    reply_with(DHCP_OFFER);
    tail_bytes = 1;
    assert(!parseDHCPMSG() && closed == 2);
    tail_bytes = 0;
    reply_with(DHCP_OFFER);
    reply[4] ^= 1;
    assert(!parseDHCPMSG());
    reply_with(DHCP_OFFER);
    DHCP_run();
    assert(dhcp_state == STATE_DHCP_REQUEST);
    reply_with(DHCP_ACK);
    DHCP_run();
    assert(leases == 1 && dhcp_state == STATE_DHCP_LEASED);
    tick(4);
    DHCP_run();
    assert(dhcp_state == STATE_DHCP_REREQUEST && renewals == 1);
    reply_with(DHCP_ACK);
    pending = true;
    assert(DHCP_run() == DHCP_IP_LEASED && received && leases == 1);
    pending = false;
    DHCP_run();
    assert(leases == 2 && dhcp_state == STATE_DHCP_LEASED);
    tick(4);
    DHCP_run();
    tick(4);
    assert(DHCP_run() == DHCP_FAILED);
    dhcp_state = STATE_DHCP_REREQUEST;
    lease_start = lease_seconds;
    reply_with(DHCP_NAK);
    assert(DHCP_run() == DHCP_FAILED);
}
