// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <assert.h>
#include <stdint.h>
#include <string.h>
#define _WIZCHIP_ 5300
#define SOCK_UDP 1
#define Sn_MR_UDP 2
#define SO_REMAINSIZE 3
#define SOCKERR_TIMEOUT -13
#define MR_RST 128
#define getMR() 0
#define setMR(x) ((void)(x))
#define getRCR() 0
#define setRCR(x) ((void)(x))
#define getSHAR(p) memset(p, 1, 6)
#define setSHAR(p) ((void)(p))
#define setSIPR(p) ((void)(p))
#define setGAR(p) ((void)(p))
#define setSUBR(p) ((void)(p))
#define getSn_SR(s) SOCK_UDP
#define getRTR() 2000u
#define socket_set_bounded_rx_counter(s, v) ((void)0)
#define w5300_poll_rx_size(s) (received != 0)
#define socket(s,m,p,f) ((void)0)
#define close(s) (++closed)
#define sendto(s,b,n,a,p) send_mock(a)
static unsigned closed, requests;
static int32_t received;
static uint16_t tail_bytes;
static uint8_t reply[548];
static int32_t send_mock(const uint8_t *addr) { (void)addr; ++requests; return SOCKERR_TIMEOUT; }
static int getsockopt(uint8_t s, int opt, uint16_t *out)
{
    assert(s == 6 && opt == SO_REMAINSIZE);
    *out = tail_bytes;
    return 1;
}
static int32_t recvfrom(uint8_t s, uint8_t *buf, uint16_t len, uint8_t *addr, uint16_t *port)
{
    assert(s == 6 && len <= sizeof(reply));
    memset(addr, 1, 4);
    *port = 67;
    if (received > 0) memcpy(buf, reply, received);
    int32_t n = received;
    received = 0;
    return n;
}
