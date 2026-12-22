//*****************************************************************************
//
//! \file w5300.h
//! \brief W5300 HAL implement File.
//! \version 1.0.0
//! \date 2015/05/01
//! \par  Revision history
//!       <2015/05/01> 1st Released for integrating with ioLibrary
//!        Download the latest version directly from GitHub. Please visit the our GitHub repository for ioLibrary.
//!        >> https://github.com/Wiznet/ioLibrary_Driver
//! \author MidnightCow
//! \copyright
//!
//! Copyright (c)  2015, WIZnet Co., LTD.
//! All rights reserved.
//!
//! Redistribution and use in source and binary forms, with or without
//! modification, are permitted provided that the following conditions
//! are met:
//!
//!     * Redistributions of source code must retain the above copyright
//! notice, this list of conditions and the following disclaimer.
//!     * Redistributions in binary form must reproduce the above copyright
//! notice, this list of conditions and the following disclaimer in the
//! documentation and/or other materials provided with the distribution.
//!     * Neither the name of the <ORGANIZATION> nor the names of its
//! contributors may be used to endorse or promote products derived
//! from this software without specific prior written permission.
//!
//! THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
//! AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//! IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//! ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//! LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//! CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//! SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//! INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//! CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//! ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
//! THE POSSIBILITY OF SUCH DAMAGE.
//
//*****************************************************************************

#include <stdint.h>
#include "wizchip_conf.h"

#if _WIZCHIP_ == 5300

extern uint8_t sock_remained_byte[_WIZCHIP_SOCK_NUM_];
extern uint8_t sock_pack_info[_WIZCHIP_SOCK_NUM_];

/* socket.h cannot be included here without creating a vendor header cycle. */
#define W5300_PACK_FIFOBYTE 0x02U


/***********************
    Basic I/O  Function
 ***********************/

#if !K1_HAT_DIRECT_FMC
void     WIZCHIP_WRITE(uint32_t AddrSel, uint16_t wb) {
    WIZCHIP_CRITICAL_ENTER();
    WIZCHIP.CS._select();

#if ( (_WIZCHIP_IO_MODE_ == _WIZCHIP_IO_MODE_BUS_DIR_) )
#if(_WIZCHIP_IO_BUS_WIDTH_ == 8)
    WIZCHIP.IF.BUS._write_data(AddrSel, (uint8_t)(wb >> 8));
    WIZCHIP.IF.BUS._write_data(WIZCHIP_OFFSET_INC(AddrSel, 1), (uint8_t)wb);
#elif(_WIZCHIP_IO_BUS_WIDTH_ == 16)
    WIZCHIP.IF.BUS._write_data(AddrSel,  wb);
#else
#error "Abnoraml _WIZCHIP_IO_BUS_WIDTH_. Should be 8 or 16"
#endif
#elif ( (_WIZCHIP_IO_MODE_ == _WIZCHIP_IO_MODE_BUS_INDIR_) )
#if(_WIZCHIP_IO_BUS_WIDTH_ == 8)
    WIZCHIP.IF.BUS._write_data(IDM_AR, (uint8_t)(AddrSel >> 8));
    WIZCHIP.IF.BUS._write_data(WIZCHIP_OFFSET_INC(IDM_AR, 1), (uint8_t)AddrSel);
    WIZCHIP.IF.BUS._write_data(IDM_DR, (uint8_t)(wb >> 8));
    WIZCHIP.IF.BUS._write_data(WIZCHIP_OFFSET_INC(IDM_DR, 1), (uint8_t)wb);
#elif(_WIZCHIP_IO_BUS_WIDTH_ == 16)
    WIZCHIP.IF.BUS._write_data(IDM_AR, (uint16_t)AddrSel);
    WIZCHIP.IF.BUS._write_data(IDM_DR, wb);
#else
#error "Abnoraml _WIZCHIP_IO_BUS_WIDTH_. Should be 8 or 16"
#endif
#else
#error "Unknown _WIZCHIP_IO_MODE_ in W5300. !!!"
#endif

    WIZCHIP.CS._deselect();
    WIZCHIP_CRITICAL_EXIT();
}

uint16_t WIZCHIP_READ(uint32_t AddrSel) {
    uint16_t ret;

    WIZCHIP_CRITICAL_ENTER();
    WIZCHIP.CS._select();

#if ( (_WIZCHIP_IO_MODE_ == _WIZCHIP_IO_MODE_BUS_DIR_) )
#if (_WIZCHIP_IO_BUS_WIDTH_ == 8)
    ret = (((uint16_t)WIZCHIP.IF.BUS._read_data(AddrSel)) << 8) |
          (((uint16_t)WIZCHIP.IF.BUS._read_data(WIZCHIP_OFFSET_INC(AddrSel, 1))) & 0x00FF) ;
#elif(_WIZCHIP_IO_BUS_WIDTH_ == 16)
    ret = WIZCHIP.IF.BUS._read_data(AddrSel);
#else
#error "Abnoraml _WIZCHIP_IO_BUS_WIDTH_. Should be 8 or 16"
#endif
#elif ( (_WIZCHIP_IO_MODE_ == _WIZCHIP_IO_MODE_BUS_INDIR_) )
#if(_WIZCHIP_IO_BUS_WIDTH_ == 8)
    WIZCHIP.IF.BUS._write_data(IDM_AR, (uint8_t)(AddrSel >> 8));
    WIZCHIP.IF.BUS._write_data(WIZCHIP_OFFSET_INC(IDM_AR, 1), (uint8_t)AddrSel);
    ret = (((uint16_t)WIZCHIP.IF.BUS._read_data(IDM_DR)) << 8) |
          (((uint16_t)WIZCHIP.IF.BUS._read_data(WIZCHIP_OFFSET_INC(IDM_DR, 1))) & 0x00FF);
#elif(_WIZCHIP_IO_BUS_WIDTH_ == 16)
    WIZCHIP.IF.BUS._write_data(IDM_AR, (uint16_t)AddrSel);
    ret = WIZCHIP.IF.BUS._read_data(IDM_DR);
#else
#error "Abnoraml _WIZCHIP_IO_BUS_WIDTH_. Should be 8 or 16"
#endif
#else
#error "Unknown _WIZCHIP_IO_MODE_ in W5300. !!!"
#endif

    WIZCHIP.CS._deselect();
    WIZCHIP_CRITICAL_EXIT();
    return ret;
}


#endif /* !K1_HAT_DIRECT_FMC */

void setTMSR(uint8_t sn, uint8_t tmsr) {
    uint16_t tmem;
    tmem = WIZCHIP_READ(WIZCHIP_OFFSET_INC(TMS01R, (sn & 0xFE)));
    if (sn & 0x01) {
        tmem = (tmem & 0xFF00) | (((uint16_t)tmsr) & 0x00FF) ;
    } else {
        tmem = (tmem & 0x00FF) | (((uint16_t)tmsr) << 8) ;
    }
    WIZCHIP_WRITE(WIZCHIP_OFFSET_INC(TMS01R, (sn & 0xFE)), tmem);
}

uint8_t getTMSR(uint8_t sn) {
    if (sn & 0x01) {
        return (uint8_t)(WIZCHIP_READ(WIZCHIP_OFFSET_INC(TMS01R, (sn & 0xFE))) & 0x00FF);
    }
    return (uint8_t)(WIZCHIP_READ(WIZCHIP_OFFSET_INC(TMS01R, (sn & 0xFE))) >> 8);
}

void setRMSR(uint8_t sn, uint8_t rmsr) {
    uint16_t rmem;
    rmem = WIZCHIP_READ(WIZCHIP_OFFSET_INC(RMS01R, (sn & 0xFE)));
    if (sn & 0x01) {
        rmem = (rmem & 0xFF00) | (((uint16_t)rmsr) & 0x00FF) ;
    } else {
        rmem = (rmem & 0x00FF) | (((uint16_t)rmsr) << 8) ;
    }
    WIZCHIP_WRITE(WIZCHIP_OFFSET_INC(RMS01R, (sn & 0xFE)), rmem);
}

uint8_t getRMSR(uint8_t sn) {
    if (sn & 0x01) {
        return (uint8_t)(WIZCHIP_READ(WIZCHIP_OFFSET_INC(RMS01R, (sn & 0xFE))) & 0x00FF);
    }
    return (uint8_t)(WIZCHIP_READ(WIZCHIP_OFFSET_INC(RMS01R, (sn & 0xFE))) >> 8);
}

#define W5300_COUNTER_SNAPSHOT_LIMIT 4u

static uint8_t w5300_read_stable_counter(uint32_t address, uint32_t *value,
                                         uint8_t allow_empty_hint)
{
    uint32_t previous;

    if (value == 0) {
        return 0u;
    }

    previous = w5300_read_split_counter(address);
    /* Only a periodic RX poll may defer an arrival to the next visit.
     * Drain/baud/session decisions always require two matching samples. */
    if (allow_empty_hint && previous == 0u) {
        *value = 0u;
        return 1u;
    }
    for (uint8_t sample = 1u; sample < W5300_COUNTER_SNAPSHOT_LIMIT; sample++) {
        const uint32_t current = w5300_read_split_counter(address);
        if (current == previous) {
            *value = current;
            return 1u;
        }
        previous = current;
    }

    *value = 0u;
    return 0u;
}

uint8_t getSn_TX_FSR_bounded(uint8_t sn, uint32_t *free_size)
{
    if (free_size == 0 || sn >= _WIZCHIP_SOCK_NUM_) {
        return 0u;
    }
    return w5300_read_stable_counter(Sn_TX_FSR(sn), free_size, 0u);
}

uint32_t getSn_TX_FSR(uint8_t sn)
{
    uint32_t free_size = 0u;
    (void)getSn_TX_FSR_bounded(sn, &free_size);
    return free_size;
}

static uint8_t w5300_read_rx_size(uint8_t sn, uint32_t *received_size, uint8_t allow_empty_hint)
{
    if (received_size == 0 || sn >= _WIZCHIP_SOCK_NUM_) {
        return 0u;
    }
    if (w5300_read_stable_counter(Sn_RX_RSR(sn), received_size, allow_empty_hint) == 0u) {
        return 0u;
    }

    *received_size +=
        (uint32_t)((sock_pack_info[sn] & W5300_PACK_FIFOBYTE) ? 1u : 0u);
    return 1u;
}

uint8_t getSn_RX_RSR_bounded(uint8_t sn, uint32_t *received_size)
{
    return w5300_read_rx_size(sn, received_size, 0u);
}

uint32_t w5300_poll_rx_size(uint8_t sn)
{
    uint32_t received_size = 0u;
    (void)w5300_read_rx_size(sn, &received_size, 1u);
    return received_size;
}

uint32_t getSn_RX_RSR(uint8_t sn)
{
    uint32_t received_size = 0u;
    (void)getSn_RX_RSR_bounded(sn, &received_size);
    return received_size;
}


/* The FIFO is a fixed 16-bit register. Only the RAM side of the transfer
 * can use word accesses. Byte expressions also handle unaligned buffers. */
void wiz_send_data(uint8_t sn, const uint8_t *data, uint32_t len)
{
    if (data == 0 || len == 0u) {
        return;
    }
    const uint8_t *end = data + (len & ~3u);
    while (data != end) {
        uint32_t pair = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
                        ((uint32_t)data[2] << 8) | data[3];
        setSn_TX_FIFOR(sn, (uint16_t)(pair >> 16));
        setSn_TX_FIFOR(sn, (uint16_t)pair);
        data += 4;
    }
    if (len & 2u) {
        setSn_TX_FIFOR(sn, ((uint16_t)data[0] << 8) | data[1]);
        data += 2;
    }
    if (len & 1u) {
        setSn_TX_FIFOR(sn, (uint16_t)data[0] << 8);
    }
}

void wiz_recv_data(uint8_t sn, uint8_t *data, uint32_t len)
{
    uint16_t word = 0;
    if (len == 0u) {
        return;
    }
    const uint8_t *end = data + (len & ~3u);
    while (data != end) {
        uint16_t first = getSn_RX_FIFOR(sn);
        word = getSn_RX_FIFOR(sn);
        uint32_t pair = ((uint32_t)first << 16) | word;
        data[0] = (uint8_t)(pair >> 24);
        data[1] = (uint8_t)(pair >> 16);
        data[2] = (uint8_t)(pair >> 8);
        data[3] = (uint8_t)pair;
        data += 4;
    }
    if (len & 2u) {
        word = getSn_RX_FIFOR(sn);
        *data++ = (uint8_t)(word >> 8);
        *data++ = (uint8_t)word;
    }
    if (len & 1u) {
        word = getSn_RX_FIFOR(sn);
        *data = (uint8_t)(word >> 8);
    }
    /* A following TCP read may own the low byte of the last word. */
    sock_remained_byte[sn] = (uint8_t)word;
}

void wiz_recv_ignore(uint8_t sn, uint32_t len) {
    uint32_t i = 0;
    for (i = 0; i < len ; i += 2) {
        getSn_RX_FIFOR(sn);
    }
}


#endif
