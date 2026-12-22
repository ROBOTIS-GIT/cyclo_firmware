/**
 * @file dxl_protocol.c
 * @brief Dynamixel Protocol 2.0 implementation
 *
 * Implements byte stuffing and packet utilities for Protocol 2.0.
 * CRC-16 functions are provided separately in dxl_crc_sw.c (software)
 * or hardware-specific HAL files that override the weak symbols.
 */

#include "dxl_protocol.h"
#include "dxl_packet_bytes.h"
#include <string.h>

/*============================================================================*/
/* Byte Stuffing Functions                                                    */
/*============================================================================*/

bool dxl_needs_stuffing(const uint8_t *data, uint16_t length)
{
    return dxl_find_marker(data, length, false) != length;
}

uint16_t dxl_add_stuffing(uint8_t *packet, uint16_t length)
{
    if (length < DXL_MIN_INST_PACKET_SIZE) return length;
    const uint16_t field = dxl_get_packet_length(packet);
    if (field != length - DXL_PKT_INSTRUCTION) return length;

    /* Count complete markers without including the header or the CRC. */
    const uint16_t end = length - 2u;
    uint16_t extra = 0u;
    for (uint16_t at = DXL_PKT_INSTRUCTION; at < end;) {
        const uint16_t fd = dxl_find_marker(packet + at, end - at, false);
        if (fd == end - at) break;
        ++extra;
        at += fd + 1u;
    }
    if (!extra || length > UINT16_MAX - extra) return length;

    /* The caller provides expansion space. Move backward, leaving the
     * prefix before the first marker untouched. */
    const uint16_t expanded = length + extra;
    uint16_t dst = expanded;
    for (uint16_t src = length; dst != src; ) {
        const uint8_t byte = packet[--src];
        packet[--dst] = byte;
        if (src < end && src >= DXL_PKT_INSTRUCTION + 2u && byte == 0xfdu &&
            packet[src - 1u] == 0xffu && packet[src - 2u] == 0xffu) {
            packet[--dst] = 0xfdu;
        }
    }

    packet[DXL_PKT_LENGTH_L] = DXL_LOBYTE(field + extra);
    packet[DXL_PKT_LENGTH_H] = DXL_HIBYTE(field + extra);
    return expanded;
}

uint16_t dxl_remove_stuffing(uint8_t *packet, uint16_t length)
{
    if (length < DXL_MIN_INST_PACKET_SIZE) return length;
    const uint16_t field = dxl_get_packet_length(packet);
    if (field < 3u || field > length - DXL_PKT_INSTRUCTION) return length;

    /* Do not touch the packet until a stuffed byte actually needs removing.
     * Scan only the body, and move both CRC bytes with the final span. */
    uint8_t *body = packet + DXL_PKT_INSTRUCTION;
    const uint16_t end = field - 2u;
    uint16_t from = 0u, to = 0u;
    for (;;) {
        const uint16_t remaining = end - from;
        const uint16_t fd = dxl_find_marker(body + from, remaining, true);
        if (fd == remaining) break;
        if (to != from) memmove(body + to, body + from, fd + 1u);
        to += fd + 1u;
        from += fd + 2u;
    }
    if (to == from) return dxl_get_total_packet_size(field);
    memmove(body + to, body + from, field - from);
    const uint16_t normalized = field - (from - to);
    packet[DXL_PKT_LENGTH_L] = DXL_LOBYTE(normalized);
    packet[DXL_PKT_LENGTH_H] = DXL_HIBYTE(normalized);
    return dxl_get_total_packet_size(normalized);
}

/*============================================================================*/
/* Packet Building Utilities                                                  */
/*============================================================================*/

/**
 * @brief Build a basic packet header
 */
void dxl_build_packet_header(uint8_t *packet, uint8_t id, uint16_t length, uint8_t instruction)
{
    packet[DXL_PKT_HEADER0] = DXL_HEADER_0;
    packet[DXL_PKT_HEADER1] = DXL_HEADER_1;
    packet[DXL_PKT_HEADER2] = DXL_HEADER_2;
    packet[DXL_PKT_RESERVED] = DXL_RESERVED;
    packet[DXL_PKT_ID] = id;
    packet[DXL_PKT_LENGTH_L] = DXL_LOBYTE(length);
    packet[DXL_PKT_LENGTH_H] = DXL_HIBYTE(length);
    packet[DXL_PKT_INSTRUCTION] = instruction;
}

/**
 * @brief Finalize packet by calculating and appending CRC
 * @param packet Packet buffer
 * @param total_length Total packet length (excluding CRC bytes)
 * @return Final packet length including CRC
 */
uint16_t dxl_finalize_packet(uint8_t *packet, uint16_t total_length)
{
    /* Calculate CRC over entire packet except CRC bytes */
    uint16_t crc = dxl_crc16_calc(0, packet, total_length);

    /* Append CRC (little-endian) */
    packet[total_length] = DXL_LOBYTE(crc);
    packet[total_length + 1] = DXL_HIBYTE(crc);

    return total_length + 2;
}

/**
 * @brief Validate packet CRC
 * @param packet Packet buffer
 * @param length Total packet length (including CRC)
 * @return true if CRC is valid, false otherwise
 */
bool dxl_validate_packet_crc(const uint8_t *packet, uint16_t length)
{
    if (length < DXL_MIN_INST_PACKET_SIZE) {
        return false;
    }

    /* Calculate CRC over packet excluding the 2 CRC bytes */
    uint16_t calc_crc = dxl_crc16_calc(0, packet, length - 2);

    /* Get CRC from packet (little-endian) */
    uint16_t pkt_crc = DXL_MAKEWORD(packet[length - 2], packet[length - 1]);

    return (calc_crc == pkt_crc);
}
