/**
 * @file test_utils.c
 * @brief Test utility functions implementation
 */

#include "test_utils.h"
#include "dxl_protocol.h"
#include <stdio.h>
#include <string.h>

/* External functions from dxl_protocol.c */
extern void dxl_build_packet_header(uint8_t *packet, uint8_t id, uint16_t length, uint8_t instruction);
extern uint16_t dxl_finalize_packet(uint8_t *packet, uint16_t total_length);
extern bool dxl_validate_packet_crc(const uint8_t *packet, uint16_t length);

/*============================================================================*/
/* Packet Building                                                            */
/*============================================================================*/

uint16_t test_build_instruction_packet(uint8_t *buffer, uint8_t id, 
                                        uint8_t instruction,
                                        const uint8_t *params, uint16_t param_len)
{
    /* Header */
    buffer[DXL_PKT_HEADER0] = DXL_HEADER_0;
    buffer[DXL_PKT_HEADER1] = DXL_HEADER_1;
    buffer[DXL_PKT_HEADER2] = DXL_HEADER_2;
    buffer[DXL_PKT_RESERVED] = DXL_RESERVED;
    buffer[DXL_PKT_ID] = id;
    
    /* Length: Instruction(1) + Params(N) + CRC(2) */
    uint16_t length = param_len + 3;
    buffer[DXL_PKT_LENGTH_L] = DXL_LOBYTE(length);
    buffer[DXL_PKT_LENGTH_H] = DXL_HIBYTE(length);
    
    /* Instruction */
    buffer[DXL_PKT_INSTRUCTION] = instruction;
    
    /* Parameters */
    if (params != NULL && param_len > 0) {
        memcpy(&buffer[DXL_PKT_PARAMETER0], params, param_len);
    }
    
    /* Calculate total packet length before CRC */
    uint16_t total_before_crc = 8 + param_len;  /* Header(4) + ID + Len(2) + Inst + Params */
    
    /* Add CRC */
    uint16_t crc = dxl_crc16_calc(0, buffer, total_before_crc);
    buffer[total_before_crc] = DXL_LOBYTE(crc);
    buffer[total_before_crc + 1] = DXL_HIBYTE(crc);
    
    return total_before_crc + 2;
}

uint16_t test_build_ping_packet(uint8_t *buffer, uint8_t id)
{
    return test_build_instruction_packet(buffer, id, DXL_INST_PING, NULL, 0);
}

uint16_t test_build_read_packet(uint8_t *buffer, uint8_t id, 
                                uint16_t address, uint16_t length)
{
    uint8_t params[4];
    params[0] = DXL_LOBYTE(address);
    params[1] = DXL_HIBYTE(address);
    params[2] = DXL_LOBYTE(length);
    params[3] = DXL_HIBYTE(length);
    
    return test_build_instruction_packet(buffer, id, DXL_INST_READ, params, 4);
}

uint16_t test_build_write_packet(uint8_t *buffer, uint8_t id,
                                 uint16_t address, const uint8_t *data, uint16_t length)
{
    uint8_t params[DXL_MAX_PARAM_SIZE];
    params[0] = DXL_LOBYTE(address);
    params[1] = DXL_HIBYTE(address);
    
    if (data != NULL && length > 0) {
        memcpy(&params[2], data, length);
    }
    
    return test_build_instruction_packet(buffer, id, DXL_INST_WRITE, params, 2 + length);
}

uint16_t test_build_sync_read_packet(uint8_t *buffer, uint16_t address,
                                      uint16_t length, const uint8_t *ids, uint8_t id_count)
{
    uint8_t params[DXL_MAX_PARAM_SIZE];
    params[0] = DXL_LOBYTE(address);
    params[1] = DXL_HIBYTE(address);
    params[2] = DXL_LOBYTE(length);
    params[3] = DXL_HIBYTE(length);
    
    if (ids != NULL && id_count > 0) {
        memcpy(&params[4], ids, id_count);
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID, 
                                         DXL_INST_SYNC_READ, params, 4 + id_count);
}

uint16_t test_build_sync_write_packet(uint8_t *buffer, uint16_t address,
                                       uint16_t data_length, 
                                       const uint8_t *ids, const uint8_t *data,
                                       uint8_t device_count)
{
    uint8_t params[DXL_MAX_PARAM_SIZE];
    params[0] = DXL_LOBYTE(address);
    params[1] = DXL_HIBYTE(address);
    params[2] = DXL_LOBYTE(data_length);
    params[3] = DXL_HIBYTE(data_length);
    
    uint16_t offset = 4;
    for (uint8_t i = 0; i < device_count; i++) {
        params[offset++] = ids[i];
        memcpy(&params[offset], &data[i * data_length], data_length);
        offset += data_length;
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID,
                                         DXL_INST_SYNC_WRITE, params, offset);
}

uint16_t test_build_fast_sync_read_packet(uint8_t *buffer, uint16_t address,
                                          uint16_t length, const uint8_t *ids, 
                                          uint8_t id_count)
{
    uint8_t params[DXL_MAX_PARAM_SIZE];
    params[0] = DXL_LOBYTE(address);
    params[1] = DXL_HIBYTE(address);
    params[2] = DXL_LOBYTE(length);
    params[3] = DXL_HIBYTE(length);
    
    if (ids != NULL && id_count > 0) {
        memcpy(&params[4], ids, id_count);
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID, 
                                         DXL_INST_FAST_SYNC_READ, params, 4 + id_count);
}

uint16_t test_build_bulk_read_packet(uint8_t *buffer, 
                                     const uint8_t *ids, const uint16_t *addresses,
                                     const uint16_t *lengths, uint8_t count)
{
    uint8_t params[DXL_MAX_PARAM_SIZE];
    uint16_t offset = 0;
    
    for (uint8_t i = 0; i < count; i++) {
        params[offset++] = ids[i];
        params[offset++] = DXL_LOBYTE(addresses[i]);
        params[offset++] = DXL_HIBYTE(addresses[i]);
        params[offset++] = DXL_LOBYTE(lengths[i]);
        params[offset++] = DXL_HIBYTE(lengths[i]);
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID,
                                         DXL_INST_BULK_READ, params, offset);
}

uint16_t test_build_fast_bulk_read_packet(uint8_t *buffer,
                                          const uint8_t *ids, const uint16_t *addresses,
                                          const uint16_t *lengths, uint8_t count)
{
    uint8_t params[DXL_MAX_PARAM_SIZE];
    uint16_t offset = 0;
    
    for (uint8_t i = 0; i < count; i++) {
        params[offset++] = ids[i];
        params[offset++] = DXL_LOBYTE(addresses[i]);
        params[offset++] = DXL_HIBYTE(addresses[i]);
        params[offset++] = DXL_LOBYTE(lengths[i]);
        params[offset++] = DXL_HIBYTE(lengths[i]);
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID,
                                         DXL_INST_FAST_BULK_READ, params, offset);
}

/*============================================================================*/
/* Packet Validation                                                          */
/*============================================================================*/

bool test_validate_status_packet(const uint8_t *buffer, uint16_t length,
                                 uint8_t expected_id, uint8_t expected_error)
{
    /* Check minimum length */
    if (length < DXL_MIN_STATUS_PACKET_SIZE) {
        return false;
    }
    
    /* Check header */
    if (buffer[DXL_PKT_HEADER0] != DXL_HEADER_0 ||
        buffer[DXL_PKT_HEADER1] != DXL_HEADER_1 ||
        buffer[DXL_PKT_HEADER2] != DXL_HEADER_2 ||
        buffer[DXL_PKT_RESERVED] != DXL_RESERVED) {
        return false;
    }
    
    /* Check ID */
    if (buffer[DXL_PKT_ID] != expected_id) {
        return false;
    }
    
    /* Check instruction (should be STATUS = 0x55) */
    if (buffer[DXL_PKT_INSTRUCTION] != DXL_INST_STATUS) {
        return false;
    }
    
    /* Check error */
    if (buffer[DXL_PKT_ERROR] != expected_error) {
        return false;
    }
    
    /* Validate CRC */
    if (!dxl_validate_packet_crc(buffer, length)) {
        return false;
    }
    
    return true;
}

uint8_t test_get_status_error(const uint8_t *buffer)
{
    return buffer[DXL_PKT_ERROR];
}

const uint8_t* test_get_status_params(const uint8_t *buffer, uint16_t *param_len)
{
    uint16_t length = DXL_MAKEWORD(buffer[DXL_PKT_LENGTH_L], buffer[DXL_PKT_LENGTH_H]);
    /* Length = Inst(1) + Error(1) + Params(N) + CRC(2) */
    /* So param_len = length - 4 */
    if (param_len != NULL) {
        *param_len = (length > 4) ? (length - 4) : 0;
    }
    return &buffer[DXL_PKT_STATUS_PARAM0];
}

const uint8_t* test_get_fast_status_data(const uint8_t *buffer, uint16_t total_len,
                                         uint16_t *data_len,
                                         uint8_t *error, uint8_t *device_id)
{
    /*
     * Full fast status packet format:
     * [Header(4)][BroadcastID(1)][Length(2)][0x55(1)][ERR(1)][ID(1)][Data(N)][CRC(2)]
     * Total = 12 + N  =>  N = total_len - 12
     *
     * For multi-device Fast Sync/Bulk Read, the Length field accounts for ALL
     * devices, but only the first device's portion is transmitted.  Use the
     * actual captured length instead.
     */
    if (error != NULL) {
        *error = buffer[8];
    }
    if (device_id != NULL) {
        *device_id = buffer[9];
    }
    if (data_len != NULL) {
        *data_len = (total_len > 12) ? (total_len - 12) : 0;
    }
    
    return &buffer[10];
}

const uint8_t* test_get_deferred_fast_data(const uint8_t *buffer, uint16_t total_len,
                                           uint16_t *data_len,
                                           uint8_t *error, uint8_t *device_id)
{
    /* Deferred format: [ERR(1)][ID(1)][Data(N)][CRC(2)] */
    if (error != NULL) {
        *error = buffer[0];
    }
    if (device_id != NULL) {
        *device_id = buffer[1];
    }
    if (data_len != NULL) {
        *data_len = (total_len > 4) ? (total_len - 4) : 0;
    }
    return &buffer[2];
}

/*============================================================================*/
/* Debug Utilities                                                            */
/*============================================================================*/

void test_print_packet(const uint8_t *buffer, uint16_t length)
{
    printf("Packet (%d bytes): ", length);
    for (uint16_t i = 0; i < length; i++) {
        printf("%02X ", buffer[i]);
    }
    printf("\n");
}

bool test_compare_packets(const uint8_t *pkt1, uint16_t len1,
                         const uint8_t *pkt2, uint16_t len2)
{
    if (len1 != len2) {
        return false;
    }
    return (memcmp(pkt1, pkt2, len1) == 0);
}
