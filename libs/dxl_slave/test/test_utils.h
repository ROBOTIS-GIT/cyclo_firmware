/**
 * @file test_utils.h
 * @brief Test utility functions for Dynamixel slave testing
 */

#ifndef TEST_UTILS_H
#define TEST_UTILS_H

#include <stdint.h>
#include <stdbool.h>
#include "dxl_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================*/
/* Packet Building Utilities                                                  */
/*============================================================================*/

/**
 * @brief Build a complete instruction packet for testing
 * @param buffer Output buffer
 * @param id Target device ID
 * @param instruction Instruction opcode
 * @param params Parameter data
 * @param param_len Length of parameters
 * @return Total packet length
 */
uint16_t test_build_instruction_packet(uint8_t *buffer, uint8_t id, 
                                        uint8_t instruction,
                                        const uint8_t *params, uint16_t param_len);

/**
 * @brief Build a Ping instruction packet
 */
uint16_t test_build_ping_packet(uint8_t *buffer, uint8_t id);

/**
 * @brief Build a Read instruction packet
 */
uint16_t test_build_read_packet(uint8_t *buffer, uint8_t id, 
                                uint16_t address, uint16_t length);

/**
 * @brief Build a Write instruction packet
 */
uint16_t test_build_write_packet(uint8_t *buffer, uint8_t id,
                                 uint16_t address, const uint8_t *data, uint16_t length);

/**
 * @brief Build a Sync Read instruction packet
 */
uint16_t test_build_sync_read_packet(uint8_t *buffer, uint16_t address,
                                      uint16_t length, const uint8_t *ids, uint8_t id_count);

/**
 * @brief Build a Sync Write instruction packet
 */
uint16_t test_build_sync_write_packet(uint8_t *buffer, uint16_t address,
                                       uint16_t data_length, 
                                       const uint8_t *ids, const uint8_t *data,
                                       uint8_t device_count);

/**
 * @brief Build a Fast Sync Read instruction packet
 */
uint16_t test_build_fast_sync_read_packet(uint8_t *buffer, uint16_t address,
                                          uint16_t length, const uint8_t *ids, 
                                          uint8_t id_count);

/**
 * @brief Build a Bulk Read instruction packet
 */
uint16_t test_build_bulk_read_packet(uint8_t *buffer, 
                                     const uint8_t *ids, const uint16_t *addresses,
                                     const uint16_t *lengths, uint8_t count);

/**
 * @brief Build a Fast Bulk Read instruction packet
 */
uint16_t test_build_fast_bulk_read_packet(uint8_t *buffer,
                                          const uint8_t *ids, const uint16_t *addresses,
                                          const uint16_t *lengths, uint8_t count);

/*============================================================================*/
/* Packet Validation Utilities                                                */
/*============================================================================*/

/**
 * @brief Validate a status packet
 * @param buffer Packet buffer
 * @param length Packet length
 * @param expected_id Expected device ID
 * @param expected_error Expected error code
 * @return true if packet is valid and matches expectations
 */
bool test_validate_status_packet(const uint8_t *buffer, uint16_t length,
                                 uint8_t expected_id, uint8_t expected_error);

/**
 * @brief Get error code from status packet
 */
uint8_t test_get_status_error(const uint8_t *buffer);

/**
 * @brief Get parameter data from status packet
 */
const uint8_t* test_get_status_params(const uint8_t *buffer, uint16_t *param_len);

/**
 * @brief Get data from combined fast status packet (Fast Sync/Bulk Read response)
 *
 * Full packet format: [Header(4)][ID=0xFE(1)][Length(2)][Inst=0x55(1)]
 *                     [ERR(1)][ID(1)][Data(N)][CRC(2)]
 * Total = 12 + N, so N = total_len - 12.
 *
 * @param buffer    Packet buffer
 * @param total_len Actual captured packet length in bytes
 * @param data_len  Output: length of actual data (excluding ERR, ID, CRC)
 * @param error     Output: error code (can be NULL)
 * @param device_id Output: device ID (can be NULL)
 * @return Pointer to start of actual data
 */
const uint8_t* test_get_fast_status_data(const uint8_t *buffer, uint16_t total_len,
                                         uint16_t *data_len,
                                         uint8_t *error, uint8_t *device_id);

/**
 * @brief Get data from a deferred (headerless) fast status entry
 *
 * Deferred format: [ERR(1)][ID(1)][Data(N)][CRC(2)]
 *
 * @param buffer    Raw deferred response bytes
 * @param total_len Total captured length
 * @param data_len  Output: length of actual data
 * @param error     Output: error code (can be NULL)
 * @param device_id Output: device ID (can be NULL)
 * @return Pointer to start of actual data
 */
const uint8_t* test_get_deferred_fast_data(const uint8_t *buffer, uint16_t total_len,
                                           uint16_t *data_len,
                                           uint8_t *error, uint8_t *device_id);

/*============================================================================*/
/* Debug Utilities                                                            */
/*============================================================================*/

/**
 * @brief Print packet contents in hex format
 */
void test_print_packet(const uint8_t *buffer, uint16_t length);

/**
 * @brief Compare two packets
 */
bool test_compare_packets(const uint8_t *pkt1, uint16_t len1,
                         const uint8_t *pkt2, uint16_t len2);

#ifdef __cplusplus
}
#endif

#endif /* TEST_UTILS_H */
