/**
 * @file dxl_protocol.h
 * @brief Dynamixel Protocol 2.0 constants and packet structures
 *
 * This file contains all protocol-level definitions including:
 * - Packet field offsets
 * - Instruction opcodes
 * - Error codes
 * - Communication result codes
 * - Utility macros
 */

#ifndef DXL_PROTOCOL_H
#define DXL_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================*/
/* Configuration                                                              */
/*============================================================================*/

/**
 * Maximum packet size - must accommodate large sync/bulk operations
 *
 * Calculations for common scenarios:
 * - Sync write 30 devices × 20 bytes = 4 + 30*(1+20) = 634 bytes
 * - Bulk write 30 devices × 20 bytes = 30*(5+20) = 750 bytes
 * - Sync write 30 devices × 30 bytes = 4 + 30*(1+30) = 934 bytes
 *
 * Default: 1024 bytes (handles most real-world scenarios)
 * Can be overridden at compile time: -DDXL_MAX_PACKET_SIZE=2048
 */
#ifndef DXL_MAX_PACKET_SIZE
#define DXL_MAX_PACKET_SIZE         1024
#endif

#ifndef DXL_MAX_PARAM_SIZE
#define DXL_MAX_PARAM_SIZE          (DXL_MAX_PACKET_SIZE - 11)  /* Max parameters in packet */
#endif

/*============================================================================*/
/* Protocol Constants                                                         */
/*============================================================================*/

/* Header bytes */
#define DXL_HEADER_0                0xFF
#define DXL_HEADER_1                0xFF
#define DXL_HEADER_2                0xFD
#define DXL_RESERVED                0x00

/* Special IDs */
#define DXL_BROADCAST_ID            0xFE    /* 254 - Broadcast to all devices */
#define DXL_MAX_ID                  0xFC    /* 252 - Maximum valid device ID */

/* Packet field offsets */
#define DXL_PKT_HEADER0             0
#define DXL_PKT_HEADER1             1
#define DXL_PKT_HEADER2             2
#define DXL_PKT_RESERVED            3
#define DXL_PKT_ID                  4
#define DXL_PKT_LENGTH_L            5
#define DXL_PKT_LENGTH_H            6
#define DXL_PKT_INSTRUCTION         7
#define DXL_PKT_ERROR               8       /* For status packets */
#define DXL_PKT_PARAMETER0          8       /* For instruction packets */
#define DXL_PKT_STATUS_PARAM0       9       /* For status packets (after error byte) */

/* Minimum packet sizes */
#define DXL_MIN_INST_PACKET_SIZE    10      /* Header(3)+Rsv(1)+ID(1)+Len(2)+Inst(1)+CRC(2) */
#define DXL_MIN_STATUS_PACKET_SIZE  11      /* Header(3)+Rsv(1)+ID(1)+Len(2)+Inst(1)+Err(1)+CRC(2) */

/* The status instruction (0x55) cannot begin a marker. Each disjoint
 * FF FF FD in the error byte and payload needs one extra wire byte.
 * RX and unstuffed Fast/Optimized slots keep their original bounds. */
#define DXL_STATUS_WIRE_BOUND(n) \
    (DXL_MIN_STATUS_PACKET_SIZE + (n) + (((n) + 1u) / 3u))
#define DXL_MAX_STUFFED_STATUS_SIZE DXL_STATUS_WIRE_BOUND(DXL_MAX_PARAM_SIZE)
#ifndef DXL_TX_BUFFER_SIZE
#define DXL_TX_BUFFER_SIZE          DXL_MAX_PACKET_SIZE
#endif
#if DXL_TX_BUFFER_SIZE > UINT16_MAX
#error "DXL TX size exceeds the HAL length field"
#endif

/*============================================================================*/
/* Instruction Opcodes                                                        */
/*============================================================================*/

#define DXL_INST_PING               0x01
#define DXL_INST_READ               0x02
#define DXL_INST_WRITE              0x03
#define DXL_INST_REG_WRITE          0x04
#define DXL_INST_ACTION             0x05
#define DXL_INST_FACTORY_RESET      0x06
#define DXL_INST_REBOOT             0x08
#define DXL_INST_CLEAR              0x10
#define DXL_INST_CONTROL_TABLE_BU   0x20    /* Control table backup (some models) */
#define DXL_INST_STATUS             0x55    /* Status packet identifier */
#define DXL_INST_FAST_SYNC_OPT      0x70    /* Optimized Sync Read/Write */
#define DXL_INST_SYNC_READ          0x82
#define DXL_INST_SYNC_WRITE         0x83
#define DXL_INST_FAST_SYNC_READ     0x8A
#define DXL_INST_BULK_READ          0x92
#define DXL_INST_BULK_WRITE         0x93
#define DXL_INST_FAST_BULK_READ     0x9A
#define DXL_INST_BOOTLOADER_ENTRY   0xA0    /* Project-specific bootloader entry */

/* Optimized Sync option bytes */
#define DXL_FAST_SYNC_OPT_READ      0x02
#define DXL_FAST_SYNC_OPT_WRITE     0x03
#define DXL_FAST_SYNC_OPT_READ_WRITE 0x32
#define DXL_FAST_SYNC_OPT_CONFIG_READ 0x82
#define DXL_FAST_SYNC_OPT_CONFIG_WRITE 0x83
#define DXL_FAST_SYNC_OPT_CONFIG_BULK_READ  0x92
#define DXL_FAST_SYNC_OPT_CONFIG_BULK_WRITE 0x93

/*============================================================================*/
/* Error Codes (Error byte in Status Packet)                                  */
/*============================================================================*/

/* Error number (bits 0-6) */
#define DXL_ERR_NONE                0x00
#define DXL_ERR_RESULT_FAIL         0x01    /* Failed to process instruction */
#define DXL_ERR_INSTRUCTION         0x02    /* Undefined/unsupported instruction */
#define DXL_ERR_CRC                 0x03    /* CRC check error */
#define DXL_ERR_DATA_RANGE          0x04    /* Data value out of range */
#define DXL_ERR_DATA_LENGTH         0x05    /* Data length mismatch */
#define DXL_ERR_DATA_LIMIT          0x06    /* Data exceeds limit value */
#define DXL_ERR_ACCESS              0x07    /* Read/write not permitted */

/* Alert bit (bit 7) */
#define DXL_ERR_ALERT_BIT           0x80    /* Hardware error present */

/*============================================================================*/
/* Communication Result Codes                                                 */
/*============================================================================*/

#define DXL_COMM_SUCCESS            0
#define DXL_COMM_PORT_BUSY          -1000
#define DXL_COMM_TX_FAIL            -1001
#define DXL_COMM_RX_FAIL            -1002
#define DXL_COMM_TX_ERROR           -2000
#define DXL_COMM_RX_WAITING         -3000
#define DXL_COMM_RX_TIMEOUT         -3001
#define DXL_COMM_RX_CORRUPT         -3002
#define DXL_COMM_NOT_AVAILABLE      -9000

/*============================================================================*/
/* Factory Reset Options                                                      */
/*============================================================================*/

#define DXL_RESET_ALL               0xFF    /* Reset all values */
#define DXL_RESET_EXCEPT_ID         0x01    /* Reset all except ID */
#define DXL_RESET_EXCEPT_ID_BAUD    0x02    /* Reset all except ID and Baud Rate */

/*============================================================================*/
/* Status Return Level                                                        */
/*============================================================================*/

#define DXL_STATUS_RETURN_NONE      0       /* No status (except Ping) */
#define DXL_STATUS_RETURN_READ      1       /* Status only for Read */
#define DXL_STATUS_RETURN_ALL       2       /* Status for all instructions */

/*============================================================================*/
/* Utility Macros                                                             */
/*============================================================================*/

/* Make 16-bit word from two bytes (little-endian) */
#define DXL_MAKEWORD(lo, hi)        ((uint16_t)(((uint8_t)(lo)) | ((uint16_t)((uint8_t)(hi))) << 8))

/* Make 32-bit dword from two words (little-endian) */
#define DXL_MAKEDWORD(lo, hi)       ((uint32_t)(((uint16_t)(lo)) | ((uint32_t)((uint16_t)(hi))) << 16))

/* Get low word from 32-bit value */
#define DXL_LOWORD(l)               ((uint16_t)(((uint32_t)(l)) & 0xFFFF))

/* Get high word from 32-bit value */
#define DXL_HIWORD(l)               ((uint16_t)((((uint32_t)(l)) >> 16) & 0xFFFF))

/* Get low byte from 16-bit value */
#define DXL_LOBYTE(w)               ((uint8_t)(((uint16_t)(w)) & 0xFF))

/* Get high byte from 16-bit value */
#define DXL_HIBYTE(w)               ((uint8_t)((((uint16_t)(w)) >> 8) & 0xFF))

/*============================================================================*/
/* Packet Buffer Structure                                                    */
/*============================================================================*/

/**
 * @brief Packet buffer structure for RX/TX operations
 */
typedef struct {
    uint8_t  data[DXL_MAX_PACKET_SIZE];  /**< Packet data buffer */
    uint16_t length;                      /**< Total packet length */
    uint16_t param_length;                /**< Parameter length (excluding header, inst, crc) */
} dxl_packet_t;

/*============================================================================*/
/* CRC Functions                                                              */
/*============================================================================*/

/**
 * CRC-16 functions use a HAL pattern with weak symbols:
 * - Default software implementation: dxl_crc_sw.c (table-based, portable)
 * - Hardware implementations: hal/dxl_crc_*.c (MCU-specific, override weak symbols)
 *
 * To use hardware CRC acceleration, link the appropriate HAL file alongside
 * dxl_crc_sw.c. The strong symbols in the HAL will override the weak ones.
 */

/**
 * @brief Calculate CRC-16 for Dynamixel Protocol 2.0
 * @param crc_accum Initial CRC value (usually 0)
 * @param data Pointer to data buffer
 * @param data_size Size of data in bytes
 * @return Calculated CRC-16 value
 */
uint16_t dxl_crc16_calc(uint16_t crc_accum, const uint8_t *data, uint16_t data_size);
uint16_t dxl_crc16_calc_sw(uint16_t crc_accum, const uint8_t *data, uint16_t data_size);

#define DXL_CRC_ACCEL_MODE_UNKNOWN 0u
#define DXL_CRC_ACCEL_MODE_HW      1u
#define DXL_CRC_ACCEL_MODE_SW      2u
#define DXL_CRC_ACCEL_MODE_FAILED  3u

void dxl_crc16_init(void);
uint8_t dxl_crc16_accel_mode(void);
uint16_t dxl_crc16_calc_accel_probe(uint16_t crc_accum,
                                    const uint8_t *data,
                                    uint16_t data_size);

/**
 * @brief Update CRC-16 with a single byte
 * @param crc_accum Current CRC value
 * @param data Byte to add to CRC
 * @return Updated CRC-16 value
 */
uint16_t dxl_crc16_update(uint16_t crc_accum, uint8_t data);
uint16_t dxl_crc16_update_sw(uint16_t crc_accum, uint8_t data);

/*============================================================================*/
/* Byte Stuffing Functions                                                    */
/*============================================================================*/

/**
 * @brief Add byte stuffing to a packet before transmission
 * @param packet Pointer to packet buffer (must have room for expansion)
 * @return New packet length after stuffing
 *
 * @note The packet buffer must have additional space for worst-case expansion
 *       (approximately 33% larger than original)
 */
uint16_t dxl_add_stuffing(uint8_t *packet, uint16_t length);

/**
 * @brief Remove byte stuffing from received packet
 * @param packet Pointer to packet buffer
 * @return New packet length after unstuffing
 */
uint16_t dxl_remove_stuffing(uint8_t *packet, uint16_t length);

/**
 * @brief Check if byte stuffing is needed for a data block
 * @param data Pointer to data buffer
 * @param length Length of data
 * @return true if stuffing is needed, false otherwise
 */
bool dxl_needs_stuffing(const uint8_t *data, uint16_t length);

/*============================================================================*/
/* Packet Validation Functions                                                */
/*============================================================================*/

/**
 * @brief Validate packet header
 * @param packet Pointer to packet buffer
 * @return true if header is valid, false otherwise
 */
static inline bool dxl_is_valid_header(const uint8_t *packet) {
    return (packet[DXL_PKT_HEADER0] == DXL_HEADER_0 &&
            packet[DXL_PKT_HEADER1] == DXL_HEADER_1 &&
            packet[DXL_PKT_HEADER2] == DXL_HEADER_2 &&
            packet[DXL_PKT_RESERVED] == DXL_RESERVED);
}

/**
 * @brief Check if ID is valid (0-252 or broadcast)
 * @param id Device ID
 * @return true if valid, false otherwise
 */
static inline bool dxl_is_valid_id(uint8_t id) {
    return (id <= DXL_MAX_ID || id == DXL_BROADCAST_ID);
}

/**
 * @brief Check if ID is the broadcast ID
 * @param id Device ID
 * @return true if broadcast, false otherwise
 */
static inline bool dxl_is_broadcast(uint8_t id) {
    return (id == DXL_BROADCAST_ID);
}

/**
 * @brief Get packet length from packet buffer
 * @param packet Pointer to packet buffer
 * @return Length field value
 */
static inline uint16_t dxl_get_packet_length(const uint8_t *packet) {
    return DXL_MAKEWORD(packet[DXL_PKT_LENGTH_L], packet[DXL_PKT_LENGTH_H]);
}

/**
 * @brief Get total packet size from length field
 * @param length Length field value
 * @return Total packet size in bytes
 */
static inline uint16_t dxl_get_total_packet_size(uint16_t length) {
    return length + 7;  /* Header(3) + Reserved(1) + ID(1) + Length(2) + [Length bytes] */
}

#ifdef __cplusplus
}
#endif

#endif /* DXL_PROTOCOL_H */
