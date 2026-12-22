/**
 * @file dxl_slave.h
 * @brief Main Dynamixel Slave Device API
 * 
 * This is the primary header file for the Dynamixel slave library.
 * It provides the main API for creating and managing a Dynamixel slave device.
 */

#ifndef DXL_SLAVE_H
#define DXL_SLAVE_H

#include <stdint.h>
#include <stdbool.h>
#include "dxl_protocol.h"
#include "dxl_hal.h"
#include "dxl_control_table.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================*/
/* Version Information                                                        */
/*============================================================================*/

#define DXL_SLAVE_VERSION_MAJOR     1
#define DXL_SLAVE_VERSION_MINOR     0
#define DXL_SLAVE_VERSION_PATCH     0

/*============================================================================*/
/* Configuration                                                              */
/*============================================================================*/

#ifndef DXL_RX_BUFFER_SIZE
#define DXL_RX_BUFFER_SIZE          DXL_MAX_PACKET_SIZE
#endif

#if DXL_RX_BUFFER_SIZE > DXL_MAX_PACKET_SIZE
#error "DXL_RX_BUFFER_SIZE exceeds packet storage"
#endif

#ifndef DXL_REG_WRITE_BUFFER_SIZE
#define DXL_REG_WRITE_BUFFER_SIZE   256     /**< Buffer for Reg Write data */
#endif

#ifndef DXL_FAST_RESIDUE_TIMEOUT_US
#define DXL_FAST_RESIDUE_TIMEOUT_US 500u    /**< Fast Sync/Bulk residue inter-byte timeout */
#endif

#ifndef DXL_PACKET_STALE_TIMEOUT_US
#define DXL_PACKET_STALE_TIMEOUT_US 2000u   /**< Generic parser inter-byte timeout */
#endif

#ifndef DXL_DEFERRED_SNOOP_TIMEOUT_US
#define DXL_DEFERRED_SNOOP_TIMEOUT_US 2000u /**< Normal ordered-response inactivity timeout */
#endif

#ifndef DXL_FAST_MAX_DEVICES
#define DXL_FAST_MAX_DEVICES 64u
#endif

/*
 * Cyclo's 0x70 optimized read/write instruction is a private extension, not a
 * standard Dynamixel Protocol 2.0 instruction.  Keep it available by default
 * for existing products and host tests, while allowing size- and
 * attack-surface-sensitive firmware to compile the complete implementation
 * out.
 */
#ifndef DXL_ENABLE_FAST_SYNC_OPT
#define DXL_ENABLE_FAST_SYNC_OPT 1
#endif

#if (DXL_ENABLE_FAST_SYNC_OPT != 0) && (DXL_ENABLE_FAST_SYNC_OPT != 1)
#error "DXL_ENABLE_FAST_SYNC_OPT must be 0 or 1"
#endif

/*
 * Timed-slot ordered responses are retained by default for products that
 * explicitly depend on them.  Products that only support response snooping can
 * remove the timed scheduler and its state at compile time.
 */
#ifndef DXL_ENABLE_TIMED_SLOT
#define DXL_ENABLE_TIMED_SLOT 1
#endif

#if (DXL_ENABLE_TIMED_SLOT != 0) && (DXL_ENABLE_TIMED_SLOT != 1)
#error "DXL_ENABLE_TIMED_SLOT must be 0 or 1"
#endif

/*============================================================================*/
/* Parser State                                                               */
/*============================================================================*/

/**
 * @brief Packet parser state machine states
 */
typedef enum {
    DXL_PARSE_IDLE = 0,         /**< Waiting for first header byte */
    DXL_PARSE_HEADER1,          /**< Received 0xFF, waiting for second */
    DXL_PARSE_HEADER2,          /**< Received 0xFF 0xFF, waiting for 0xFD */
    DXL_PARSE_RESERVED,         /**< Received header, waiting for reserved */
    DXL_PARSE_ID,               /**< Waiting for packet ID */
    DXL_PARSE_LENGTH_L,         /**< Waiting for length low byte */
    DXL_PARSE_LENGTH_H,         /**< Waiting for length high byte */
    DXL_PARSE_DATA,             /**< Receiving packet data (inst + params + crc) */
    DXL_PARSE_COMPLETE,         /**< Packet complete, ready for processing */
    DXL_PARSE_ERROR             /**< Parse error occurred */
} dxl_parse_state_t;

/*============================================================================*/
/* Slave Events                                                               */
/*============================================================================*/

/**
 * @brief Event types that can be reported to the application
 */
typedef enum {
    DXL_EVENT_NONE = 0,
    DXL_EVENT_PACKET_RECEIVED,      /**< Valid packet received for this device */
    DXL_EVENT_PACKET_BROADCAST,     /**< Broadcast packet received */
    DXL_EVENT_READ_REQUEST,         /**< Read request received */
    DXL_EVENT_WRITE_REQUEST,        /**< Write request received */
    DXL_EVENT_REG_WRITE_REQUEST,    /**< Reg Write request received */
    DXL_EVENT_ACTION_REQUEST,       /**< Action command received */
    DXL_EVENT_REBOOT_REQUEST,       /**< Reboot command received */
    DXL_EVENT_BOOTLOADER_ENTRY_REQUEST, /**< Project-specific bootloader entry received */
    DXL_EVENT_RESET_REQUEST,        /**< Factory Reset command received */
    DXL_EVENT_PING_REQUEST,         /**< Ping received */
    DXL_EVENT_SYNC_READ_REQUEST,    /**< Sync Read received (this device in list) */
    DXL_EVENT_BULK_READ_REQUEST,    /**< Bulk Read received (this device in list) */
    DXL_EVENT_ERROR                 /**< Error occurred */
} dxl_event_t;

/*============================================================================*/
/* Callback Types                                                             */
/*============================================================================*/

/* Forward declaration */
struct dxl_slave;

/**
 * @brief Event callback function type
 * @param slave Pointer to slave instance
 * @param event Event type
 * @param inst_packet Pointer to received instruction packet (may be NULL)
 */
typedef void (*dxl_event_cb_t)(struct dxl_slave *slave, dxl_event_t event, 
                                const dxl_packet_t *inst_packet);
/* Once per addressed, CRC-valid instruction, before possible deferral.
 * Status frames and deferred replay do not count. Keep this observer short;
 * it may run in the realtime context and must not reenter the parser. */
typedef void (*dxl_request_cb_t)(struct dxl_slave *slave, uint8_t id, uint8_t instruction);
typedef uint32_t (*dxl_cycle_now_cb_t)(void *user);

typedef struct {
    uint16_t byte_budget;        /**< 0 means use the slave default byte budget */
    uint32_t start_cycle;        /**< Cycle count captured before the work slice */
    uint32_t cycle_budget;       /**< 0 disables cycle/deadline limiting */
    dxl_cycle_now_cb_t cycle_now; /**< Optional monotonic cycle counter */
    void *user;                  /**< User context passed to cycle_now */
    uint8_t byte_budget_exhausted;
    uint8_t cycle_budget_exhausted;
    /** Maximum contiguous CRC bytes per slice after the wire length is final.
     * Zero uses the ordinary build budget and cycle checkpoints. */
    uint16_t crc_byte_budget;
} dxl_status_build_budget_t;

/**
 * @brief Reboot callback function type
 * @param slave Pointer to slave instance
 * 
 * Called only after any addressed status response has completed transmission.
 * Broadcast requests do not send a status packet, but still wait for an
 * already-active transport transmission to become idle. Implementation should
 * perform device reboot.
 */
typedef void (*dxl_reboot_cb_t)(struct dxl_slave *slave);

/**
 * @brief Bootloader entry callback function type
 * @param slave Pointer to slave instance
 *
 * Called after an OK status packet is sent for the project-specific
 * bootloader entry instruction.
 */
typedef void (*dxl_bootloader_entry_cb_t)(struct dxl_slave *slave);

/* Checked before acknowledging reboot/entry and again before execution.
 * A rejection before ACK reports its error. After ACK it retains the pending
 * action until ready. The hook must be bounded and free of side effects. */
typedef uint8_t (*dxl_lifecycle_ready_cb_t)(const struct dxl_slave *slave,
                                           uint8_t instruction);

/**
 * @brief Factory reset callback function type
 * @param slave Pointer to slave instance
 * @param option Reset option (DXL_RESET_ALL, DXL_RESET_EXCEPT_ID, etc.)
 * 
 * Called only after durable reset preparation succeeds and any addressed
 * status response has completed transmission. Broadcast requests do not send
 * a status packet, but still wait for an already-active transport transmission
 * to become idle.
 */
typedef void (*dxl_reset_cb_t)(struct dxl_slave *slave, uint8_t option);

/**
 * @brief Factory reset prepare callback function type
 * @param slave Pointer to slave instance
 * @param option Reset option (DXL_RESET_ALL, DXL_RESET_EXCEPT_ID, etc.)
 * @return DXL_ERR_NONE when the reset may proceed, otherwise the DXL error
 *         byte to report to the requester
 *
 * Called synchronously before the factory-reset status packet is sent. This
 * hook is intended for durable configuration work whose result must be
 * reflected in the status packet. The post-status dxl_reset_cb_t callback is
 * invoked only when this callback returns DXL_ERR_NONE and the transport is
 * idle. A NULL prepare callback is treated as success for backward
 * compatibility.
 */
typedef uint8_t (*dxl_reset_prepare_cb_t)(struct dxl_slave *slave,
                                          uint8_t option);

/**
 * @brief Optional fast direct-read resolver.
 *
 * Return true and set *data_ptr when a board can expose a readable range as a
 * stable pointer for immediate DMA response. The callback may refresh dynamic
 * table bytes first.
 */
typedef bool (*dxl_fast_read_cb_t)(struct dxl_slave *slave,
                                   uint16_t address,
                                   uint16_t length,
                                   const uint8_t **data_ptr,
                                   void *user_data);

typedef void (*dxl_fast_read_view_release_cb_t)(void *user_data);
typedef bool (*dxl_fast_read_view_copy_cb_t)(uint16_t offset,
                                             uint8_t *data,
                                             uint16_t length,
                                             void *user_data);

#define DXL_FAST_READ_VIEW_FLAG_NO_STUFFING     0x01u
/* Source remains stable until TX/status build no longer needs it; release_cb is optional. */
#define DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX 0x02u
/* Source remains stable until budgeted capture finishes; release_cb is optional. */
#define DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE 0x04u
/* Optional contiguous run of a capture lease; valid until the view is released. */
typedef const uint8_t *(*dxl_read_span_cb_t)(void *user, uint16_t offset, uint16_t *length);
#define DXL_FAST_READ_VIEW_FLAG_SPANS 0x08u
#define DXL_FAST_READ_WINDOW_MAX 4u

typedef struct {
    const uint8_t *data;                /**< Params pointer */
    uint16_t length;                    /**< Params length */
    uint8_t flags;                      /**< DXL_FAST_READ_VIEW_FLAG_* */
    dxl_fast_read_view_release_cb_t release_cb; /**< Optional one-shot view release */
    void *release_user_data;            /**< Context for release_cb */
    dxl_fast_read_view_copy_cb_t copy_cb; /**< Optional budgeted payload copy source */
    void *copy_user_data;               /**< Context for copy_cb */
    dxl_read_span_cb_t span_cb;
} dxl_fast_read_view_t;

typedef struct {
    uint16_t address;                   /**< Control-table start address */
    uint16_t length;                    /**< Window byte count */
    const uint8_t *data;                /**< Stable bytes for this window */
    uint8_t flags;                      /**< DXL_FAST_READ_VIEW_FLAG_* */
} dxl_fast_read_window_t;

/**
 * @brief Optional richer fast read resolver.
 *
 * This is the preferred callback for memory-backed control tables because it
 * can carry safety metadata, such as a cached proof that the status response
 * does not require DXL byte stuffing.
 */
typedef bool (*dxl_fast_read_view_cb_t)(struct dxl_slave *slave,
                                        uint16_t address,
                                        uint16_t length,
                                        uint8_t status_error,
                                        dxl_fast_read_view_t *view,
                                        void *user_data);

/**
 * @brief Optional deferred notification for fast writes.
 *
 * Fast writes may update RAM/control-table bytes and send ACK first, then let
 * board services perform persistence, baud changes, LED updates, etc. outside
 * the response hot path.
 */
typedef void (*dxl_fast_write_notify_cb_t)(struct dxl_slave *slave,
                                           uint16_t address,
                                           uint16_t length,
                                           void *user_data);

typedef enum {
    DXL_FAST_RESULT_IDLE = 0,
    DXL_FAST_RESULT_WAITING,
    DXL_FAST_RESULT_HANDLED,
    DXL_FAST_RESULT_FALLBACK,
    DXL_FAST_RESULT_ERROR
} dxl_fast_result_t;

typedef enum {
    DXL_SIDE_EFFECT_NONE = 0,
    DXL_SIDE_EFFECT_REBOOT,
    DXL_SIDE_EFFECT_BOOTLOADER_ENTRY,
    DXL_SIDE_EFFECT_FACTORY_RESET
} dxl_side_effect_t;

typedef enum {
    DXL_RX_ERROR_NONE = 0,
    DXL_RX_ERROR_SNOOP_CRC = 1,
    DXL_RX_ERROR_BAD_LENGTH = 2,
    DXL_RX_ERROR_STREAM_CRC = 3,
    DXL_RX_ERROR_FAST_CRC = 4,
    DXL_RX_ERROR_STALE_PARTIAL = 5,
    DXL_RX_ERROR_SNOOP_NON_STATUS = 6
} dxl_rx_error_reason_t;

typedef enum {
    DXL_FAST_PROFILE_RX_IDLE = 81u,
    DXL_FAST_PROFILE_ENTER = 1u,
    DXL_FAST_PROFILE_REJECT = 2u,
    DXL_FAST_PROFILE_PACKET_VALID = 3u,
    DXL_FAST_PROFILE_TX_REQUEST = 4u,
    DXL_FAST_PROFILE_DONE = 5u,
    DXL_FAST_PROFILE_READ_VIEW_BEGIN = 90u,
    DXL_FAST_PROFILE_READ_VIEW_READY = 91u,
    DXL_FAST_PROFILE_STATUS_BEGIN = 92u,
    DXL_FAST_PROFILE_STATUS_STUFFING_READY = 93u,
    DXL_FAST_PROFILE_STATUS_HEADER_READY = 94u,
    DXL_FAST_PROFILE_STATUS_DIR_TX = 95u,
    DXL_FAST_PROFILE_STATUS_TX_START_BEGIN = 96u,
    DXL_FAST_PROFILE_STATUS_TX_STARTED = 97u,
    DXL_FAST_PROFILE_STATUS_HEADER_CRC_DONE = 98u,
    DXL_FAST_PROFILE_STATUS_PAYLOAD_PATCHED = 99u,
    DXL_FAST_PROFILE_STATUS_PARAM_CRC_DONE = 100u,
    DXL_FAST_PROFILE_STATUS_CRC_PATCHED = 101u,
    DXL_FAST_PROFILE_REQUEST_CRC_DONE = 102u,
    DXL_FAST_PROFILE_DISPATCH_BEGIN = 103u,
    DXL_FAST_PROFILE_DISPATCH_DONE = 104u,
    DXL_FAST_PROFILE_FAST_SYNC_PARAMS_DONE = 105u,
    DXL_FAST_PROFILE_FAST_SYNC_BEFORE_SEND = 106u,
    DXL_FAST_PROFILE_DMA_ENABLED = 83u
} dxl_fast_profile_event_t;

typedef struct {
    uint16_t software_max_bytes;        /**< Use software CRC for buffers <= this size */
} dxl_fast_crc_policy_t;

/*============================================================================*/
/* Deferred Response Mode                                                     */
/*============================================================================*/

/**
 * @brief Multi-device Sync/Bulk Read deferred response mode.
 *
 * SNOOP makes non-first devices watch preceding status packets on the bus and
 * transmit as soon as enough prior responses are observed. TIMED_SLOT lets each
 * device transmit after position * slot_us, which is useful as a fallback on
 * half-duplex boards that cannot reliably receive other devices' responses.
 */
typedef enum {
    DXL_DEFERRED_MODE_SNOOP = 0,
    DXL_DEFERRED_MODE_TIMED_SLOT = 1
} dxl_deferred_response_mode_t;

typedef enum {
    DXL_DISPATCH_CONTEXT_BACKGROUND = 0,
    DXL_DISPATCH_CONTEXT_REALTIME = 1
} dxl_dispatch_context_t;

typedef enum {
    DXL_DISPATCH_DECISION_ALLOW = 0,
    DXL_DISPATCH_DECISION_DEFER = 1
} dxl_dispatch_decision_t;

/**
 * @brief Optional instruction dispatch policy.
 *
 * Boards with a hard realtime mission can let the streaming parser consume and
 * validate packets in a realtime slice, while deferring selected instruction
 * dispatch/status construction to the background context.
 */
typedef dxl_dispatch_decision_t (*dxl_dispatch_policy_cb_t)(
    struct dxl_slave *slave,
    dxl_dispatch_context_t context,
    uint8_t packet_id,
    uint8_t instruction,
    const uint8_t *packet,
    uint16_t packet_length,
    uint16_t total_length,
    void *user_data);

/*============================================================================*/
/* Slave Device Structure                                                     */
/*============================================================================*/

/**
 * @brief Dynamixel Slave Device Structure
 */
typedef struct dxl_slave {
    /* Device identification */
    uint8_t id;                         /**< Device ID (0-252) */
    uint16_t model_number;              /**< Model number */
    uint8_t firmware_version;           /**< Firmware version */
    
    /* Hardware abstraction */
    dxl_hal_t *hal;                     /**< Pointer to HAL interface */
    
    /* Control table */
    dxl_control_table_t *control_table; /**< Pointer to control table */
    
    /* Packet buffers */
    dxl_packet_t rx_packet;             /**< Owned frame, borrowed by handlers until return */
    uint8_t tx_buffer[DXL_TX_BUFFER_SIZE];  /**< Transmit buffer */
    uint8_t fast_response_snapshot[DXL_MAX_PARAM_SIZE]; /**< Stable response params */
    
    /* Parser state */
    dxl_parse_state_t parse_state;      /**< Current parser state */
    uint16_t rx_write_idx;              /**< Current write position in rx_packet.data */
    uint16_t rx_expected_length;        /**< Expected total packet length */
    uint16_t crc_accum;                 /**< Header CRC, then ID and length with the first body span */
    uint32_t parser_last_byte_us;       /**< Last byte accepted by generic parser */
    uint32_t parser_stale_timeout_us;   /**< Partial generic packet timeout */
    
    /* Stuffing detection state */
    uint8_t stuff_state;                /**< Byte stuffing detection state */
    
    /* Registered write buffer */
    uint8_t reg_buffer[DXL_REG_WRITE_BUFFER_SIZE];  /**< Reg Write data buffer */
    uint16_t reg_address;               /**< Registered write address */
    uint16_t reg_length;                /**< Registered write length */
    bool reg_pending;                   /**< Reg Write pending flag */
    
    /* Configuration */
    uint8_t status_return_level;        /**< Status return level (0, 1, or 2) */
    uint16_t return_delay_us;           /**< Return delay time in microseconds */
    uint8_t return_delay_due_active;    /**< Return-delay due time captured at request dispatch */
    uint32_t return_delay_due_time_us;  /**< Absolute TX due time for current response */
    uint8_t delayed_tx_active;          /**< Prepared TX is waiting for return-delay due time */
    uint8_t delayed_tx_source;          /**< dxl_delayed_tx_source_t */
    uint16_t delayed_tx_len;            /**< Prepared delayed TX packet length */
    uint32_t delayed_tx_due_time_us;    /**< Absolute due time for delayed TX */
    dxl_fast_crc_policy_t fast_crc_policy; /**< Shared fast-path CRC selection */
    
    /* Callbacks */
    dxl_request_cb_t request_cb;        /**< Lightweight request observer */
    dxl_event_cb_t event_cb;            /**< Event callback */
    dxl_reboot_cb_t reboot_cb;          /**< Reboot callback */
    dxl_bootloader_entry_cb_t bootloader_entry_cb; /**< Bootloader entry callback */
    dxl_lifecycle_ready_cb_t lifecycle_ready_cb;
    dxl_reset_prepare_cb_t reset_prepare_cb; /**< Pre-status factory reset callback */
    dxl_reset_cb_t reset_cb;            /**< Factory reset callback */
    void *user_data;                    /**< User context data */

    /* Optional fast-path board hooks */
    dxl_fast_read_cb_t fast_read_cb;     /**< Board direct-read resolver */
    dxl_fast_read_view_cb_t fast_read_view_cb; /**< Board read resolver with flags */
    dxl_fast_read_view_cb_t fast_unstuffed_read_view_cb; /**< Board read resolver for unstuffed fast status */
    dxl_fast_write_notify_cb_t fast_write_notify_cb; /**< Deferred write notification */
    void *fast_read_user_data;           /**< User context for fast read callbacks */
    void *fast_write_user_data;          /**< User context for fast write notification */

    /* Instruction dispatch policy */
    dxl_dispatch_policy_cb_t dispatch_policy_cb; /**< Realtime/background dispatch policy */
    void *dispatch_policy_user_data;      /**< User context for dispatch policy */
    uint8_t dispatch_context;             /**< dxl_dispatch_context_t */
    uint8_t deferred_instruction_pending; /**< Complete packet waiting for background dispatch */
    uint8_t deferred_instruction[DXL_RX_BUFFER_SIZE]; /**< Deferred complete instruction packet */
    uint16_t deferred_instruction_total_length; /**< Deferred packet length */
    uint32_t deferred_instruction_count;  /**< Packets deferred by dispatch policy */
    uint32_t deferred_instruction_process_count; /**< Deferred packets dispatched later */
    uint32_t deferred_instruction_overflow_count; /**< Defer requests that could not be stored */

    /* Budgeted normal status response builder */
    uint16_t normal_status_build_budget;   /**< Non-zero enables deferred normal status staging */
    uint8_t pending_status_active;         /**< Normal status packet is being staged */
    uint8_t pending_status_phase;          /**< dxl_pending_status_phase_t */
    uint8_t pending_status_error;          /**< Precomputed status error byte */
    uint8_t pending_status_insert_stuff;   /**< Pending inserted FD byte */
    uint8_t pending_status_known_unstuffed; /**< Payload was checked safe for no DXL stuffing */
    const uint8_t *pending_status_capture_source; /**< Source held while copying params into response-owned storage */
    dxl_fast_read_view_copy_cb_t pending_status_capture_copy_cb; /**< Optional resumable capture source */
    void *pending_status_capture_copy_user_data; /**< Context for capture copy_cb */
    dxl_fast_read_view_release_cb_t pending_status_capture_release_cb; /**< Releases held capture source */
    void *pending_status_capture_release_user_data; /**< Context for capture source release_cb */
    const uint8_t *pending_status_param_source; /**< Optional stable source borrowed while building */
    dxl_fast_read_view_release_cb_t pending_status_release_cb; /**< Releases borrowed source */
    void *pending_status_release_user_data; /**< Context for borrowed source release */
    dxl_read_span_cb_t pending_status_span_cb;
    const uint8_t *pending_status_span_cursor;
    uint16_t pending_status_span_remaining;
    uint16_t pending_status_read_address; /**< Deferred read-view request address */
    uint16_t pending_status_param_length;  /**< Response payload length */
    uint16_t pending_status_param_index;   /**< Payload scan/copy index */
    uint16_t pending_status_tx_index;      /**< Current TX buffer write index */
    uint16_t pending_status_crc_index;     /**< Current CRC input offset */
    uint16_t pending_status_pre_crc_len;   /**< Final packet length before CRC bytes */
    uint16_t pending_status_packet_len;    /**< Final packet length including CRC bytes */
    uint16_t pending_status_stuff_count;   /**< Stuffing bytes counted for this packet */
    uint16_t pending_status_crc;           /**< Running normal status CRC */
    uint8_t pending_status_deferred;       /**< Build packet for ordered deferred response */
    uint32_t pending_status_start_count;   /**< Pending normal status jobs started */
    uint32_t pending_status_complete_count; /**< Pending normal status jobs completed */
    uint32_t pending_status_cancel_count;  /**< Pending normal status jobs cancelled */
    uint32_t pending_status_step_count;    /**< Process calls that made progress */
    uint32_t pending_status_max_packet_len; /**< Max staged packet length observed */
    uint32_t pending_status_byte_budget_exhaust_count;
    uint32_t pending_status_cycle_budget_exhaust_count;

    /* Deferred slow side effects */
    uint8_t pending_side_effect;         /**< dxl_side_effect_t */
    uint8_t pending_reset_option;        /**< Factory reset option */
    uint32_t side_effect_schedule_count; /**< Deferred actions scheduled */
    uint32_t side_effect_execute_count;  /**< Deferred actions executed */
    /*
     * Historical field name retained for ABI compatibility. The counter now
     * records conflicting side-effect requests that were rejected; a pending
     * reboot/bootloader/factory-reset action is never replaced.
     */
    uint32_t side_effect_replace_count;
    
    /* Statistics */
    uint32_t rx_packet_count;           /**< Total packets received */
    uint32_t tx_packet_count;           /**< Total packets transmitted */
    uint32_t rx_error_count;            /**< Receive error count */
    uint32_t last_rx_error_reason;      /**< dxl_rx_error_reason_t */
    uint32_t last_rx_error_detail0;     /**< Reason-specific debug detail */
    uint32_t last_rx_error_detail1;     /**< Reason-specific debug detail */
    uint32_t last_rx_error_detail2;     /**< Reason-specific debug detail */
    uint32_t last_rx_error_detail3;     /**< Reason-specific debug detail */
    uint32_t parser_stale_timeout_count; /**< Partial generic packets discarded after timeout */
    uint32_t fast_residue_timeout_count; /**< Fast Sync/Bulk residue timeout count */
    uint32_t fast_deferred_wait_count;  /**< Fast deferred responses armed */
    uint32_t fast_snoop_byte_count;     /**< Fast response bytes snooped */
    uint32_t fast_deferred_send_count;  /**< Fast deferred responses transmitted */
    uint32_t fast_tail_drain_byte_count; /**< Fast tail bytes drained after first TX */
    uint32_t fast_tail_drain_incomplete_count; /**< Fast tail drains that ended early */
    uint32_t fast_chain_validation_error_count; /**< Fast snooped ID/CRC validation errors */
    
    /* Sync/Bulk read state */
    uint8_t sync_position;              /**< Position in Sync/Bulk Read response order */
    uint8_t sync_total;                 /**< Total devices in Sync/Bulk Read */
    bool sync_pending;                  /**< Sync/Bulk response pending */
    uint16_t sync_address;              /**< Address for Sync/Bulk Read */
    uint16_t sync_length;               /**< Length for Sync/Bulk Read */
    
    /* Deferred response for ordered Sync/Bulk Read */
    uint8_t deferred_response[DXL_TX_BUFFER_SIZE]; /**< Stored response packet */
    uint16_t deferred_response_len;     /**< Length of deferred response */
    bool deferred_pending;              /**< Deferred response waiting */
    uint8_t deferred_responses_before;  /**< Responses to wait for before sending */
    uint8_t deferred_responses_seen;    /**< Responses seen so far */
    bool deferred_is_fast;              /**< True if Fast Sync/Bulk Read response */
#if DXL_ENABLE_TIMED_SLOT
    uint8_t deferred_response_mode;      /**< dxl_deferred_response_mode_t */
    uint32_t deferred_slot_us;           /**< Timed-slot period per response position */
    uint32_t deferred_due_time_us;       /**< Absolute due time for timed-slot response */
#endif
    uint32_t deferred_snoop_timeout_us;  /**< Normal snoop inactivity timeout */
    uint32_t deferred_snoop_last_activity_us; /**< Last owned/build-ready activity */
    bool deferred_snoop_activity_valid;  /**< Activity time is valid even when it is zero */
    uint32_t deferred_snoop_timeout_count; /**< Explicitly cancelled normal snoop waits */
    
    /* Bus snooping for Fast Sync/Bulk Read running CRC */
    uint16_t bus_crc_accum;             /**< Running CRC from snooped bus bytes */
    uint16_t deferred_fast_bytes_before; /**< Fast response bytes to snoop before TX */
    uint16_t deferred_fast_bytes_seen;   /**< Fast response bytes snooped so far */
    uint16_t deferred_fast_bytes_after;  /**< Fast response bytes after our deferred TX */
    uint16_t fast_discard_bytes;         /**< Reserved, always zero. No deferred tail discard. */
    uint32_t fast_residue_timeout_us;    /**< Fast residue inter-byte timeout */
    uint32_t fast_residue_last_us;       /**< Last Fast residue activity time */
    uint32_t fast_hold_last_us;          /**< Last partial fast-packet hold activity time */
    uint16_t fast_hold_pending_count;    /**< Pending byte count seen during partial fast hold */
    uint8_t fast_chain_ids[DXL_FAST_MAX_DEVICES]; /**< Fast response order IDs */
    uint16_t fast_chain_lengths[DXL_FAST_MAX_DEVICES]; /**< Fast response data lengths */
    uint8_t fast_chain_count;            /**< Number of Fast devices tracked */
    uint8_t fast_chain_position;         /**< Our position in tracked Fast chain */
    uint8_t fast_chain_snoop_index;      /**< Previous Fast entry being validated */
    uint16_t fast_chain_entry_byte_index; /**< Byte index within snooped Fast entry */
    uint16_t fast_chain_entry_crc_expected; /**< Running CRC before entry CRC bytes */
    uint8_t fast_chain_entry_crc_l;      /**< Received low byte of entry CRC */
    bool fast_chain_validation_failed;   /**< True after ID/CRC validation failure */

    /* Optimized Sync Protocol state */
#if DXL_ENABLE_FAST_SYNC_OPT
    /* Optional board capture into fast_response_snapshot at the absolute deadline.
     * finish must cancel or complete the copy before returning ownership. */
    bool (*opt_arm_capture)(struct dxl_slave *slave, uint32_t due_us);
    void (*opt_finish_capture)(bool cancel);
    bool opt_capture_reserved;
    bool opt_chain_loaded;              /**< Fast predecessor arrays match the configured read group */
    uint32_t opt_queue_time_us;          /**< RX frame-end estimate, or admission time */
    bool opt_replaying_request;          /**< Using the queued request's timestamp */
    bool opt_read_configured;            /**< Optimized read config is valid */
    bool opt_write_configured;           /**< Optimized write config is valid */
    uint16_t opt_read_address;           /**< Optimized read start address */
    uint16_t opt_read_length;            /**< Optimized read byte count per device */
    uint16_t opt_write_address;          /**< Optimized write start address */
    uint16_t opt_write_length;           /**< Optimized write byte count per device */
    uint16_t opt_read_lengths[DXL_FAST_MAX_DEVICES]; /**< Bytes contributed by each reader */
    uint32_t opt_read_total;             /**< Sum of configured read lengths */
    uint16_t opt_read_bytes_before;     /**< Fast bytes before our configured read slot */
    uint16_t opt_read_bytes_after;      /**< Fast bytes after our configured read slot */
    bool opt_write_layout_known;        /**< Write payload size known, including on non-writers */
    uint8_t opt_delayed_read_error;     /**< Local write result for the pending timed read */
    uint32_t opt_write_total;            /**< Sum of configured write lengths */
    uint32_t opt_write_offset;           /**< Bytes preceding this writer */
    uint8_t opt_ids[DXL_FAST_MAX_DEVICES]; /**< Optimized response/write order */
    uint8_t opt_id_count;                /**< Number of optimized devices tracked */
    uint8_t opt_position;                /**< Our 0-based position in opt_ids */
#endif

    /* Generic fast read windows */
    dxl_fast_read_window_t fast_read_windows[DXL_FAST_READ_WINDOW_MAX]; /**< Direct-read windows */
    uint8_t fast_read_window_count;       /**< Number of configured windows */
    
} dxl_slave_t;

/*============================================================================*/
/* Initialization and Configuration                                           */
/*============================================================================*/

/**
 * @brief Initialize a Dynamixel slave device
 * @param slave Pointer to slave structure
 * @param id Device ID (0-252)
 * @param model_number Model number
 * @param firmware_version Firmware version
 * @return true on success, false on failure
 */
bool dxl_slave_init(dxl_slave_t *slave, uint8_t id, uint16_t model_number, 
                    uint8_t firmware_version);

/**
 * @brief Deinitialize a Dynamixel slave device
 * @param slave Pointer to slave structure
 */
/* Cancel hardware TX before deinit. Pending read-view ownership is released. */
void dxl_slave_deinit(dxl_slave_t *slave);

/**
 * @brief Attach HAL to slave device
 * @param slave Pointer to slave structure
 * @param hal Pointer to initialized HAL structure
 * @return true on success, false on failure
 */
bool dxl_slave_attach_hal(dxl_slave_t *slave, dxl_hal_t *hal);

/**
 * @brief Attach control table to slave device
 * @param slave Pointer to slave structure
 * @param ct Pointer to initialized control table
 * @return true on success, false on failure
 */
bool dxl_slave_attach_control_table(dxl_slave_t *slave, dxl_control_table_t *ct);

/**
 * @brief Set device ID
 * @param slave Pointer to slave structure
 * @param id New device ID (0-252)
 * @return true on success, false if invalid ID
 */
bool dxl_slave_set_id(dxl_slave_t *slave, uint8_t id);

/**
 * @brief Set status return level
 * @param slave Pointer to slave structure
 * @param level Status return level (0, 1, or 2)
 */
void dxl_slave_set_status_return_level(dxl_slave_t *slave, uint8_t level);

/**
 * @brief Set return delay time
 * @param slave Pointer to slave structure
 * @param delay_us Delay time in microseconds
 */
void dxl_slave_set_return_delay(dxl_slave_t *slave, uint16_t delay_us);

/**
 * @brief Set Sync/Bulk Read deferred response mode.
 * @param slave Pointer to slave structure
 * @param mode One of dxl_deferred_response_mode_t
 * @return true when the requested mode is supported and selected; false for
 *         NULL, invalid, or compile-time-disabled modes. A rejected request
 *         leaves the slave in the safe SNOOP mode.
 */
bool dxl_slave_set_deferred_response_mode(dxl_slave_t *slave,
                                          dxl_deferred_response_mode_t mode);

/**
 * @brief Set timed-slot interval used by DXL_DEFERRED_MODE_TIMED_SLOT.
 * @param slave Pointer to slave structure
 * @param slot_us Slot duration in microseconds
 * @return true when accepted. When timed slots are compile-time disabled, only
 *         zero is accepted.
 */
bool dxl_slave_set_deferred_slot_us(dxl_slave_t *slave, uint32_t slot_us);

/**
 * @brief Set the inactivity timeout for normal snooped responses.
 * @param slave Pointer to slave structure
 * @param timeout_us Timeout in microseconds (0 disables timeout)
 */
void dxl_slave_set_deferred_snoop_timeout_us(dxl_slave_t *slave,
                                             uint32_t timeout_us);

/**
 * @brief Set Fast Sync/Bulk residue inter-byte timeout
 * @param slave Pointer to slave structure
 * @param timeout_us Timeout in microseconds (0 disables timeout)
 */
void dxl_slave_set_fast_residue_timeout_us(dxl_slave_t *slave, uint32_t timeout_us);

/**
 * @brief Configure fast-path CRC selection.
 *
 * Passing NULL restores the default policy. This only selects between existing
 * software and platform CRC backends; it does not change the DXL CRC algorithm.
 */
void dxl_slave_set_fast_crc_policy(dxl_slave_t *slave,
                                   const dxl_fast_crc_policy_t *policy);

/**
 * @brief Install an optional dispatch policy for realtime/background splitting.
 */
void dxl_slave_set_dispatch_policy(dxl_slave_t *slave,
                                   dxl_dispatch_policy_cb_t policy_cb,
                                   void *user_data);

/**
 * @brief Set the current dispatch context before calling a process function.
 */
void dxl_slave_set_dispatch_context(dxl_slave_t *slave,
                                    dxl_dispatch_context_t context);

dxl_dispatch_context_t dxl_slave_get_dispatch_context(const dxl_slave_t *slave);

bool dxl_slave_has_deferred_instruction(const dxl_slave_t *slave);

/**
 * @brief Dispatch one complete packet deferred by the dispatch policy.
 */
bool dxl_slave_process_deferred_instruction(dxl_slave_t *slave);

/**
 * @brief Reset dispatch-policy counters without changing any pending packet.
 */
void dxl_slave_reset_dispatch_policy_stats(dxl_slave_t *slave);

/**
 * @brief Set the byte budget for opt-in deferred normal status construction.
 *
 * A value of 0 keeps the legacy immediate normal status path. Non-zero values
 * let background READ/status responses stage payload bytes and build/stuff/CRC
 * the status packet over bounded foreground slices.
 */
void dxl_slave_set_normal_status_build_budget(dxl_slave_t *slave,
                                              uint16_t byte_budget);

bool dxl_slave_has_pending_status(const dxl_slave_t *slave);
/* True only inside the queued ordinary Read preparation phase. */
bool dxl_slave_preparing_unicast_read(const dxl_slave_t *slave);

/**
 * @brief Return true while a reboot/reset/bootloader action is pending.
 */
bool dxl_slave_has_pending_side_effect(const dxl_slave_t *slave);

/**
 * @brief Return true when a pending side effect can run without truncating TX.
 *
 * A side effect is ready only after any delayed status response has completed
 * and the transport no longer owns an asynchronous transmission.
 */
bool dxl_slave_side_effect_ready(const dxl_slave_t *slave);

bool dxl_slave_has_pending_deferred_status(const dxl_slave_t *slave);

/**
 * @brief Advance one pending normal status packet.
 *
 * @param byte_budget Maximum payload/TX/CRC bytes to process. 0 means use the
 * configured normal status build budget; if that is also 0, process without a
 * byte limit.
 * @return true if work progressed or a packet was transmitted.
 */
bool dxl_slave_process_pending_status(dxl_slave_t *slave, uint16_t byte_budget);

bool dxl_slave_process_pending_status_budgeted(
    dxl_slave_t *slave,
    dxl_status_build_budget_t *budget);

/*============================================================================*/
/* Callback Registration                                                      */
/*============================================================================*/

/**
 * @brief Set event callback
 * @param slave Pointer to slave structure
 * @param cb Callback function
 * @param user_data User context passed to callback
 */
void dxl_slave_set_event_callback(dxl_slave_t *slave, dxl_event_cb_t cb, void *user_data);

/**
 * @brief Set reboot callback
 * @param slave Pointer to slave structure
 * @param cb Callback function
 */
void dxl_slave_set_reboot_callback(dxl_slave_t *slave, dxl_reboot_cb_t cb);

/**
 * @brief Set bootloader entry callback
 * @param slave Pointer to slave structure
 * @param cb Callback function
 */
void dxl_slave_set_bootloader_entry_callback(dxl_slave_t *slave, dxl_bootloader_entry_cb_t cb);

/**
 * @brief Set the optional pre-status factory reset callback
 * @param slave Pointer to slave structure
 * @param cb Callback that performs durable preparation and returns a DXL error
 *
 * The callback runs before any factory-reset status packet is sent. Returning
 * an error prevents the post-status reset callback from being scheduled or
 * invoked. Passing NULL preserves the legacy behavior.
 */
void dxl_slave_set_reset_prepare_callback(dxl_slave_t *slave,
                                          dxl_reset_prepare_cb_t cb);

/**
 * @brief Set factory reset callback
 * @param slave Pointer to slave structure
 * @param cb Callback function
 */
void dxl_slave_set_reset_callback(dxl_slave_t *slave, dxl_reset_cb_t cb);

/**
 * @brief Set optional fast-path board callbacks.
 */
/** Direct optimized writes use write_notify_cb instead of the CT notifier when
 * configured, so boards can defer work outside the response context. Unchanged
 * memory-backed writes do not notify. Positive custom-write results do notify.
 * Indirect address/data writes retain the common CT notification path.
 */
void dxl_slave_set_fast_callbacks(dxl_slave_t *slave,
                                  dxl_fast_read_cb_t read_cb,
                                  dxl_fast_write_notify_cb_t write_notify_cb,
                                  void *user_data);

void dxl_slave_set_fast_read_view_callback(dxl_slave_t *slave,
                                           dxl_fast_read_view_cb_t read_view_cb,
                                           void *user_data);

void dxl_slave_set_fast_unstuffed_read_view_callback(dxl_slave_t *slave,
                                                     dxl_fast_read_view_cb_t read_view_cb,
                                                     void *user_data);

/**
 * @brief Register a stable readable window for the shared fast read path.
 *
 * Any Fast Sync/Fast Bulk subrange fully contained in the window can be served
 * from `data + (address - window.address)`. The data pointer must stay valid
 * while registered. Set DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX only when the
 * bytes are immutable until TX completes, such as a published snapshot.
 * Mutable windows are copied into response-owned storage before TX starts.
 */
bool dxl_slave_register_fast_read_window(dxl_slave_t *slave,
                                         uint16_t address,
                                         uint16_t length,
                                         const uint8_t *data,
                                         uint8_t flags);

bool dxl_slave_update_fast_read_window_data(dxl_slave_t *slave,
                                            uint16_t address,
                                            uint16_t length,
                                            const uint8_t *data);

void dxl_slave_clear_fast_read_windows(dxl_slave_t *slave);

/*============================================================================*/
/* Main Processing Functions                                                  */
/*============================================================================*/

/**
 * @brief Process incoming data (call regularly from main loop or ISR)
 * @param slave Pointer to slave structure
 * @return Number of bytes processed
 * 
 * This function reads available data from the HAL and processes it through
 * the packet parser. When a complete valid packet is received for this device,
 * it is automatically processed.
 */
uint16_t dxl_slave_process(dxl_slave_t *slave);

/**
 * @brief Process incoming data with the foreground streaming parser.
 * @param slave Pointer to slave structure
 * @param max_bytes Maximum bytes to consume this call, or 0 for unlimited
 * @return Number of bytes consumed from the HAL
 *
 * Unlike dxl_slave_process_fast(), this path does not wait for a complete
 * packet in the HAL ring and then parse it. It consumes bytes incrementally,
 * maintains parser/CRC state, and dispatches the completed validated packet
 * through the shared fast-capable instruction path.
 */
uint16_t dxl_slave_process_streaming(dxl_slave_t *slave, uint16_t max_bytes);

/**
 * @brief Advance only an already-owned deferred response.
 * @param slave Pointer to slave structure
 * @param max_bytes Maximum response-chain bytes to consume, or 0 for unlimited
 * @return Number of response-chain bytes consumed from the HAL
 *
 * This path is intentionally narrower than dxl_slave_process_streaming().
 * It may snoop the preceding status/fast-response bytes needed to transmit an
 * already-created deferred response, but it never dispatches an instruction
 * packet and never executes a deferred application side effect. Bytes after
 * the exact Fast response-chain prefix remain buffered for the normal parser.
 */
uint16_t dxl_slave_process_deferred_response_streaming(
    dxl_slave_t *slave,
    uint16_t max_bytes);

/**
 * @brief Process one complete packet using optional DMA/ring fast callbacks.
 *
 * This is intended for UART IDLE IRQ or foreground "packet is complete" checks.
 * It never consumes partial packets. Unsupported/unsafe packets return FALLBACK
 * so the regular parser can handle them.
 */
dxl_fast_result_t dxl_slave_process_fast(dxl_slave_t *slave, uint16_t max_packet_size);
/** Also report consumed instruction bytes, excluding any following chain traffic. */
dxl_fast_result_t dxl_slave_process_fast_counted(dxl_slave_t *slave, uint16_t max_packet_size,
                                                 uint16_t *consumed_bytes);


/**
 * @brief Return true while a short complete packet should be held for fast processing.
 */
bool dxl_slave_should_hold_for_fast_packet(dxl_slave_t *slave,
                                           uint16_t pending,
                                           uint16_t max_packet_size);

/**
 * @brief Run deferred reset/reboot/bootloader side effects once TX is complete.
 */
void dxl_slave_process_deferred_side_effects(dxl_slave_t *slave);

/**
 * @brief Process a single received byte
 * @param slave Pointer to slave structure
 * @param byte Received byte
 * @return Parser state after processing
 * 
 * This function can be called from a UART receive ISR for byte-by-byte
 * processing.
 */
dxl_parse_state_t dxl_slave_process_byte(dxl_slave_t *slave, uint8_t byte);

/**
 * @brief Handle a complete received packet
 * @param slave Pointer to slave structure
 * @return Error code (DXL_ERR_NONE on success)
 * 
 * Called automatically when a valid packet is received, or can be called
 * manually if packet data is obtained by other means.
 */
uint8_t dxl_slave_handle_packet(dxl_slave_t *slave);

/**
 * @brief Reset parser state
 * @param slave Pointer to slave structure
 * 
 * Resets the parser to idle state, discarding any partial packet data.
 */
void dxl_slave_reset_parser(dxl_slave_t *slave);

/* Drop a partial frame, its fast hold and any predecessor-dependent
 * response after an RX discontinuity. Leave accepted side effects intact. */
void dxl_slave_reset_rx_stream(dxl_slave_t *slave);

/*============================================================================*/
/* Status Packet Transmission                                                 */
/*============================================================================*/

/**
 * @brief Send a status packet
 * @param slave Pointer to slave structure
 * @param error Error code to include
 * @param params Parameter data (can be NULL if param_length is 0)
 * @param param_length Length of parameter data
 * @return true on success, false on failure
 */
bool dxl_slave_send_status(dxl_slave_t *slave, uint8_t error, 
                           const uint8_t *params, uint16_t param_length);

/**
 * @brief Send a status packet with no parameters
 * @param slave Pointer to slave structure
 * @param error Error code
 * @return true on success, false on failure
 */
static inline bool dxl_slave_send_status_error(dxl_slave_t *slave, uint8_t error) {
    return dxl_slave_send_status(slave, error, NULL, 0);
}

/**
 * @brief Send a ping response
 * @param slave Pointer to slave structure
 * @return true on success, false on failure
 */
bool dxl_slave_send_ping_response(dxl_slave_t *slave);

/*============================================================================*/
/* Instruction Handlers                                                       */
/*============================================================================*/

/**
 * @brief Handle Ping instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_ping(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Read instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_read(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Write instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_write(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Reg Write instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_reg_write(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Action instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_action(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Factory Reset instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_factory_reset(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Reboot instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_reboot(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle project-specific Bootloader Entry instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_bootloader_entry(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Clear instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_clear(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Sync Read instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_sync_read(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Sync Write instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_sync_write(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Bulk Read instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_bulk_read(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Bulk Write instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
uint8_t dxl_handle_bulk_write(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Fast Sync Read instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 * 
 * Fast Sync Read is similar to Sync Read but the response packets
 * are sent without byte stuffing for faster processing.
 */
uint8_t dxl_handle_fast_sync_read(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Fast Bulk Read instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 * 
 * Fast Bulk Read is similar to Bulk Read but the response packets
 * are sent without byte stuffing for faster processing.
 */
uint8_t dxl_handle_fast_bulk_read(dxl_slave_t *slave, const dxl_packet_t *packet);

/**
 * @brief Handle Optimized Sync Protocol instruction
 * @param slave Pointer to slave structure
 * @param packet Received instruction packet
 * @return Error code
 */
#if DXL_ENABLE_FAST_SYNC_OPT
uint8_t dxl_handle_fast_sync_opt(dxl_slave_t *slave, const dxl_packet_t *packet);
#endif

/*============================================================================*/
/* Utility Functions                                                          */
/*============================================================================*/

/**
 * @brief Get current parser state
 * @param slave Pointer to slave structure
 * @return Current parser state
 */
static inline dxl_parse_state_t dxl_slave_get_parse_state(const dxl_slave_t *slave) {
    return slave->parse_state;
}

/**
 * @brief Check if device ID matches or is broadcast
 * @param slave Pointer to slave structure
 * @param id ID to check
 * @return true if matches or broadcast, false otherwise
 */
static inline bool dxl_slave_is_for_me(const dxl_slave_t *slave, uint8_t id) {
    return (id == slave->id || id == DXL_BROADCAST_ID);
}

/**
 * @brief Get receive packet data
 * @param slave Pointer to slave structure
 * @return Pointer to receive buffer
 */
static inline const uint8_t* dxl_slave_get_rx_packet(const dxl_slave_t *slave) {
    return slave->rx_packet.data;
}

/**
 * @brief Get packet statistics
 * @param slave Pointer to slave structure
 * @param rx_count Pointer to store RX count (can be NULL)
 * @param tx_count Pointer to store TX count (can be NULL)
 * @param err_count Pointer to store error count (can be NULL)
 */
void dxl_slave_get_stats(const dxl_slave_t *slave, uint32_t *rx_count, 
                         uint32_t *tx_count, uint32_t *err_count);

/**
 * @brief Get Fast Sync/Bulk diagnostic counters
 * @param slave Pointer to slave structure
 * @param deferred_wait_count Number of Fast deferred waits armed (can be NULL)
 * @param snoop_byte_count Number of Fast response bytes snooped (can be NULL)
 * @param deferred_send_count Number of Fast deferred responses sent (can be NULL)
 * @param tail_drain_byte_count Number of trailing Fast bytes drained after first TX (can be NULL)
 * @param tail_drain_incomplete_count Number of incomplete trailing drains (can be NULL)
 */
void dxl_slave_get_fast_diagnostics(const dxl_slave_t *slave,
                                    uint32_t *deferred_wait_count,
                                    uint32_t *snoop_byte_count,
                                    uint32_t *deferred_send_count,
                                    uint32_t *tail_drain_byte_count,
                                    uint32_t *tail_drain_incomplete_count,
                                    uint32_t *chain_validation_error_count);

/**
 * @brief Get Fast Sync/Bulk residue timeout count
 * @param slave Pointer to slave structure
 * @return Number of expired Fast residue waits/discards
 */
uint32_t dxl_slave_get_fast_residue_timeout_count(const dxl_slave_t *slave);

/**
 * @brief Get the number of normal snoop transactions cancelled on timeout.
 */
uint32_t dxl_slave_get_deferred_snoop_timeout_count(
    const dxl_slave_t *slave);

/**
 * @brief Reset packet statistics
 * @param slave Pointer to slave structure
 */
void dxl_slave_reset_stats(dxl_slave_t *slave);

/*============================================================================*/
/* Deferred Response API for Sync/Bulk Read Ordering                          */
/*============================================================================*/

/**
 * @brief Check if there is a deferred response pending
 * @param slave Pointer to slave structure
 * @return true if a deferred response is waiting
 */
static inline bool dxl_slave_has_deferred_response(const dxl_slave_t *slave) {
    return slave != NULL && slave->deferred_pending;
}

/**
 * @brief Get the number of responses that must be seen before sending ours
 * @param slave Pointer to slave structure
 * @return Number of responses to wait for (0 means send immediately)
 */
static inline uint8_t dxl_slave_get_responses_before(const dxl_slave_t *slave) {
    return slave != NULL ? slave->deferred_responses_before : 0;
}

/**
 * @brief Get the current count of responses seen
 * @param slave Pointer to slave structure
 * @return Number of responses seen so far
 */
static inline uint8_t dxl_slave_get_responses_seen(const dxl_slave_t *slave) {
    return slave != NULL ? slave->deferred_responses_seen : 0;
}

/**
 * @brief Notify the slave that a status response was observed on the bus
 * @param slave Pointer to slave structure
 * 
 * dxl_slave_process() performs this automatically in SNOOP mode when bytes
 * from prior status packets are present in the HAL RX stream. This API remains
 * available for external bus monitors and tests.
 */
void dxl_slave_notify_bus_response(dxl_slave_t *slave);

/**
 * @brief Feed a snooped byte into the running CRC accumulator
 * @param slave Pointer to slave structure
 * @param byte The byte observed on the bus
 * 
 * Call this for every byte observed on the bus during Fast Sync/Bulk Read
 * deferred response waiting. This allows the slave to calculate the correct
 * running CRC for its inner/packet CRC when it's not the first device.
 */
void dxl_slave_snoop_byte(dxl_slave_t *slave, uint8_t byte);

/**
 * @brief Reset the bus snooping CRC accumulator
 * @param slave Pointer to slave structure
 * 
 * Call this when starting to wait for a new deferred response.
 */
void dxl_slave_reset_bus_crc(dxl_slave_t *slave);

/**
 * @brief Check if the deferred response is ready to send
 * @param slave Pointer to slave structure
 * @return true if response should be sent now
 */
bool dxl_slave_should_send_deferred(const dxl_slave_t *slave);

/**
 * @brief Send the deferred response now (if pending)
 * @param slave Pointer to slave structure
 * @return true if response was sent, false if no pending response
 * 
 * This function sends the stored deferred response. Call this when
 * dxl_slave_should_send_deferred() returns true, or after a timeout.
 */
bool dxl_slave_send_deferred_response(dxl_slave_t *slave);

/**
 * @brief Cancel any pending deferred response
 * @param slave Pointer to slave structure
 */
void dxl_slave_cancel_deferred(dxl_slave_t *slave);

/**
 * @brief Get pointer to deferred response data
 * @param slave Pointer to slave structure
 * @param length Output: length of deferred data
 * @return Pointer to deferred response data, or NULL if no pending response
 * 
 * For Fast format, the data contains [ERR][ID][Data][CRC]. The CRC is a
 * placeholder until dxl_slave_send_deferred_response() recalculates it from
 * the snooped running CRC.
 */
const uint8_t *dxl_slave_get_deferred_data(const dxl_slave_t *slave, uint16_t *length);

/**
 * @brief Check if deferred response is Fast format
 * @param slave Pointer to slave structure
 * @return true if pending deferred response is Fast Sync/Bulk Read format
 */
bool dxl_slave_is_deferred_fast(const dxl_slave_t *slave);

/**
 * @brief Send deferred response with pre-calculated CRC
 * @param slave Pointer to slave structure
 * @param crc Pre-calculated CRC to append (running CRC for Fast format)
 * @return true if response was sent
 * 
 * For Fast combined format, the caller should:
 * 1. Get deferred data via dxl_slave_get_deferred_data()
 * 2. Calculate running CRC over (bus_snoop_buffer + deferred data without CRC)
 * 3. Call this function with the calculated CRC
 */
bool dxl_slave_send_deferred_with_crc(dxl_slave_t *slave, uint16_t crc);

#ifdef __cplusplus
}
#endif

#endif /* DXL_SLAVE_H */
