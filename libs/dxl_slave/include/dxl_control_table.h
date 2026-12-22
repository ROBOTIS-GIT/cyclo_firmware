/**
 * @file dxl_control_table.h
 * @brief Control Table interface for Dynamixel Slave
 * 
 * The control table is the memory-mapped register interface that defines
 * all configurable parameters and state for a Dynamixel device.
 */

#ifndef DXL_CONTROL_TABLE_H
#define DXL_CONTROL_TABLE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================*/
/* Configuration                                                              */
/*============================================================================*/

#ifndef DXL_CONTROL_TABLE_SIZE
#define DXL_CONTROL_TABLE_SIZE      256     /**< Default control table size */
#endif

/*============================================================================*/
/* Access Permissions                                                         */
/*============================================================================*/

/**
 * @brief Access permission flags for control table entries
 */
typedef enum {
    DXL_ACCESS_NONE  = 0x00,    /**< No access */
    DXL_ACCESS_R     = 0x01,    /**< Read only */
    DXL_ACCESS_W     = 0x02,    /**< Write only */
    DXL_ACCESS_RW    = 0x03,    /**< Read and write */
    DXL_ACCESS_ROM   = 0x04,    /**< ROM (read only, persisted) */
    DXL_ACCESS_RAM   = 0x08,    /**< RAM (volatile) */
    DXL_ACCESS_EEPROM = 0x10,   /**< EEPROM (non-volatile, limited writes) */
} dxl_access_t;

/*============================================================================*/
/* Standard Control Table Addresses (Common to most devices)                  */
/*============================================================================*/

/* EEPROM Area (addresses 0-63 typical) */
#define DXL_ADDR_MODEL_NUMBER       0       /* 2 bytes, R */
#define DXL_ADDR_MODEL_INFO         2       /* 4 bytes, R */
#define DXL_ADDR_FIRMWARE_VERSION   6       /* 1 byte, R */
#define DXL_ADDR_ID                 7       /* 1 byte, RW */
#define DXL_ADDR_BAUD_RATE          8       /* 1 byte, RW */
#define DXL_ADDR_RETURN_DELAY_TIME  9       /* 1 byte, RW */
#define DXL_ADDR_DRIVE_MODE         10      /* 1 byte, RW */
#define DXL_ADDR_OPERATING_MODE     11      /* 1 byte, RW */
#define DXL_ADDR_SECONDARY_ID       12      /* 1 byte, RW */
#define DXL_ADDR_PROTOCOL_TYPE      13      /* 1 byte, RW */

/* RAM Area (addresses 64+ typical) */
#define DXL_ADDR_TORQUE_ENABLE      64      /* 1 byte, RW */
#define DXL_ADDR_LED                65      /* 1 byte, RW */
#define DXL_ADDR_STATUS_RETURN_LVL  68      /* 1 byte, RW */
#define DXL_ADDR_REGISTERED_INST    69      /* 1 byte, R */
#define DXL_ADDR_HARDWARE_ERROR     70      /* 1 byte, R */

/*============================================================================*/
/* Control Table Entry Definition                                             */
/*============================================================================*/

/**
 * @brief Control table entry descriptor
 */
typedef struct {
    uint16_t address;       /**< Starting address */
    uint8_t  size;          /**< Size in bytes (1, 2, or 4) */
    uint8_t  access;        /**< Access permissions (dxl_access_t flags) */
    int32_t  min_value;     /**< Minimum allowed value */
    int32_t  max_value;     /**< Maximum allowed value */
    int32_t  default_value; /**< Default value */
} dxl_ct_entry_t;

/*============================================================================*/
/* Control Table Callback Types                                               */
/*============================================================================*/

/**
 * @brief Callback for read operations
 * @param address Starting address being read
 * @param data Buffer to store read data
 * @param length Number of bytes to read
 * @param user_data User-provided context
 * @return Number of bytes actually read, or negative error code
 */
typedef int16_t (*dxl_ct_read_cb_t)(uint16_t address, uint8_t *data, 
                                    uint16_t length, void *user_data);

/**
 * @brief Callback for write operations
 * @param address Starting address being written
 * @param data Data being written
 * @param length Number of bytes to write
 * @param user_data User-provided context
 * @return Number of bytes actually written, or negative error code
 */
typedef int16_t (*dxl_ct_write_cb_t)(uint16_t address, const uint8_t *data, 
                                     uint16_t length, void *user_data);

/**
 * @brief Callback for post-write notification
 * @param address Address that was written
 * @param length Number of bytes written
 * @param user_data User-provided context
 */
typedef void (*dxl_ct_write_notify_cb_t)(uint16_t address, uint16_t length, 
                                          void *user_data);

/*============================================================================*/
/* Control Table Structure                                                    */
/*============================================================================*/

/**
 * @brief Cached indirect-data mapping entry.
 *
 * Boards can provide one static entry per indirect data byte. The control table
 * keeps this cache in sync when indirect address registers are written through
 * dxl_ct_write(), avoiding repeated 16-bit address-table decoding in hot reads.
 */
typedef struct {
    uint16_t target;                    /**< Mapped control-table byte address */
    uint16_t contiguous_run;            /**< Readable target+i bytes from this entry */
    uint8_t access;                     /**< Cached access permission for target */
    uint8_t valid;                      /**< Non-zero when target is usable */
} dxl_ct_indirect_map_entry_t;

/* Called after a cached interval is rebuilt, including access-map changes. */
typedef void (*dxl_ct_indirect_update_cb_t)(const dxl_ct_indirect_map_entry_t *map,
                                             uint16_t first, uint16_t count,
                                             void *user);


/**
 * @brief Control table management structure
 */
typedef struct {
    uint8_t *data;                      /**< Raw data storage */
    uint16_t size;                      /**< Total size in bytes */
    
    /* Access permission map (1 byte per address) */
    const uint8_t *access_map;          /**< Access permissions (NULL = all RW) */
    uint8_t access_map_all_readable;    /**< Cached proof that every byte has read permission */
    uint8_t access_map_all_writable;    /**< Cached proof that every byte has write permission */
    
    /* Callbacks for custom handling */
    dxl_ct_read_cb_t read_cb;           /**< Custom read callback */
    dxl_ct_write_cb_t write_cb;         /**< Custom write callback */
    dxl_ct_write_notify_cb_t notify_cb; /**< Post-write notification callback */
    void *user_data;                    /**< User context for callbacks */
    
    /* Registered write buffer (for Reg Write instruction) */
    uint8_t *reg_data;                  /**< Registered write data */
    uint16_t reg_address;               /**< Registered write address */
    uint16_t reg_length;                /**< Registered write length */
    bool reg_pending;                   /**< Registration pending flag */

    /* Optional Dynamixel indirect-address/data windows */
    uint16_t indirect_address_base;      /**< Start of 2-byte indirect address entries */
    uint16_t indirect_address_count;     /**< Number of indirect address entries */
    uint16_t indirect_data_base;         /**< Start of 1-byte indirect data shadow */
    uint16_t indirect_data_count;        /**< Number of indirect data bytes */
    dxl_ct_indirect_map_entry_t *indirect_map; /**< Optional cached mappings */
    uint16_t indirect_map_count;         /**< Number of entries in indirect_map */
    dxl_ct_indirect_update_cb_t indirect_update_cb;
    void *indirect_update_user;

} dxl_control_table_t;

/*============================================================================*/
/* Control Table Functions                                                    */
/*============================================================================*/

/**
 * @brief Initialize control table with static buffer
 * @param ct Pointer to control table structure
 * @param data Pointer to data buffer
 * @param size Size of data buffer
 * @return true on success, false on failure
 */
bool dxl_ct_init(dxl_control_table_t *ct, uint8_t *data, uint16_t size);

/**
 * @brief Set access permission map
 * @param ct Pointer to control table
 * @param access_map Pointer to access map (size bytes, one per address)
 */
void dxl_ct_set_access_map(dxl_control_table_t *ct, const uint8_t *access_map);

/**
 * @brief Rebuild cached access-map proofs after changing an access map in place.
 *
 * Boards usually fill the access map once before calling dxl_ct_set_access_map().
 * If a board edits that map later, it should call this helper so fast read/write
 * permission checks stay safe, including cached indirect target permissions.
 * Direct whole-table-readable checks retain their O(1) fast path.
 */
void dxl_ct_refresh_access_cache(dxl_control_table_t *ct);

/**
 * @brief Set custom read callback
 * @param ct Pointer to control table
 * @param cb Callback function
 * @param user_data User context passed to callback
 */
void dxl_ct_set_read_callback(dxl_control_table_t *ct, dxl_ct_read_cb_t cb, void *user_data);

/**
 * @brief Set custom write callback
 * @param ct Pointer to control table
 * @param cb Callback function
 * @param user_data User context passed to callback
 */
void dxl_ct_set_write_callback(dxl_control_table_t *ct, dxl_ct_write_cb_t cb, void *user_data);

/**
 * @brief Set post-write notification callback
 * @param ct Pointer to control table
 * @param cb Callback function
 * @param user_data User context passed to callback
 */
void dxl_ct_set_notify_callback(dxl_control_table_t *ct, dxl_ct_write_notify_cb_t cb, void *user_data);

/**
 * @brief Configure standard Dynamixel indirect address/data windows.
 *
 * The indirect data range is maintained as a shadow inside ct->data. Reads from
 * that range refresh the shadow first; writes to that range are mapped to the
 * configured target addresses and validated like ordinary writes.
 */
void dxl_ct_configure_indirect(dxl_control_table_t *ct,
                               uint16_t address_base,
                               uint16_t address_count,
                               uint16_t data_base,
                               uint16_t data_count);

/**
 * @brief Provide a static cache for indirect address mappings.
 *
 * The cache must contain at least one entry per indirect data byte. Passing NULL
 * or too few entries disables the cache and falls back to direct address-table
 * lookup. No memory is allocated by the library.
 */
void dxl_ct_configure_indirect_map_cache(dxl_control_table_t *ct,
                                         dxl_ct_indirect_map_entry_t *map,
                                         uint16_t count);

/**
 * @brief Rebuild all cached indirect mappings from the address table.
 */
void dxl_ct_rebuild_indirect_map(dxl_control_table_t *ct);

/* Registration replays the current cache before subsequent incremental updates. */
void dxl_ct_observe_indirect_map(dxl_control_table_t *ct, dxl_ct_indirect_update_cb_t cb,
                                 void *user);


/**
 * @brief Return true when a range overlaps the configured indirect data window.
 */
bool dxl_ct_range_overlaps_indirect_data(const dxl_control_table_t *ct,
                                         uint16_t address,
                                         uint16_t length);

/**
 * @brief Return true when a range overlaps the configured indirect address table.
 */
bool dxl_ct_range_overlaps_indirect_address(const dxl_control_table_t *ct,
                                            uint16_t address,
                                            uint16_t length);

/**
 * @brief Resolve an indirect-data range to one readable contiguous source range.
 *
 * Returns false unless the full requested range is inside the indirect-data
 * window and every indirect byte maps to source_address + byte_index.
 */
bool dxl_ct_indirect_data_contiguous_source(const dxl_control_table_t *ct,
                                            uint16_t address,
                                            uint16_t length,
                                            uint16_t *source_address);

/**
 * @brief Refresh indirect data shadow bytes for the requested range.
 */
bool dxl_ct_refresh_indirect_shadow(dxl_control_table_t *ct, uint16_t address, uint16_t length);

/**
 * @brief Prepare a contiguous read view into control-table memory.
 *
 * This helper is intended for fast response paths that can expose ct->data
 * directly. It validates bounds and read access, refreshes indirect data shadow
 * bytes when needed, and returns a stable pointer to &ct->data[address].
 */
bool dxl_ct_prepare_read_view(dxl_control_table_t *ct,
                              uint16_t address,
                              uint16_t length,
                              const uint8_t **data_ptr);

/**
 * @brief Prepare a read view and report whether a status packet needs stuffing.
 *
 * This is the preferred fast-read helper for memory-backed control tables. It
 * validates the read, refreshes indirect shadow bytes when needed, and checks
 * the requested status-packet payload on demand for the DXL byte-stuffing
 * hazard sequence.
 */
bool dxl_ct_prepare_status_read_view(dxl_control_table_t *ct,
                                     uint16_t address,
                                     uint16_t length,
                                     uint8_t status_error,
                                     const uint8_t **data_ptr,
                                     bool *needs_stuffing);

/**
 * @brief Check if address range is readable
 * @param ct Pointer to control table
 * @param address Starting address
 * @param length Number of bytes
 * @return true if readable, false otherwise
 */
bool dxl_ct_can_read(const dxl_control_table_t *ct, uint16_t address, uint16_t length);

/**
 * @brief Check if address range is writable
 * @param ct Pointer to control table
 * @param address Starting address
 * @param length Number of bytes
 * @return true if writable, false otherwise
 */
bool dxl_ct_can_write(const dxl_control_table_t *ct, uint16_t address, uint16_t length);

/**
 * @brief Read data from control table
 * @param ct Pointer to control table
 * @param address Starting address
 * @param data Buffer to store read data
 * @param length Number of bytes to read
 * @return Number of bytes read, or negative error code
 */
int16_t dxl_ct_read(dxl_control_table_t *ct, uint16_t address, uint8_t *data, uint16_t length);

/**
 * @brief Write data to control table
 * @param ct Pointer to control table
 * @param address Starting address
 * @param data Data to write
 * @param length Number of bytes to write
 * @return Number of bytes written, or negative error code
 */
/* Indirect writes prevalidate every current/proposed target before mutation or
 * notification. Invalid mappings are zero-readable, never writable; repairing
 * an invalid mapping requires a separate mapping write before its data write.
 * Overlapping address/data windows reject writes touching indirect data. Custom
 * write callbacks remain responsible for their own value/failure semantics;
 * this API cannot roll back side effects of a callback that later fails. */
int16_t dxl_ct_write(dxl_control_table_t *ct, uint16_t address, const uint8_t *data, uint16_t length);

/** Same write/access/callback/map semantics, but notification belongs to caller.
 * Used by latency-critical dispatchers with an explicit deferred notifier.
 * Does not mutate callback registration or notification configuration.
 */
int16_t dxl_ct_write_without_notify(dxl_control_table_t *ct, uint16_t address,
                                    const uint8_t *data, uint16_t length);


/**
 * @brief Register data for later write (Reg Write instruction)
 * @param ct Pointer to control table
 * @param address Starting address
 * @param data Data to register
 * @param length Number of bytes
 * @return true on success, false on failure
 */
bool dxl_ct_reg_write(dxl_control_table_t *ct, uint16_t address, const uint8_t *data, uint16_t length);

/**
 * @brief Execute registered write (Action instruction)
 * @param ct Pointer to control table
 * @return true if write was executed, false if nothing registered
 */
bool dxl_ct_action(dxl_control_table_t *ct);

/**
 * @brief Check if a registered write is pending
 * @param ct Pointer to control table
 * @return true if pending, false otherwise
 */
static inline bool dxl_ct_is_reg_pending(const dxl_control_table_t *ct) {
    return ct->reg_pending;
}

/*============================================================================*/
/* Direct Data Access (for internal use)                                      */
/*============================================================================*/

/**
 * @brief Read 8-bit value directly from control table
 * @param ct Pointer to control table
 * @param address Address to read
 * @return Value at address
 */
static inline uint8_t dxl_ct_read8(const dxl_control_table_t *ct, uint16_t address) {
    if (address >= ct->size) return 0;
    return ct->data[address];
}

/**
 * @brief Read 16-bit value directly from control table (little-endian)
 * @param ct Pointer to control table
 * @param address Starting address
 * @return Value at address
 */
static inline uint16_t dxl_ct_read16(const dxl_control_table_t *ct, uint16_t address) {
    if (address + 1 >= ct->size) return 0;
    return (uint16_t)ct->data[address] | ((uint16_t)ct->data[address + 1] << 8);
}

/**
 * @brief Read 32-bit value directly from control table (little-endian)
 * @param ct Pointer to control table
 * @param address Starting address
 * @return Value at address
 */
static inline uint32_t dxl_ct_read32(const dxl_control_table_t *ct, uint16_t address) {
    if (address + 3 >= ct->size) return 0;
    return (uint32_t)ct->data[address] |
           ((uint32_t)ct->data[address + 1] << 8) |
           ((uint32_t)ct->data[address + 2] << 16) |
           ((uint32_t)ct->data[address + 3] << 24);
}

/**
 * @brief Write 8-bit value directly to control table
 * @param ct Pointer to control table
 * @param address Address to write
 * @param value Value to write
 */
static inline void dxl_ct_write8(dxl_control_table_t *ct, uint16_t address, uint8_t value) {
    if (address < ct->size) {
        if (ct->data[address] == value) {
            return;
        }
        ct->data[address] = value;
    }
}

/**
 * @brief Write 16-bit value directly to control table (little-endian)
 * @param ct Pointer to control table
 * @param address Starting address
 * @param value Value to write
 */
static inline void dxl_ct_write16(dxl_control_table_t *ct, uint16_t address, uint16_t value) {
    if (address + 1 < ct->size) {
        if (dxl_ct_read16(ct, address) == value) {
            return;
        }
        ct->data[address] = (uint8_t)(value & 0xFF);
        ct->data[address + 1] = (uint8_t)((value >> 8) & 0xFF);
    }
}

/**
 * @brief Write 32-bit value directly to control table (little-endian)
 * @param ct Pointer to control table
 * @param address Starting address
 * @param value Value to write
 */
static inline void dxl_ct_write32(dxl_control_table_t *ct, uint16_t address, uint32_t value) {
    if (address + 3 < ct->size) {
        if (dxl_ct_read32(ct, address) == value) {
            return;
        }
        ct->data[address] = (uint8_t)(value & 0xFF);
        ct->data[address + 1] = (uint8_t)((value >> 8) & 0xFF);
        ct->data[address + 2] = (uint8_t)((value >> 16) & 0xFF);
        ct->data[address + 3] = (uint8_t)((value >> 24) & 0xFF);
    }
}

#ifdef __cplusplus
}
#endif

#endif /* DXL_CONTROL_TABLE_H */
