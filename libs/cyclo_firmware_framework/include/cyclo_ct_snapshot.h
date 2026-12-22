#ifndef CYCLO_CT_SNAPSHOT_H_
#define CYCLO_CT_SNAPSHOT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dxl_control_table.h"
#include "dxl_slave.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CYCLO_CT_SNAPSHOT_PUBLISH_BANK 0x01u
#define CYCLO_CT_SNAPSHOT_PUBLISH_CT   0x02u

typedef struct {
  uint16_t address;
  uint16_t length;
  const uint8_t *data;
} cyclo_ct_snapshot_segment_t;

typedef struct {
  uint16_t address;
  uint16_t length;
  size_t data_offset;
} cyclo_ct_snapshot_segment_layout_t;

typedef struct {
  const void *snapshots;
  size_t snapshot_stride;
  uint8_t snapshot_count;
  const cyclo_ct_snapshot_segment_layout_t *layout;
  uint8_t layout_count;
} cyclo_ct_snapshot_struct_segment_provider_t;

typedef struct cyclo_ct_snapshot_bank cyclo_ct_snapshot_bank_t;

typedef struct {
  cyclo_ct_snapshot_bank_t *owner;
  uint8_t readers;
} cyclo_ct_snapshot_slot_t;

struct cyclo_ct_snapshot_bank {
  cyclo_ct_snapshot_slot_t *slots;
  uint8_t anonymous_holds;
  uint8_t bank_count;
  uint8_t active;
  uint8_t write;
  uint8_t hold_count;
  uint8_t max_hold_count;
  uint32_t publish_count;
  uint32_t acquire_count;
  uint32_t release_count;
  uint32_t publish_hold_skip_count;
  uint32_t invalid_release_count;
};

typedef struct {
  uint8_t hold_count;
  uint8_t max_hold_count;
  uint32_t publish_count;
  uint32_t acquire_count;
  uint32_t release_count;
  uint32_t publish_hold_skip_count;
  uint32_t invalid_release_count;
} cyclo_ct_publish_gate_t;

typedef struct {
  cyclo_ct_publish_gate_t *publish_gate;
  dxl_fast_read_view_release_cb_t next_release_cb;
  void *next_release_user_data;
  uint8_t gate_acquired;
} cyclo_ct_snapshot_dxl_capture_release_t;

bool cyclo_ct_snapshot_dxl_capture_begin(
    cyclo_ct_publish_gate_t *publish_gate,
    cyclo_ct_snapshot_dxl_capture_release_t *release_state);

void cyclo_ct_snapshot_dxl_capture_release(
    cyclo_ct_snapshot_dxl_capture_release_t *release_state);

void cyclo_ct_snapshot_dxl_capture_attach_view(
    cyclo_ct_snapshot_dxl_capture_release_t *release_state,
    dxl_fast_read_view_t *view,
    dxl_fast_read_view_release_cb_t next_release_cb,
    void *next_release_user_data);

typedef struct {
  uint8_t *data;
  uint16_t length;
  uint16_t base;
} cyclo_ct_snapshot_writer_t;

static inline bool cyclo_ct_snapshot_write_u8(uint8_t *data,
                                              uint16_t data_len,
                                              uint16_t base,
                                              uint16_t address,
                                              uint8_t value)
{
  uint32_t offset;

  if (data == NULL || address < base) {
    return false;
  }
  offset = (uint32_t)address - base;
  if (offset >= data_len) {
    return false;
  }
  data[offset] = value;
  return true;
}

static inline bool cyclo_ct_snapshot_write_u16_le(uint8_t *data,
                                                  uint16_t data_len,
                                                  uint16_t base,
                                                  uint16_t address,
                                                  uint16_t value)
{
  uint32_t offset;

  if (data == NULL || address < base) {
    return false;
  }
  offset = (uint32_t)address - base;
  if ((offset + 1u) >= data_len) {
    return false;
  }
  data[offset] = (uint8_t)(value & 0xffu);
  data[offset + 1u] = (uint8_t)((value >> 8) & 0xffu);
  return true;
}

static inline bool cyclo_ct_snapshot_write_u32_le(uint8_t *data,
                                                  uint16_t data_len,
                                                  uint16_t base,
                                                  uint16_t address,
                                                  uint32_t value)
{
  uint32_t offset;

  if (data == NULL || address < base) {
    return false;
  }
  offset = (uint32_t)address - base;
  if ((offset + 3u) >= data_len) {
    return false;
  }
  data[offset] = (uint8_t)(value & 0xffu);
  data[offset + 1u] = (uint8_t)((value >> 8) & 0xffu);
  data[offset + 2u] = (uint8_t)((value >> 16) & 0xffu);
  data[offset + 3u] = (uint8_t)((value >> 24) & 0xffu);
  return true;
}

static inline cyclo_ct_snapshot_writer_t cyclo_ct_snapshot_writer_init(
    uint8_t *data,
    uint16_t length,
    uint16_t base)
{
  cyclo_ct_snapshot_writer_t writer;

  writer.data = data;
  writer.length = length;
  writer.base = base;
  return writer;
}

static inline bool cyclo_ct_snapshot_writer_write_u8(
    const cyclo_ct_snapshot_writer_t *writer,
    uint16_t address,
    uint8_t value)
{
  return writer != NULL &&
         cyclo_ct_snapshot_write_u8(writer->data,
                                    writer->length,
                                    writer->base,
                                    address,
                                    value);
}

static inline bool cyclo_ct_snapshot_writer_write_u16_le(
    const cyclo_ct_snapshot_writer_t *writer,
    uint16_t address,
    uint16_t value)
{
  return writer != NULL &&
         cyclo_ct_snapshot_write_u16_le(writer->data,
                                        writer->length,
                                        writer->base,
                                        address,
                                        value);
}

static inline bool cyclo_ct_snapshot_writer_write_u32_le(
    const cyclo_ct_snapshot_writer_t *writer,
    uint16_t address,
    uint32_t value)
{
  return writer != NULL &&
         cyclo_ct_snapshot_write_u32_le(writer->data,
                                        writer->length,
                                        writer->base,
                                        address,
                                        value);
}

typedef struct {
  const uint8_t *data;
  uint16_t address;
  uint16_t length;
  uint32_t sequence;
  uint8_t bank;
} cyclo_ct_snapshot_view_t;

typedef enum {
  CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE = 0,
  CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_STABLE,
  CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_SCRATCH,
  CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_CHUNKED_CAPTURE,
  CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_STABLE,
  CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_SCRATCH,
  CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_CHUNKED_CAPTURE,
} cyclo_ct_snapshot_fast_view_source_t;

typedef uint8_t (*cyclo_ct_snapshot_segment_provider_t)(
    uint8_t bank,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    void *user);

typedef struct {
  const dxl_control_table_t *ct;
  cyclo_ct_snapshot_bank_t *bank;
  cyclo_ct_snapshot_segment_t *segments;
  uint8_t bank_index;
  uint8_t segment_count;
  uint8_t active;
  uint8_t indirect;
  uint16_t address;
  uint16_t length;
  /* Direct captures reuse this source until the address leaves the run. */
  uint16_t run_start;
  uint16_t run_end;
  const uint8_t *run_data;
  dxl_fast_read_view_release_cb_t next_release_cb;
  void *next_release_user_data;
} cyclo_ct_snapshot_dxl_read_source_t;

typedef struct {
  dxl_control_table_t *ct;
  cyclo_ct_snapshot_bank_t *bank;
  cyclo_ct_snapshot_segment_provider_t provider;
  void *provider_user;
  cyclo_ct_snapshot_segment_t *segments;
  uint8_t max_segments;
  uint8_t *direct_scratch;
  uint16_t direct_scratch_size;
  uint8_t *indirect_scratch;
  uint16_t indirect_scratch_size;
} cyclo_ct_snapshot_fast_view_config_t;

typedef struct {
  cyclo_ct_snapshot_fast_view_config_t base;
  uint8_t *direct_capture_scratch;
  uint16_t direct_capture_scratch_size;
  uint8_t *indirect_capture_scratch;
  uint16_t indirect_capture_scratch_size;
  dxl_fast_read_view_release_cb_t capture_release_cb;
  void *capture_release_user_data;
  cyclo_ct_publish_gate_t *capture_publish_gate;
  cyclo_ct_snapshot_dxl_capture_release_t *capture_release_state;
  cyclo_ct_snapshot_dxl_read_source_t *capture_source;
} cyclo_ct_snapshot_dxl_fast_view_config_t;

typedef uint32_t (*cyclo_ct_snapshot_cycle_now_cb_t)(void *user);

typedef void (*cyclo_ct_snapshot_dxl_read_view_observer_t)(
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_dispatch_context_t context,
    bool prepared,
    cyclo_ct_snapshot_fast_view_source_t source,
    uint32_t cycles,
    void *user);

typedef struct {
  cyclo_ct_snapshot_dxl_fast_view_config_t config;
  cyclo_ct_snapshot_dxl_read_source_t capture_source;
  cyclo_ct_snapshot_cycle_now_cb_t cycle_now;
  void *cycle_user;
  cyclo_ct_snapshot_dxl_read_view_observer_t observer;
  void *observer_user;
} cyclo_ct_snapshot_dxl_read_view_provider_t;

typedef struct {
  cyclo_ct_snapshot_struct_segment_provider_t segment_provider;
  cyclo_ct_snapshot_dxl_read_view_provider_t read_view_provider;
} cyclo_ct_snapshot_dxl_struct_read_view_provider_t;

void cyclo_ct_snapshot_fast_view_config_init(
    cyclo_ct_snapshot_fast_view_config_t *config,
    dxl_control_table_t *ct,
    cyclo_ct_snapshot_bank_t *bank,
    cyclo_ct_snapshot_segment_provider_t provider,
    void *provider_user,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    uint8_t *direct_scratch,
    uint16_t direct_scratch_size,
    uint8_t *indirect_scratch,
    uint16_t indirect_scratch_size);

void cyclo_ct_snapshot_dxl_fast_view_config_init(
    cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_control_table_t *ct,
    cyclo_ct_snapshot_bank_t *bank,
    cyclo_ct_snapshot_segment_provider_t provider,
    void *provider_user,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    uint8_t *direct_scratch,
    uint16_t direct_scratch_size,
    uint8_t *indirect_scratch,
    uint16_t indirect_scratch_size,
    uint8_t *direct_capture_scratch,
    uint16_t direct_capture_scratch_size,
    uint8_t *indirect_capture_scratch,
    uint16_t indirect_capture_scratch_size,
    cyclo_ct_publish_gate_t *capture_publish_gate,
    cyclo_ct_snapshot_dxl_capture_release_t *capture_release_state);

void cyclo_ct_snapshot_dxl_read_view_provider_init(
    cyclo_ct_snapshot_dxl_read_view_provider_t *provider_context,
    dxl_control_table_t *ct,
    cyclo_ct_snapshot_bank_t *bank,
    cyclo_ct_snapshot_segment_provider_t provider,
    void *provider_user,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    uint8_t *direct_scratch,
    uint16_t direct_scratch_size,
    uint8_t *indirect_scratch,
    uint16_t indirect_scratch_size,
    uint8_t *direct_capture_scratch,
    uint16_t direct_capture_scratch_size,
    uint8_t *indirect_capture_scratch,
    uint16_t indirect_capture_scratch_size,
    cyclo_ct_publish_gate_t *capture_publish_gate,
    cyclo_ct_snapshot_dxl_capture_release_t *capture_release_state,
    cyclo_ct_snapshot_cycle_now_cb_t cycle_now,
    void *cycle_user,
    cyclo_ct_snapshot_dxl_read_view_observer_t observer,
    void *observer_user);

void cyclo_ct_snapshot_struct_segment_provider_init(
    cyclo_ct_snapshot_struct_segment_provider_t *provider,
    const void *snapshots,
    size_t snapshot_stride,
    uint8_t snapshot_count,
    const cyclo_ct_snapshot_segment_layout_t *layout,
    uint8_t layout_count);

uint8_t cyclo_ct_snapshot_struct_segments(
    const cyclo_ct_snapshot_struct_segment_provider_t *provider,
    uint8_t snapshot_index,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments);

uint8_t cyclo_ct_snapshot_struct_segment_provider_cb(
    uint8_t bank,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    void *user);

void cyclo_ct_snapshot_dxl_struct_read_view_provider_init(
    cyclo_ct_snapshot_dxl_struct_read_view_provider_t *provider_context,
    dxl_control_table_t *ct,
    cyclo_ct_snapshot_bank_t *bank,
    const void *snapshots,
    size_t snapshot_stride,
    uint8_t snapshot_count,
    const cyclo_ct_snapshot_segment_layout_t *layout,
    uint8_t layout_count,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    uint8_t *direct_scratch,
    uint16_t direct_scratch_size,
    uint8_t *indirect_scratch,
    uint16_t indirect_scratch_size,
    uint8_t *direct_capture_scratch,
    uint16_t direct_capture_scratch_size,
    uint8_t *indirect_capture_scratch,
    uint16_t indirect_capture_scratch_size,
    cyclo_ct_publish_gate_t *capture_publish_gate,
    cyclo_ct_snapshot_dxl_capture_release_t *capture_release_state,
    cyclo_ct_snapshot_cycle_now_cb_t cycle_now,
    void *cycle_user,
    cyclo_ct_snapshot_dxl_read_view_observer_t observer,
    void *observer_user);

uint8_t cyclo_ct_snapshot_dxl_struct_segments(
    const cyclo_ct_snapshot_dxl_struct_read_view_provider_t *provider_context,
    uint8_t snapshot_index,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments);

bool cyclo_ct_snapshot_dxl_struct_read_view_provider_cb(
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_dispatch_context_t context,
    dxl_fast_read_view_t *view,
    void *user_data);

bool cyclo_ct_snapshot_read_byte(const cyclo_ct_snapshot_segment_t *segments,
                                 uint8_t segment_count,
                                 const uint8_t *ct_data,
                                 uint16_t ct_size,
                                 uint16_t address,
                                 uint8_t *out);

bool cyclo_ct_snapshot_range_overlaps(const cyclo_ct_snapshot_segment_t *segments,
                                      uint8_t segment_count,
                                      uint16_t address,
                                      uint16_t length);

bool cyclo_ct_snapshot_gather_range(const cyclo_ct_snapshot_segment_t *segments,
                                    uint8_t segment_count,
                                    const uint8_t *ct_data,
                                    uint16_t ct_size,
                                    uint16_t address,
                                    uint16_t length,
                                    uint8_t *out);

bool cyclo_ct_snapshot_copy_segments_to_ct(
    dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count);

uint8_t cyclo_ct_snapshot_publish_segments_to_ct(
    cyclo_ct_snapshot_bank_t *bank,
    uint8_t write_index,
    cyclo_ct_publish_gate_t *publish_gate,
    dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count);

bool cyclo_ct_snapshot_gather_indirect(const dxl_control_table_t *ct,
                                       const cyclo_ct_snapshot_segment_t *segments,
                                       uint8_t segment_count,
                                       uint16_t indirect_address,
                                       uint16_t length,
                                       uint8_t *out);

bool cyclo_ct_snapshot_prepare_direct_fast_read_view(
    const dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    uint8_t *scratch,
    uint16_t scratch_size,
    dxl_fast_read_view_t *view);

bool cyclo_ct_snapshot_prepare_indirect_unstuffed_fast_read_view(
    const dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint16_t length,
    uint8_t *scratch,
    uint16_t scratch_size,
    dxl_fast_read_view_t *view);

bool cyclo_ct_snapshot_prepare_indirect_fast_read_view(
    const dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint16_t length,
    uint8_t *scratch,
    uint16_t scratch_size,
    dxl_fast_read_view_t *view);

bool cyclo_ct_snapshot_bank_init(cyclo_ct_snapshot_bank_t *bank,
                                 uint8_t bank_count);

/* Single serialized writer and serialized metadata operations, as for bank_init.
 * Slots live as long as the bank. With slots, next_write returns UINT8_MAX
 * when all alternatives are pinned. Readers can acquire only the active slot,
 * so the selected write slot stays private until the writer publishes it. */
bool cyclo_ct_snapshot_bank_init_slots(cyclo_ct_snapshot_bank_t *bank,
                                       cyclo_ct_snapshot_slot_t *slots,
                                       uint8_t bank_count);

uint8_t cyclo_ct_snapshot_bank_active(const cyclo_ct_snapshot_bank_t *bank);

uint8_t cyclo_ct_snapshot_bank_next_write(const cyclo_ct_snapshot_bank_t *bank);

bool cyclo_ct_snapshot_bank_publish_try(cyclo_ct_snapshot_bank_t *bank,
                                        uint8_t write_index);

/* The unindexed acquire/release pair freezes publication for its lifetime.
 * Snapshot views use their recorded bank index when slots are configured. */
bool cyclo_ct_snapshot_bank_acquire(cyclo_ct_snapshot_bank_t *bank,
                                    uint8_t *active_index);

bool cyclo_ct_snapshot_bank_release(cyclo_ct_snapshot_bank_t *bank);

void cyclo_ct_snapshot_bank_reset_stats(cyclo_ct_snapshot_bank_t *bank);

void cyclo_ct_publish_gate_init(cyclo_ct_publish_gate_t *gate);

bool cyclo_ct_publish_gate_acquire(cyclo_ct_publish_gate_t *gate);

bool cyclo_ct_publish_gate_release(cyclo_ct_publish_gate_t *gate);

bool cyclo_ct_publish_gate_can_publish(const cyclo_ct_publish_gate_t *gate);

bool cyclo_ct_publish_gate_note_publish(cyclo_ct_publish_gate_t *gate);

void cyclo_ct_publish_gate_reset_stats(cyclo_ct_publish_gate_t *gate);

bool cyclo_ct_snapshot_acquire_direct_view(
    cyclo_ct_snapshot_bank_t *bank,
    cyclo_ct_snapshot_segment_provider_t provider,
    void *provider_user,
    uint16_t address,
    uint16_t length,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    cyclo_ct_snapshot_view_t *view);

bool cyclo_ct_snapshot_acquire_indirect_view(
    const dxl_control_table_t *ct,
    cyclo_ct_snapshot_bank_t *bank,
    cyclo_ct_snapshot_segment_provider_t provider,
    void *provider_user,
    uint16_t indirect_address,
    uint16_t length,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    cyclo_ct_snapshot_view_t *view);

bool cyclo_ct_snapshot_release_view(cyclo_ct_snapshot_bank_t *bank,
                                    cyclo_ct_snapshot_view_t *view);

bool cyclo_ct_snapshot_prepare_direct_banked_fast_read_view(
    const cyclo_ct_snapshot_fast_view_config_t *config,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source);

bool cyclo_ct_snapshot_prepare_indirect_banked_fast_read_view(
    const cyclo_ct_snapshot_fast_view_config_t *config,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source);

bool cyclo_ct_snapshot_prepare_banked_fast_read_view(
    const cyclo_ct_snapshot_fast_view_config_t *config,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source);

/* Supply additional immutable spans while the selected slot and mirror gate are
 * held. Return zero to decline. The caller owns descriptors until view release. */
typedef uint8_t (*cyclo_ct_mixed_read_segments_cb_t)(
    uint8_t slot, cyclo_ct_snapshot_segment_t *segments, uint8_t count,
    uint8_t capacity, uint16_t address, uint16_t length, void *user);

bool cyclo_ct_snapshot_prepare_mixed_dxl_read_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context, uint16_t address, uint16_t length,
    cyclo_ct_mixed_read_segments_cb_t prepare, void *user, dxl_fast_read_view_t *view);

bool cyclo_ct_snapshot_prepare_direct_dxl_banked_fast_read_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source);

bool cyclo_ct_snapshot_prepare_indirect_dxl_banked_fast_read_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source);

bool cyclo_ct_snapshot_prepare_dxl_banked_fast_read_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source);
bool cyclo_ct_snapshot_dxl_read_view_provider_cb(
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_dispatch_context_t context,
    dxl_fast_read_view_t *view,
    void *user_data);

#ifdef __cplusplus
}
#endif

#endif
