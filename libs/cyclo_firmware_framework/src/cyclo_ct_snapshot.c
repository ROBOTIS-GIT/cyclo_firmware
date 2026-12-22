#include "cyclo_ct_snapshot.h"

#include <stddef.h>
#include <string.h>

static bool segment_contains(const cyclo_ct_snapshot_segment_t *segment,
                             uint16_t address)
{
  uint32_t end;

  if (segment == NULL || segment->data == NULL || segment->length == 0u) {
    return false;
  }

  end = (uint32_t)segment->address + segment->length;
  return (uint32_t)address >= segment->address && (uint32_t)address < end;
}

static bool segment_overlaps(const cyclo_ct_snapshot_segment_t *segment,
                             uint16_t address,
                             uint16_t length)
{
  uint32_t end;
  uint32_t segment_end;

  if (segment == NULL || segment->data == NULL || segment->length == 0u || length == 0u) {
    return false;
  }

  end = (uint32_t)address + length;
  segment_end = (uint32_t)segment->address + segment->length;
  return (uint32_t)address < segment_end && (uint32_t)segment->address < end;
}

static const uint8_t *segment_range_view(
    const cyclo_ct_snapshot_segment_t *segment,
    uint16_t address,
    uint16_t length)
{
  uint32_t end;
  uint32_t segment_end;

  if (segment == NULL || segment->data == NULL || length == 0u) {
    return NULL;
  }

  end = (uint32_t)address + length;
  segment_end = (uint32_t)segment->address + segment->length;
  if ((uint32_t)address < segment->address || end > segment_end) {
    return NULL;
  }

  return &segment->data[address - segment->address];
}

static const uint8_t *single_segment_range_view(
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint16_t length)
{
  if (segments == NULL && segment_count != 0u) {
    return NULL;
  }

  for (uint8_t i = 0u; i < segment_count; i++) {
    const uint8_t *view = segment_range_view(&segments[i], address, length);
    if (view != NULL) {
      return view;
    }
  }

  return NULL;
}

static const cyclo_ct_snapshot_segment_t *segment_for_address(
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint32_t *next_segment_start)
{
  const cyclo_ct_snapshot_segment_t *match = NULL;
  uint32_t next_start = UINT32_MAX;

  if (segments == NULL && segment_count != 0u) {
    return NULL;
  }

  for (uint8_t i = 0u; i < segment_count; i++) {
    const cyclo_ct_snapshot_segment_t *segment = &segments[i];
    uint32_t segment_start;
    uint32_t segment_end;

    if (segment == NULL || segment->data == NULL || segment->length == 0u) {
      continue;
    }

    segment_start = segment->address;
    segment_end = segment_start + segment->length;
    if ((uint32_t)address >= segment_start && (uint32_t)address < segment_end) {
      match = segment;
      break;
    }
    if (segment_start > address && segment_start < next_start) {
      next_start = segment_start;
    }
  }

  if (next_segment_start != NULL) {
    *next_segment_start = next_start;
  }
  return match;
}

static bool gather_range_runs(const cyclo_ct_snapshot_segment_t *segments,
                              uint8_t segment_count,
                              const uint8_t *ct_data,
                              uint16_t ct_size,
                              uint16_t address,
                              uint16_t length,
                              uint8_t *out,
                              cyclo_ct_snapshot_dxl_read_source_t *source)
{
  uint32_t cursor;
  uint32_t end;
  uint16_t out_offset = 0u;

  if (out == NULL || ct_data == NULL || length == 0u ||
      (segments == NULL && segment_count != 0u)) {
    return false;
  }

  end = (uint32_t)address + length;
  if (address >= ct_size || end > ct_size) {
    return false;
  }

  cursor = address;
  while (cursor < end) {
    const uint8_t *data;
    uint32_t run_end;

    if (source != NULL && cursor >= source->run_start && cursor < source->run_end) {
      data = source->run_data + (cursor - source->run_start);
      run_end = source->run_end;
    } else {
      uint32_t next_start = UINT32_MAX;
      const cyclo_ct_snapshot_segment_t *segment =
          segment_for_address(segments, segment_count, (uint16_t)cursor, &next_start);

      if (segment != NULL) {
        data = segment->data + (cursor - segment->address);
        run_end = (uint32_t)segment->address + segment->length;
      } else {
        data = ct_data + cursor;
        run_end = next_start;
      }
      if (run_end > ct_size) {
        run_end = ct_size;
      }
      /* An earlier descriptor starting inside a match wins a fresh lookup
       * at its own address. Keep the original per-call behavior on overlap. */
      if (source != NULL && next_start >= run_end) {
        source->run_start = (uint16_t)cursor;
        source->run_end = (uint16_t)run_end;
        source->run_data = data;
      }
    }

    const uint16_t copy_len = (uint16_t)((run_end < end ? run_end : end) - cursor);
    memcpy(&out[out_offset], data, copy_len);
    cursor += copy_len;
    out_offset = (uint16_t)(out_offset + copy_len);
  }

  return true;
}

static bool single_segment_range_match(
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint16_t length,
    const uint8_t **data)
{
  const uint8_t *view;

  if (data == NULL) {
    return false;
  }

  view = single_segment_range_view(segments, segment_count, address, length);
  if (view == NULL) {
    return false;
  }

  *data = view;
  return true;
}

static void snapshot_view_clear(cyclo_ct_snapshot_view_t *view)
{
  if (view == NULL) {
    return;
  }

  view->data = NULL;
  view->address = 0u;
  view->length = 0u;
  view->sequence = 0u;
  view->bank = 0u;
}

static void fast_view_clear(dxl_fast_read_view_t *view)
{
  if (view == NULL) {
    return;
  }

  view->data = NULL;
  view->length = 0u;
  view->flags = 0u;
  view->release_cb = NULL;
  view->release_user_data = NULL;
  view->copy_cb = NULL;
  view->copy_user_data = NULL;
  view->span_cb = NULL;
}

static void snapshot_release_fast_read_view(void *user_data)
{
  if (user_data != NULL) {
    (void)cyclo_ct_snapshot_bank_release((cyclo_ct_snapshot_bank_t *)user_data);
  }
}

static bool snapshot_acquire_index(cyclo_ct_snapshot_bank_t *bank, uint8_t *index);
static bool snapshot_release_index(cyclo_ct_snapshot_bank_t *bank, uint8_t index);

static void snapshot_release_slot(void *user_data)
{
  cyclo_ct_snapshot_slot_t *slot = user_data;
  (void)snapshot_release_index(slot->owner, (uint8_t)(slot - slot->owner->slots));
}

static void snapshot_attach_bank(dxl_fast_read_view_t *view,
                                 cyclo_ct_snapshot_bank_t *bank,
                                 uint8_t index)
{
  if (bank->slots != NULL) {
    view->release_cb = snapshot_release_slot;
    view->release_user_data = &bank->slots[index];
  } else {
    view->release_cb = snapshot_release_fast_read_view;
    view->release_user_data = bank;
  }
}

static bool fast_view_config_valid(
    const cyclo_ct_snapshot_fast_view_config_t *config)
{
  return config != NULL &&
         config->ct != NULL &&
         config->ct->data != NULL &&
         config->bank != NULL &&
         config->provider != NULL &&
         config->segments != NULL &&
         config->max_segments > 0u;
}

static bool view_points_into_segments(
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    const dxl_fast_read_view_t *view)
{
  if (segments == NULL || view == NULL || view->data == NULL || view->length == 0u) {
    return false;
  }

  for (uint8_t i = 0u; i < segment_count; i++) {
    const cyclo_ct_snapshot_segment_t *segment = &segments[i];
    uintptr_t segment_start;
    uintptr_t segment_end;
    uintptr_t view_start;
    uintptr_t view_end;

    if (segment->data == NULL || segment->length == 0u) {
      continue;
    }
    segment_start = (uintptr_t)segment->data;
    segment_end = segment_start + segment->length;
    view_start = (uintptr_t)view->data;
    view_end = view_start + view->length;
    if (view_start >= segment_start && view_end <= segment_end) {
      return true;
    }
  }

  return false;
}

static void fast_view_set_source(cyclo_ct_snapshot_fast_view_source_t *source,
                                 cyclo_ct_snapshot_fast_view_source_t value)
{
  if (source != NULL) {
    *source = value;
  }
}

static bool dxl_capture_context_enabled(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context)
{
  return config != NULL &&
         context == DXL_DISPATCH_CONTEXT_BACKGROUND &&
         (config->capture_release_cb != NULL ||
          (config->capture_publish_gate != NULL &&
           config->capture_release_state != NULL));
}

static bool dxl_capture_source_uses_capture_scratch(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    cyclo_ct_snapshot_fast_view_source_t source)
{
  if (config == NULL) {
    return false;
  }

  if (source == CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_SCRATCH) {
    return config->direct_capture_scratch != NULL &&
           config->direct_capture_scratch_size != 0u;
  }

  if (source == CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_SCRATCH) {
    return config->indirect_capture_scratch != NULL &&
           config->indirect_capture_scratch_size != 0u;
  }

  return false;
}

static bool dxl_capture_acquire_publish_gate(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config)
{
  if (config == NULL || config->capture_publish_gate == NULL) {
    return true;
  }
  if (config->capture_release_state == NULL) {
    return false;
  }
  return cyclo_ct_snapshot_dxl_capture_begin(config->capture_publish_gate,
                                             config->capture_release_state);
}

static void dxl_capture_release_view(void *user_data)
{
  cyclo_ct_snapshot_dxl_capture_release(
      (cyclo_ct_snapshot_dxl_capture_release_t *)user_data);
}

static void dxl_capture_effective_config(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    bool capture_enabled,
    cyclo_ct_snapshot_fast_view_config_t *effective)
{
  if (config == NULL || effective == NULL) {
    return;
  }

  *effective = config->base;
  if (!capture_enabled) {
    return;
  }

  if (config->direct_capture_scratch != NULL &&
      config->direct_capture_scratch_size != 0u) {
    effective->direct_scratch = config->direct_capture_scratch;
    effective->direct_scratch_size = config->direct_capture_scratch_size;
  }

  if (config->indirect_capture_scratch != NULL &&
      config->indirect_capture_scratch_size != 0u) {
    effective->indirect_scratch = config->indirect_capture_scratch;
    effective->indirect_scratch_size = config->indirect_capture_scratch_size;
  }
}

static void dxl_capture_mark_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    bool capture_enabled,
    cyclo_ct_snapshot_fast_view_source_t source,
    bool publish_gate_acquired,
    dxl_fast_read_view_t *view)
{
  if (!capture_enabled ||
      view == NULL ||
      !dxl_capture_source_uses_capture_scratch(config, source)) {
    return;
  }

  view->flags |= DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE;
  if (publish_gate_acquired && config->capture_release_state != NULL) {
    cyclo_ct_snapshot_dxl_capture_attach_view(
        config->capture_release_state,
        view,
        config->capture_release_cb,
        config->capture_release_user_data);
  } else {
    view->release_cb = config->capture_release_cb;
    view->release_user_data = config->capture_release_user_data;
  }
}

static bool dxl_capture_chunked_context_enabled(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context)
{
  return dxl_capture_context_enabled(config, context) &&
         config->capture_publish_gate != NULL &&
         config->capture_release_state != NULL &&
         config->capture_source != NULL;
}

static void dxl_chunked_read_source_clear(
    cyclo_ct_snapshot_dxl_read_source_t *source)
{
  if (source != NULL) {
    memset(source, 0, sizeof(*source));
  }
}

static void dxl_chunked_read_source_release(void *user_data)
{
  cyclo_ct_snapshot_dxl_read_source_t *source =
      (cyclo_ct_snapshot_dxl_read_source_t *)user_data;
  dxl_fast_read_view_release_cb_t next_release_cb;
  void *next_release_user_data;
  cyclo_ct_snapshot_bank_t *bank;
  uint8_t active;

  if (source == NULL) {
    return;
  }

  next_release_cb = source->next_release_cb;
  next_release_user_data = source->next_release_user_data;
  bank = source->bank;
  const uint8_t bank_index = source->bank_index;
  active = source->active;
  dxl_chunked_read_source_clear(source);

  if (active != 0u && bank != NULL) {
    (void)snapshot_release_index(bank, bank_index);
  }
  if (next_release_cb != NULL) {
    next_release_cb(next_release_user_data);
  }
}

/* Enable per target after qualifying mixed reads against sensor deadlines. */
#ifndef CYCLO_CT_DIRECT_READ_SPANS
#define CYCLO_CT_DIRECT_READ_SPANS 0
#endif

#if CYCLO_CT_DIRECT_READ_SPANS
/* A mixed range with overlapping descriptors retains the legacy gather semantics. */
static bool disjoint_read_range(const cyclo_ct_snapshot_dxl_read_source_t *source)
{
  for (uint8_t i = 0; i < source->segment_count; ++i) {
    const cyclo_ct_snapshot_segment_t *segment = &source->segments[i];
    if (!segment_overlaps(segment, source->address, source->length)) {
      continue;
    }
    for (uint8_t j = 0; j < i; ++j) {
      if (segment_overlaps(&source->segments[j], segment->address, segment->length)) {
        return false;
      }
    }
  }
  return true;
}

static const uint8_t *dxl_chunked_read_source_span(void *user, uint16_t offset, uint16_t *length)
{
  const cyclo_ct_snapshot_dxl_read_source_t *source = user;
  if (source == NULL || !source->active || offset >= source->length || length == NULL) {
    return NULL;
  }
  uint32_t address = (uint32_t)source->address + offset;
  uint32_t end = (uint32_t)source->address + source->length;
  uint32_t next;
  const cyclo_ct_snapshot_segment_t *segment =
      segment_for_address(source->segments, source->segment_count, (uint16_t)address, &next);
  const uint8_t *data;
  if (segment != NULL) {
    next = (uint32_t)segment->address + segment->length;
    data = segment->data + (address - segment->address);
  } else {
    data = &source->ct->data[address];
  }
  *length = (uint16_t)((next < end ? next : end) - address);
  return data;
}

#endif

static bool dxl_chunked_read_source_copy(uint16_t offset,
                                         uint8_t *data,
                                         uint16_t length,
                                         void *user_data)
{
  cyclo_ct_snapshot_dxl_read_source_t *source =
      (cyclo_ct_snapshot_dxl_read_source_t *)user_data;

  if (source == NULL ||
      source->active == 0u ||
      source->ct == NULL ||
      source->ct->data == NULL ||
      data == NULL ||
      (uint32_t)offset + length > source->length) {
    return false;
  }

  if (source->indirect != 0u) {
    return cyclo_ct_snapshot_gather_indirect(
        source->ct,
        source->segments,
        source->segment_count,
        (uint16_t)(source->address + offset),
        length,
        data);
  }

  return gather_range_runs(source->segments,
                           source->segment_count,
                           source->ct->data,
                           source->ct->size,
                           (uint16_t)(source->address + offset),
                           length,
                           data,
                           source);
}

static bool indirect_data_range_valid(const dxl_control_table_t *ct,
                                      uint16_t address,
                                      uint16_t length)
{
  uint32_t indirect_end;

  if (ct == NULL || length == 0u) {
    return false;
  }

  indirect_end = (uint32_t)ct->indirect_data_base + ct->indirect_data_count;
  return address >= ct->indirect_data_base &&
         (uint32_t)address + length <= indirect_end &&
         length <= ct->indirect_data_count;
}

static void dxl_chunked_read_source_prepare(
    cyclo_ct_snapshot_dxl_read_source_t *source,
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    uint8_t segment_count,
    uint8_t bank_index,
    uint16_t address,
    uint16_t length,
    bool indirect)
{
  dxl_chunked_read_source_clear(source);
  source->ct = config->base.ct;
  source->bank = config->base.bank;
  source->bank_index = bank_index;
  source->segments = config->base.segments;
  source->segment_count = segment_count;
  source->active = 1u;
  source->indirect = indirect ? 1u : 0u;
  source->address = address;
  source->length = length;
  source->next_release_cb = config->capture_release_cb;
  source->next_release_user_data = config->capture_release_user_data;
}

static bool dxl_capture_prepare_direct_chunked_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    cyclo_ct_mixed_read_segments_cb_t prepare_mixed, void *user,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source)
{
  const uint8_t *direct_view;
  uint8_t active_bank = 0u;
  uint8_t segment_count;

  if (!dxl_capture_chunked_context_enabled(config, context) ||
      view == NULL ||
      !fast_view_config_valid(&config->base) ||
      length == 0u ||
      (prepare_mixed == NULL && dxl_ct_range_overlaps_indirect_data(config->base.ct, address, length)) ||
      !dxl_ct_can_read(config->base.ct, address, length)) {
    return false;
  }

  if (!dxl_capture_acquire_publish_gate(config)) {
    return false;
  }
  if (!snapshot_acquire_index(config->base.bank, &active_bank)) {
    cyclo_ct_snapshot_dxl_capture_release(config->capture_release_state);
    return false;
  }

  segment_count = config->base.provider(active_bank,
                                        config->base.segments,
                                        config->base.max_segments,
                                        config->base.provider_user);
  if (prepare_mixed != NULL && segment_count != 0u && segment_count <= config->base.max_segments) {
    segment_count = prepare_mixed(active_bank, config->base.segments, segment_count,
                                 config->base.max_segments, address, length, user);
  }
  if (segment_count > config->base.max_segments ||
      !cyclo_ct_snapshot_range_overlaps(config->base.segments,
                                        segment_count,
                                        address,
                                        length)) {
    (void)snapshot_release_index(config->base.bank, active_bank);
    cyclo_ct_snapshot_dxl_capture_release(config->capture_release_state);
    return false;
  }

  direct_view = single_segment_range_view(config->base.segments,
                                          segment_count,
                                          address,
                                          length);
  if (direct_view != NULL) {
    cyclo_ct_snapshot_dxl_capture_release(config->capture_release_state);
    view->data = direct_view;
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX |
                  (force_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u);
    snapshot_attach_bank(view, config->base.bank, active_bank);
    fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_STABLE);
    return true;
  }

  dxl_chunked_read_source_prepare(config->capture_source,
                                  config,
                                  segment_count,
                                  active_bank,
                                  address,
                                  length,
                                  false);
  view->data = NULL;
  view->length = length;
  view->flags = DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE |
                (force_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u);
  view->copy_cb = dxl_chunked_read_source_copy;
  view->copy_user_data = config->capture_source;
  cyclo_ct_snapshot_dxl_capture_attach_view(config->capture_release_state,
                                            view,
                                            dxl_chunked_read_source_release,
                                            config->capture_source);
#if CYCLO_CT_DIRECT_READ_SPANS
  if (disjoint_read_range(config->capture_source)) {
    view->span_cb = dxl_chunked_read_source_span;
    view->flags |= DXL_FAST_READ_VIEW_FLAG_SPANS;
  }
#endif
  fast_view_set_source(source,
                       CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_CHUNKED_CAPTURE);
  return true;
}

bool cyclo_ct_snapshot_prepare_mixed_dxl_read_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context, uint16_t address, uint16_t length,
    cyclo_ct_mixed_read_segments_cb_t prepare, void *user, dxl_fast_read_view_t *view)
{
  if (config == NULL || config->base.ct == NULL || prepare == NULL ||
      !dxl_ct_range_overlaps_indirect_data(config->base.ct, address, length) ||
      indirect_data_range_valid(config->base.ct, address, length)) {
    return false;
  }
  return dxl_capture_prepare_direct_chunked_view(config, context, address, length,
                                                 false, prepare, user, view, NULL);
}

static bool dxl_capture_prepare_indirect_chunked_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source)
{
  cyclo_ct_snapshot_view_t snapshot_view;
  uint8_t active_bank = 0u;
  uint8_t segment_count;

  snapshot_view_clear(&snapshot_view);
  if (!dxl_capture_chunked_context_enabled(config, context) ||
      view == NULL ||
      !fast_view_config_valid(&config->base) ||
      !indirect_data_range_valid(config->base.ct, address, length)) {
    return false;
  }

  if (!dxl_capture_acquire_publish_gate(config)) {
    return false;
  }

  if (cyclo_ct_snapshot_acquire_indirect_view(config->base.ct,
                                              config->base.bank,
                                              config->base.provider,
                                              config->base.provider_user,
                                              address,
                                              length,
                                              config->base.segments,
                                              config->base.max_segments,
                                              &snapshot_view)) {
    cyclo_ct_snapshot_dxl_capture_release(config->capture_release_state);
    view->data = snapshot_view.data;
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX |
                  (force_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u);
    snapshot_attach_bank(view, config->base.bank, snapshot_view.bank);
    fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_STABLE);
    return true;
  }

  if (!snapshot_acquire_index(config->base.bank, &active_bank)) {
    cyclo_ct_snapshot_dxl_capture_release(config->capture_release_state);
    return false;
  }

  segment_count = config->base.provider(active_bank,
                                        config->base.segments,
                                        config->base.max_segments,
                                        config->base.provider_user);
  if (segment_count > config->base.max_segments) {
    (void)snapshot_release_index(config->base.bank, active_bank);
    cyclo_ct_snapshot_dxl_capture_release(config->capture_release_state);
    return false;
  }

  dxl_chunked_read_source_prepare(config->capture_source,
                                  config,
                                  segment_count,
                                  active_bank,
                                  address,
                                  length,
                                  true);
  view->data = NULL;
  view->length = length;
  view->flags = DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE |
                (force_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u);
  view->copy_cb = dxl_chunked_read_source_copy;
  view->copy_user_data = config->capture_source;
  cyclo_ct_snapshot_dxl_capture_attach_view(config->capture_release_state,
                                            view,
                                            dxl_chunked_read_source_release,
                                            config->capture_source);
  fast_view_set_source(source,
                       CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_CHUNKED_CAPTURE);
  return true;
}

bool cyclo_ct_snapshot_dxl_capture_begin(
    cyclo_ct_publish_gate_t *publish_gate,
    cyclo_ct_snapshot_dxl_capture_release_t *release_state)
{
  if (publish_gate == NULL || release_state == NULL) {
    return false;
  }
  if (release_state->gate_acquired != 0u &&
      release_state->publish_gate == publish_gate) {
    return false;
  }

  memset(release_state, 0, sizeof(*release_state));
  if (!cyclo_ct_publish_gate_acquire(publish_gate)) {
    return false;
  }
  release_state->publish_gate = publish_gate;
  release_state->gate_acquired = 1u;
  return true;
}

void cyclo_ct_snapshot_dxl_capture_release(
    cyclo_ct_snapshot_dxl_capture_release_t *release_state)
{
  dxl_fast_read_view_release_cb_t next_release_cb;
  void *next_release_user_data;
  cyclo_ct_publish_gate_t *publish_gate;

  if (release_state == NULL) {
    return;
  }

  next_release_cb = release_state->next_release_cb;
  next_release_user_data = release_state->next_release_user_data;
  publish_gate = release_state->publish_gate;
  release_state->next_release_cb = NULL;
  release_state->next_release_user_data = NULL;
  release_state->publish_gate = NULL;

  if (release_state->gate_acquired != 0u) {
    release_state->gate_acquired = 0u;
    (void)cyclo_ct_publish_gate_release(publish_gate);
  }

  if (next_release_cb != NULL) {
    next_release_cb(next_release_user_data);
  }
}

void cyclo_ct_snapshot_dxl_capture_attach_view(
    cyclo_ct_snapshot_dxl_capture_release_t *release_state,
    dxl_fast_read_view_t *view,
    dxl_fast_read_view_release_cb_t next_release_cb,
    void *next_release_user_data)
{
  if (release_state == NULL || view == NULL ||
      release_state->gate_acquired == 0u) {
    return;
  }

  release_state->next_release_cb = next_release_cb;
  release_state->next_release_user_data = next_release_user_data;
  view->flags |= DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE;
  view->release_cb = dxl_capture_release_view;
  view->release_user_data = release_state;
}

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
    uint16_t indirect_scratch_size)
{
  if (config == NULL) {
    return;
  }

  memset(config, 0, sizeof(*config));
  config->ct = ct;
  config->bank = bank;
  config->provider = provider;
  config->provider_user = provider_user;
  config->segments = segments;
  config->max_segments = max_segments;
  config->direct_scratch = direct_scratch;
  config->direct_scratch_size = direct_scratch_size;
  config->indirect_scratch = indirect_scratch;
  config->indirect_scratch_size = indirect_scratch_size;
}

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
    cyclo_ct_snapshot_dxl_capture_release_t *capture_release_state)
{
  if (config == NULL) {
    return;
  }

  memset(config, 0, sizeof(*config));
  cyclo_ct_snapshot_fast_view_config_init(&config->base,
                                          ct,
                                          bank,
                                          provider,
                                          provider_user,
                                          segments,
                                          max_segments,
                                          direct_scratch,
                                          direct_scratch_size,
                                          indirect_scratch,
                                          indirect_scratch_size);
  config->direct_capture_scratch = direct_capture_scratch;
  config->direct_capture_scratch_size = direct_capture_scratch_size;
  config->indirect_capture_scratch = indirect_capture_scratch;
  config->indirect_capture_scratch_size = indirect_capture_scratch_size;
  config->capture_publish_gate = capture_publish_gate;
  config->capture_release_state = capture_release_state;
}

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
    void *observer_user)
{
  if (provider_context == NULL) {
    return;
  }

  memset(provider_context, 0, sizeof(*provider_context));
  cyclo_ct_snapshot_dxl_fast_view_config_init(
      &provider_context->config,
      ct,
      bank,
      provider,
      provider_user,
      segments,
      max_segments,
      direct_scratch,
      direct_scratch_size,
      indirect_scratch,
      indirect_scratch_size,
      direct_capture_scratch,
      direct_capture_scratch_size,
      indirect_capture_scratch,
      indirect_capture_scratch_size,
      capture_publish_gate,
      capture_release_state);
  provider_context->config.capture_source = &provider_context->capture_source;
  provider_context->cycle_now = cycle_now;
  provider_context->cycle_user = cycle_user;
  provider_context->observer = observer;
  provider_context->observer_user = observer_user;
}

void cyclo_ct_snapshot_struct_segment_provider_init(
    cyclo_ct_snapshot_struct_segment_provider_t *provider,
    const void *snapshots,
    size_t snapshot_stride,
    uint8_t snapshot_count,
    const cyclo_ct_snapshot_segment_layout_t *layout,
    uint8_t layout_count)
{
  if (provider == NULL) {
    return;
  }

  memset(provider, 0, sizeof(*provider));
  provider->snapshots = snapshots;
  provider->snapshot_stride = snapshot_stride;
  provider->snapshot_count = snapshot_count;
  provider->layout = layout;
  provider->layout_count = layout_count;
}

uint8_t cyclo_ct_snapshot_struct_segments(
    const cyclo_ct_snapshot_struct_segment_provider_t *provider,
    uint8_t snapshot_index,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments)
{
  const uint8_t *snapshot;

  if (provider == NULL ||
      provider->snapshots == NULL ||
      provider->snapshot_stride == 0u ||
      provider->layout == NULL ||
      provider->layout_count == 0u ||
      snapshot_index >= provider->snapshot_count ||
      segments == NULL ||
      max_segments < provider->layout_count) {
    return 0u;
  }

  snapshot = (const uint8_t *)provider->snapshots +
             ((size_t)snapshot_index * provider->snapshot_stride);
  for (uint8_t i = 0u; i < provider->layout_count; i++) {
    const cyclo_ct_snapshot_segment_layout_t *item = &provider->layout[i];

    if (item->length == 0u ||
        item->data_offset > provider->snapshot_stride ||
        (size_t)item->length > provider->snapshot_stride - item->data_offset) {
      return 0u;
    }

    segments[i].address = item->address;
    segments[i].length = item->length;
    segments[i].data = &snapshot[item->data_offset];
  }

  return provider->layout_count;
}

uint8_t cyclo_ct_snapshot_struct_segment_provider_cb(
    uint8_t bank,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    void *user)
{
  return cyclo_ct_snapshot_struct_segments(
      (const cyclo_ct_snapshot_struct_segment_provider_t *)user,
      bank,
      segments,
      max_segments);
}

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
    void *observer_user)
{
  if (provider_context == NULL) {
    return;
  }

  memset(provider_context, 0, sizeof(*provider_context));
  cyclo_ct_snapshot_struct_segment_provider_init(
      &provider_context->segment_provider,
      snapshots,
      snapshot_stride,
      snapshot_count,
      layout,
      layout_count);
  cyclo_ct_snapshot_dxl_read_view_provider_init(
      &provider_context->read_view_provider,
      ct,
      bank,
      cyclo_ct_snapshot_struct_segment_provider_cb,
      &provider_context->segment_provider,
      segments,
      max_segments,
      direct_scratch,
      direct_scratch_size,
      indirect_scratch,
      indirect_scratch_size,
      direct_capture_scratch,
      direct_capture_scratch_size,
      indirect_capture_scratch,
      indirect_capture_scratch_size,
      capture_publish_gate,
      capture_release_state,
      cycle_now,
      cycle_user,
      observer,
      observer_user);
}

uint8_t cyclo_ct_snapshot_dxl_struct_segments(
    const cyclo_ct_snapshot_dxl_struct_read_view_provider_t *provider_context,
    uint8_t snapshot_index,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments)
{
  if (provider_context == NULL) {
    return 0u;
  }

  return cyclo_ct_snapshot_struct_segments(&provider_context->segment_provider,
                                           snapshot_index,
                                           segments,
                                           max_segments);
}

bool cyclo_ct_snapshot_dxl_struct_read_view_provider_cb(
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_dispatch_context_t context,
    dxl_fast_read_view_t *view,
    void *user_data)
{
  cyclo_ct_snapshot_dxl_struct_read_view_provider_t *provider_context =
      (cyclo_ct_snapshot_dxl_struct_read_view_provider_t *)user_data;

  if (provider_context == NULL) {
    return false;
  }

  return cyclo_ct_snapshot_dxl_read_view_provider_cb(
      address,
      length,
      force_unstuffed,
      context,
      view,
      &provider_context->read_view_provider);
}

bool cyclo_ct_snapshot_read_byte(const cyclo_ct_snapshot_segment_t *segments,
                                 uint8_t segment_count,
                                 const uint8_t *ct_data,
                                 uint16_t ct_size,
                                 uint16_t address,
                                 uint8_t *out)
{
  if (out == NULL || ct_data == NULL || address >= ct_size ||
      (segments == NULL && segment_count != 0u)) {
    return false;
  }

  for (uint8_t i = 0u; i < segment_count; i++) {
    const cyclo_ct_snapshot_segment_t *segment = &segments[i];
    if (segment_contains(segment, address)) {
      *out = segment->data[address - segment->address];
      return true;
    }
  }

  *out = ct_data[address];
  return true;
}

bool cyclo_ct_snapshot_range_overlaps(const cyclo_ct_snapshot_segment_t *segments,
                                      uint8_t segment_count,
                                      uint16_t address,
                                      uint16_t length)
{
  if (segments == NULL && segment_count != 0u) {
    return false;
  }

  for (uint8_t i = 0u; i < segment_count; i++) {
    if (segment_overlaps(&segments[i], address, length)) {
      return true;
    }
  }

  return false;
}

bool cyclo_ct_snapshot_gather_range(const cyclo_ct_snapshot_segment_t *segments,
                                    uint8_t segment_count,
                                    const uint8_t *ct_data,
                                    uint16_t ct_size,
                                    uint16_t address,
                                    uint16_t length,
                                    uint8_t *out)
{
  return gather_range_runs(segments,
                           segment_count,
                           ct_data,
                           ct_size,
                           address,
                           length,
                           out,
                           NULL);
}

bool cyclo_ct_snapshot_copy_segments_to_ct(
    dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count)
{
  if (ct == NULL || ct->data == NULL || (segments == NULL && segment_count != 0u)) {
    return false;
  }

  for (uint8_t i = 0u; i < segment_count; i++) {
    const cyclo_ct_snapshot_segment_t *segment = &segments[i];
    uint32_t end;

    if (segment->length == 0u) {
      continue;
    }
    if (segment->data == NULL) {
      return false;
    }

    end = (uint32_t)segment->address + segment->length;
    if (segment->address >= ct->size || end > ct->size) {
      return false;
    }

    memcpy(&ct->data[segment->address], segment->data, segment->length);
  }

  return true;
}

uint8_t cyclo_ct_snapshot_publish_segments_to_ct(
    cyclo_ct_snapshot_bank_t *bank,
    uint8_t write_index,
    cyclo_ct_publish_gate_t *publish_gate,
    dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count)
{
  uint8_t result = 0u;

  if (!cyclo_ct_snapshot_bank_publish_try(bank, write_index)) {
    return 0u;
  }
  result |= CYCLO_CT_SNAPSHOT_PUBLISH_BANK;

  if (publish_gate != NULL && !cyclo_ct_publish_gate_note_publish(publish_gate)) {
    return result;
  }

  if (cyclo_ct_snapshot_copy_segments_to_ct(ct, segments, segment_count)) {
    result |= CYCLO_CT_SNAPSHOT_PUBLISH_CT;
  }

  return result;
}

bool cyclo_ct_snapshot_gather_indirect(const dxl_control_table_t *ct,
                                       const cyclo_ct_snapshot_segment_t *segments,
                                       uint8_t segment_count,
                                       uint16_t indirect_address,
                                       uint16_t length,
                                       uint8_t *out)
{
  uint32_t indirect_end;
  uint16_t index;
  uint16_t end_index;
  uint16_t out_offset = 0u;

  if (ct == NULL || ct->data == NULL || out == NULL || length == 0u ||
      (segments == NULL && segment_count != 0u) ||
      ct->indirect_map == NULL ||
      ct->indirect_map_count < ct->indirect_data_count) {
    return false;
  }

  indirect_end = (uint32_t)ct->indirect_data_base + ct->indirect_data_count;
  if (indirect_address < ct->indirect_data_base ||
      (uint32_t)indirect_address + length > indirect_end ||
      length > ct->indirect_data_count) {
    return false;
  }

  index = (uint16_t)(indirect_address - ct->indirect_data_base);
  end_index = (uint16_t)(index + length);
  while (index < end_index) {
    const dxl_ct_indirect_map_entry_t *entry = &ct->indirect_map[index];
    uint16_t run_len;

    if (entry->contiguous_run == 0u) {
      run_len = 1u;
      while ((uint16_t)(index + run_len) < end_index &&
             ct->indirect_map[index + run_len].contiguous_run == 0u) {
        run_len++;
      }
      memset(&out[out_offset], 0, run_len);
    } else {
      run_len = entry->contiguous_run;
      if (run_len > (uint16_t)(end_index - index)) {
        run_len = (uint16_t)(end_index - index);
      }
      if (!gather_range_runs(segments,
                             segment_count,
                             ct->data,
                             ct->size,
                             entry->target,
                             run_len,
                             &out[out_offset],
                             NULL)) {
        return false;
      }
    }

    index = (uint16_t)(index + run_len);
    out_offset = (uint16_t)(out_offset + run_len);
  }

  return true;
}

bool cyclo_ct_snapshot_prepare_direct_fast_read_view(
    const dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    uint8_t *scratch,
    uint16_t scratch_size,
    dxl_fast_read_view_t *view)
{
  const uint8_t *direct_view;

  if (ct == NULL || ct->data == NULL || scratch == NULL || view == NULL ||
      length == 0u || length > scratch_size ||
      dxl_ct_range_overlaps_indirect_data(ct, address, length) ||
      !dxl_ct_can_read(ct, address, length) ||
      !cyclo_ct_snapshot_range_overlaps(segments, segment_count, address, length)) {
    return false;
  }

  direct_view = single_segment_range_view(segments, segment_count, address, length);
  if (direct_view != NULL) {
    view->data = direct_view;
    view->length = length;
    view->flags = force_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u;
    return true;
  }

  if (!cyclo_ct_snapshot_gather_range(segments,
                                      segment_count,
                                      ct->data,
                                      ct->size,
                                      address,
                                      length,
                                      scratch)) {
    return false;
  }

  view->data = scratch;
  view->length = length;
  view->flags = force_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u;
  return true;
}

static bool snapshot_prepare_indirect_fast_read_view(
    const dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint16_t length,
    uint8_t *scratch,
    uint16_t scratch_size,
    dxl_fast_read_view_t *view,
    bool force_unstuffed)
{
  if (ct == NULL || scratch == NULL || view == NULL ||
      length == 0u || length > scratch_size ||
      !dxl_ct_range_overlaps_indirect_data(ct, address, length)) {
    return false;
  }

  if (!cyclo_ct_snapshot_gather_indirect(ct,
                                         segments,
                                         segment_count,
                                         address,
                                         length,
                                         scratch)) {
    return false;
  }

  view->data = scratch;
  view->length = length;
  view->flags = force_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u;
  return true;
}

bool cyclo_ct_snapshot_prepare_indirect_fast_read_view(
    const dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint16_t length,
    uint8_t *scratch,
    uint16_t scratch_size,
    dxl_fast_read_view_t *view)
{
  return snapshot_prepare_indirect_fast_read_view(ct,
                                                  segments,
                                                  segment_count,
                                                  address,
                                                  length,
                                                  scratch,
                                                  scratch_size,
                                                  view,
                                                  false);
}

bool cyclo_ct_snapshot_prepare_indirect_unstuffed_fast_read_view(
    const dxl_control_table_t *ct,
    const cyclo_ct_snapshot_segment_t *segments,
    uint8_t segment_count,
    uint16_t address,
    uint16_t length,
    uint8_t *scratch,
    uint16_t scratch_size,
    dxl_fast_read_view_t *view)
{
  return snapshot_prepare_indirect_fast_read_view(ct,
                                                  segments,
                                                  segment_count,
                                                  address,
                                                  length,
                                                  scratch,
                                                  scratch_size,
                                                  view,
                                                  true);
}

bool cyclo_ct_snapshot_bank_init(cyclo_ct_snapshot_bank_t *bank,
                                 uint8_t bank_count)
{
  if (bank == NULL || bank_count < 2u) {
    return false;
  }

  bank->slots = NULL;
  bank->anonymous_holds = 0u;
  bank->bank_count = bank_count;
  bank->active = 0u;
  bank->write = 0u;
  bank->hold_count = 0u;
  bank->max_hold_count = 0u;
  bank->publish_count = 0u;
  bank->acquire_count = 0u;
  bank->release_count = 0u;
  bank->publish_hold_skip_count = 0u;
  bank->invalid_release_count = 0u;
  return true;
}

bool cyclo_ct_snapshot_bank_init_slots(cyclo_ct_snapshot_bank_t *bank,
                                       cyclo_ct_snapshot_slot_t *slots,
                                       uint8_t bank_count)
{
  if (slots == NULL || !cyclo_ct_snapshot_bank_init(bank, bank_count)) {
    return false;
  }
  bank->slots = slots;
  for (unsigned i = 0; i < bank_count; ++i) {
    slots[i].owner = bank;
    slots[i].readers = 0u;
  }
  return true;
}

uint8_t cyclo_ct_snapshot_bank_active(const cyclo_ct_snapshot_bank_t *bank)
{
  if (bank == NULL || bank->bank_count == 0u) {
    return 0u;
  }

  return bank->active;
}

uint8_t cyclo_ct_snapshot_bank_next_write(const cyclo_ct_snapshot_bank_t *bank)
{
  uint8_t next;

  if (bank == NULL || bank->bank_count == 0u) {
    return 0u;
  }

  if (bank->slots != NULL) {
    next = bank->active;
    for (unsigned step = 1; step < bank->bank_count; ++step) {
      if (++next == bank->bank_count) {
        next = 0u;
      }
      if (bank->slots[next].readers == 0u) {
        return next;
      }
    }
    return UINT8_MAX;
  }

  next = (uint8_t)((bank->write + 1u) % bank->bank_count);
  if (bank->bank_count > 1u && next == bank->active) {
    next = (uint8_t)((next + 1u) % bank->bank_count);
  }
  return next;
}

bool cyclo_ct_snapshot_bank_publish_try(cyclo_ct_snapshot_bank_t *bank,
                                        uint8_t write_index)
{
  if (bank == NULL || bank->bank_count < 2u || write_index >= bank->bank_count) {
    return false;
  }
  if (bank->anonymous_holds != 0u ||
      (bank->slots != NULL && (write_index == bank->active || bank->slots[write_index].readers != 0u))) {
    bank->publish_hold_skip_count++;
    return false;
  }

  bank->write = write_index;
  bank->active = write_index;
  bank->publish_count++;
  return true;
}

static bool bank_acquire(cyclo_ct_snapshot_bank_t *bank, uint8_t *active_index, bool indexed)
{
  if (bank == NULL || bank->bank_count < 2u) {
    return false;
  }

  if (active_index != NULL) {
    *active_index = bank->active;
  }
  if (bank->hold_count == UINT8_MAX) {
    return false;
  }
  if (indexed && bank->slots != NULL) {
    bank->slots[bank->active].readers++;
  } else {
    bank->anonymous_holds++;
  }
  bank->hold_count++;
  if (bank->hold_count > bank->max_hold_count) {
    bank->max_hold_count = bank->hold_count;
  }
  bank->acquire_count++;
  return true;
}

bool cyclo_ct_snapshot_bank_acquire(cyclo_ct_snapshot_bank_t *bank, uint8_t *active_index)
{
  return bank_acquire(bank, active_index, false);
}

static bool snapshot_acquire_index(cyclo_ct_snapshot_bank_t *bank, uint8_t *index)
{
  return bank_acquire(bank, index, true);
}

static bool bank_release(cyclo_ct_snapshot_bank_t *bank, unsigned index)
{
  if (bank == NULL || bank->bank_count < 2u) {
    return false;
  }
  uint8_t *readers = &bank->anonymous_holds;
  if (bank->slots != NULL && index < bank->bank_count) {
    readers = &bank->slots[index].readers;
  }
  if (*readers == 0u) {
    bank->invalid_release_count++;
    return false;
  }

  (*readers)--;
  bank->hold_count--;
  bank->release_count++;
  return true;
}

bool cyclo_ct_snapshot_bank_release(cyclo_ct_snapshot_bank_t *bank)
{
  return bank_release(bank, UINT8_MAX);
}

static bool snapshot_release_index(cyclo_ct_snapshot_bank_t *bank, uint8_t index)
{
  if (index >= bank->bank_count) {
    return false;
  }
  return bank_release(bank, index);
}

void cyclo_ct_snapshot_bank_reset_stats(cyclo_ct_snapshot_bank_t *bank)
{
  if (bank == NULL) {
    return;
  }

  bank->max_hold_count = bank->hold_count;
  bank->publish_count = 0u;
  bank->acquire_count = 0u;
  bank->release_count = 0u;
  bank->publish_hold_skip_count = 0u;
  bank->invalid_release_count = 0u;
}

void cyclo_ct_publish_gate_init(cyclo_ct_publish_gate_t *gate)
{
  if (gate == NULL) {
    return;
  }

  memset(gate, 0, sizeof(*gate));
}

bool cyclo_ct_publish_gate_acquire(cyclo_ct_publish_gate_t *gate)
{
  if (gate == NULL) {
    return false;
  }

  if (gate->hold_count < UINT8_MAX) {
    gate->hold_count++;
  }
  if (gate->hold_count > gate->max_hold_count) {
    gate->max_hold_count = gate->hold_count;
  }
  gate->acquire_count++;
  return true;
}

bool cyclo_ct_publish_gate_release(cyclo_ct_publish_gate_t *gate)
{
  if (gate == NULL) {
    return false;
  }
  if (gate->hold_count == 0u) {
    gate->invalid_release_count++;
    return false;
  }

  gate->hold_count--;
  gate->release_count++;
  return true;
}

bool cyclo_ct_publish_gate_can_publish(const cyclo_ct_publish_gate_t *gate)
{
  return gate != NULL && gate->hold_count == 0u;
}

bool cyclo_ct_publish_gate_note_publish(cyclo_ct_publish_gate_t *gate)
{
  if (gate == NULL) {
    return false;
  }
  if (!cyclo_ct_publish_gate_can_publish(gate)) {
    gate->publish_hold_skip_count++;
    return false;
  }

  gate->publish_count++;
  return true;
}

void cyclo_ct_publish_gate_reset_stats(cyclo_ct_publish_gate_t *gate)
{
  if (gate == NULL) {
    return;
  }

  gate->max_hold_count = gate->hold_count;
  gate->publish_count = 0u;
  gate->acquire_count = 0u;
  gate->release_count = 0u;
  gate->publish_hold_skip_count = 0u;
  gate->invalid_release_count = 0u;
}

bool cyclo_ct_snapshot_acquire_direct_view(
    cyclo_ct_snapshot_bank_t *bank,
    cyclo_ct_snapshot_segment_provider_t provider,
    void *provider_user,
    uint16_t address,
    uint16_t length,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    cyclo_ct_snapshot_view_t *view)
{
  uint8_t active = 0u;
  uint8_t segment_count;
  const uint8_t *data = NULL;

  if (bank == NULL || provider == NULL || segments == NULL || view == NULL ||
      max_segments == 0u || length == 0u) {
    return false;
  }

  snapshot_view_clear(view);
  if (!snapshot_acquire_index(bank, &active)) {
    return false;
  }

  segment_count = provider(active, segments, max_segments, provider_user);
  if (segment_count > max_segments ||
      !single_segment_range_match(segments, segment_count, address, length, &data)) {
    (void)snapshot_release_index(bank, active);
    return false;
  }

  view->data = data;
  view->address = address;
  view->length = length;
  view->sequence = bank->publish_count;
  view->bank = active;
  return true;
}

bool cyclo_ct_snapshot_acquire_indirect_view(
    const dxl_control_table_t *ct,
    cyclo_ct_snapshot_bank_t *bank,
    cyclo_ct_snapshot_segment_provider_t provider,
    void *provider_user,
    uint16_t indirect_address,
    uint16_t length,
    cyclo_ct_snapshot_segment_t *segments,
    uint8_t max_segments,
    cyclo_ct_snapshot_view_t *view)
{
  uint16_t source_address;

  if (ct == NULL || view == NULL || length == 0u) {
    return false;
  }

  if (!dxl_ct_indirect_data_contiguous_source(ct,
                                              indirect_address,
                                              length,
                                              &source_address)) {
    snapshot_view_clear(view);
    return false;
  }

  return cyclo_ct_snapshot_acquire_direct_view(bank,
                                               provider,
                                               provider_user,
                                               source_address,
                                               length,
                                               segments,
                                               max_segments,
                                               view);
}

bool cyclo_ct_snapshot_release_view(cyclo_ct_snapshot_bank_t *bank,
                                    cyclo_ct_snapshot_view_t *view)
{
  if (bank == NULL || view == NULL || view->data == NULL || view->length == 0u) {
    return false;
  }

  if (!snapshot_release_index(bank, view->bank)) {
    return false;
  }

  snapshot_view_clear(view);
  return true;
}

bool cyclo_ct_snapshot_prepare_direct_banked_fast_read_view(
    const cyclo_ct_snapshot_fast_view_config_t *config,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source)
{
  uint8_t active_bank = 0u;
  uint8_t segment_count;
  bool prepared = false;

  fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE);
  fast_view_clear(view);

  if (!fast_view_config_valid(config) ||
      view == NULL ||
      length == 0u ||
      config->direct_scratch == NULL ||
      length > config->direct_scratch_size ||
      dxl_ct_range_overlaps_indirect_data(config->ct, address, length) ||
      !dxl_ct_can_read(config->ct, address, length) ||
      !snapshot_acquire_index(config->bank, &active_bank)) {
    return false;
  }

  segment_count = config->provider(active_bank,
                                   config->segments,
                                   config->max_segments,
                                   config->provider_user);
  if (segment_count <= config->max_segments &&
      cyclo_ct_snapshot_range_overlaps(config->segments, segment_count, address, length)) {
    prepared = cyclo_ct_snapshot_prepare_direct_fast_read_view(
        config->ct,
        config->segments,
        segment_count,
        address,
        length,
        force_unstuffed,
        config->direct_scratch,
        config->direct_scratch_size,
        view);
  }

  if (!prepared) {
    (void)snapshot_release_index(config->bank, active_bank);
    fast_view_clear(view);
    return false;
  }

  if (view_points_into_segments(config->segments, segment_count, view)) {
    view->flags |= DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX;
    snapshot_attach_bank(view, config->bank, active_bank);
    fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_STABLE);
  } else {
    (void)snapshot_release_index(config->bank, active_bank);
    fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_SCRATCH);
  }

  return true;
}

bool cyclo_ct_snapshot_prepare_indirect_banked_fast_read_view(
    const cyclo_ct_snapshot_fast_view_config_t *config,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source)
{
  cyclo_ct_snapshot_view_t snapshot_view;
  uint8_t active_bank = 0u;
  uint8_t segment_count;
  bool prepared = false;

  fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE);
  fast_view_clear(view);
  snapshot_view_clear(&snapshot_view);

  if (!fast_view_config_valid(config) ||
      view == NULL ||
      length == 0u ||
      config->indirect_scratch == NULL ||
      length > config->indirect_scratch_size ||
      !dxl_ct_range_overlaps_indirect_data(config->ct, address, length)) {
    return false;
  }

  if (cyclo_ct_snapshot_acquire_indirect_view(config->ct,
                                              config->bank,
                                              config->provider,
                                              config->provider_user,
                                              address,
                                              length,
                                              config->segments,
                                              config->max_segments,
                                              &snapshot_view)) {
    view->data = snapshot_view.data;
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX |
                  (force_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u);
    snapshot_attach_bank(view, config->bank, snapshot_view.bank);
    fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_STABLE);
    return true;
  }

  if (!snapshot_acquire_index(config->bank, &active_bank)) {
    return false;
  }

  segment_count = config->provider(active_bank,
                                   config->segments,
                                   config->max_segments,
                                   config->provider_user);
  if (segment_count <= config->max_segments) {
    if (force_unstuffed) {
      prepared = cyclo_ct_snapshot_prepare_indirect_unstuffed_fast_read_view(
          config->ct,
          config->segments,
          segment_count,
          address,
          length,
          config->indirect_scratch,
          config->indirect_scratch_size,
          view);
    } else {
      prepared = cyclo_ct_snapshot_prepare_indirect_fast_read_view(
          config->ct,
          config->segments,
          segment_count,
          address,
          length,
          config->indirect_scratch,
          config->indirect_scratch_size,
          view);
    }
  }

  (void)snapshot_release_index(config->bank, active_bank);
  if (!prepared) {
    fast_view_clear(view);
    return false;
  }

  fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_SCRATCH);
  return true;
}

bool cyclo_ct_snapshot_prepare_banked_fast_read_view(
    const cyclo_ct_snapshot_fast_view_config_t *config,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source)
{
  if (cyclo_ct_snapshot_prepare_direct_banked_fast_read_view(config,
                                                            address,
                                                            length,
                                                            force_unstuffed,
                                                            view,
                                                            source)) {
    return true;
  }

  return cyclo_ct_snapshot_prepare_indirect_banked_fast_read_view(config,
                                                                 address,
                                                                 length,
                                                                 force_unstuffed,
                                                                 view,
                                                                 source);
}

bool cyclo_ct_snapshot_prepare_direct_dxl_banked_fast_read_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source)
{
  cyclo_ct_snapshot_fast_view_config_t effective;
  cyclo_ct_snapshot_fast_view_source_t local_source =
      CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE;
  bool capture_enabled = dxl_capture_context_enabled(config, context);
  bool publish_gate_acquired = false;
  bool prepared;

  fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE);
  fast_view_clear(view);

  if (config == NULL) {
    return false;
  }
  if (config->base.ct == NULL ||
      length == 0u ||
      dxl_ct_range_overlaps_indirect_data(config->base.ct, address, length) ||
      !dxl_ct_can_read(config->base.ct, address, length)) {
    return false;
  }
  if (dxl_capture_prepare_direct_chunked_view(config,
                                             context,
                                             address,
                                             length,
                                             force_unstuffed,
                                             NULL, NULL,
                                             view,
                                             &local_source)) {
    fast_view_set_source(source, local_source);
    return true;
  }
  if (capture_enabled && config->capture_publish_gate != NULL) {
    if (!dxl_capture_acquire_publish_gate(config)) {
      return false;
    }
    publish_gate_acquired = true;
  }

  dxl_capture_effective_config(config, capture_enabled, &effective);
  prepared = cyclo_ct_snapshot_prepare_direct_banked_fast_read_view(&effective,
                                                                    address,
                                                                    length,
                                                                    force_unstuffed,
                                                                    view,
                                                                    &local_source);
  if (!prepared ||
      !dxl_capture_source_uses_capture_scratch(config, local_source)) {
    if (publish_gate_acquired) {
      cyclo_ct_snapshot_dxl_capture_release(config->capture_release_state);
      publish_gate_acquired = false;
    }
  }
  dxl_capture_mark_view(config,
                        capture_enabled,
                        local_source,
                        publish_gate_acquired,
                        view);
  fast_view_set_source(source, local_source);
  return prepared;
}

bool cyclo_ct_snapshot_prepare_indirect_dxl_banked_fast_read_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source)
{
  cyclo_ct_snapshot_fast_view_config_t effective;
  cyclo_ct_snapshot_fast_view_source_t local_source =
      CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE;
  bool capture_enabled = dxl_capture_context_enabled(config, context);
  bool publish_gate_acquired = false;
  bool prepared;

  fast_view_set_source(source, CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE);
  fast_view_clear(view);

  if (config == NULL) {
    return false;
  }
  if (config->base.ct == NULL ||
      !indirect_data_range_valid(config->base.ct, address, length)) {
    return false;
  }
  if (dxl_capture_prepare_indirect_chunked_view(config,
                                               context,
                                               address,
                                               length,
                                               force_unstuffed,
                                               view,
                                               &local_source)) {
    fast_view_set_source(source, local_source);
    return true;
  }
  if (capture_enabled && config->capture_publish_gate != NULL) {
    if (!dxl_capture_acquire_publish_gate(config)) {
      return false;
    }
    publish_gate_acquired = true;
  }

  dxl_capture_effective_config(config, capture_enabled, &effective);
  prepared = cyclo_ct_snapshot_prepare_indirect_banked_fast_read_view(&effective,
                                                                      address,
                                                                      length,
                                                                      force_unstuffed,
                                                                      view,
                                                                      &local_source);
  if (!prepared ||
      !dxl_capture_source_uses_capture_scratch(config, local_source)) {
    if (publish_gate_acquired) {
      cyclo_ct_snapshot_dxl_capture_release(config->capture_release_state);
      publish_gate_acquired = false;
    }
  }
  dxl_capture_mark_view(config,
                        capture_enabled,
                        local_source,
                        publish_gate_acquired,
                        view);
  fast_view_set_source(source, local_source);
  return prepared;
}

bool cyclo_ct_snapshot_prepare_dxl_banked_fast_read_view(
    const cyclo_ct_snapshot_dxl_fast_view_config_t *config,
    dxl_dispatch_context_t context,
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_fast_read_view_t *view,
    cyclo_ct_snapshot_fast_view_source_t *source)
{
  if (cyclo_ct_snapshot_prepare_direct_dxl_banked_fast_read_view(config,
                                                                 context,
                                                                 address,
                                                                 length,
                                                                 force_unstuffed,
                                                                 view,
                                                                 source)) {
    return true;
  }

  return cyclo_ct_snapshot_prepare_indirect_dxl_banked_fast_read_view(config,
                                                                      context,
                                                                      address,
                                                                      length,
                                                                      force_unstuffed,
                                                                      view,
                                                                      source);
}

bool cyclo_ct_snapshot_dxl_read_view_provider_cb(
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_dispatch_context_t context,
    dxl_fast_read_view_t *view,
    void *user_data)
{
  cyclo_ct_snapshot_dxl_read_view_provider_t *provider_context =
      (cyclo_ct_snapshot_dxl_read_view_provider_t *)user_data;
  cyclo_ct_snapshot_fast_view_source_t source =
      CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE;
  uint32_t start_cycles = 0u;
  uint32_t cycles = 0u;
  bool prepared;

  if (provider_context == NULL) {
    return false;
  }

  if (provider_context->cycle_now != NULL) {
    start_cycles = provider_context->cycle_now(provider_context->cycle_user);
  }
  prepared = cyclo_ct_snapshot_prepare_dxl_banked_fast_read_view(
      &provider_context->config,
      context,
      address,
      length,
      force_unstuffed,
      view,
      &source);
  if (provider_context->cycle_now != NULL && start_cycles != 0u) {
    cycles = provider_context->cycle_now(provider_context->cycle_user) -
             start_cycles;
  }
  if (provider_context->observer != NULL) {
    provider_context->observer(address,
                               length,
                               force_unstuffed,
                               context,
                               prepared,
                               source,
                               cycles,
                               provider_context->observer_user);
  }
  return prepared;
}
