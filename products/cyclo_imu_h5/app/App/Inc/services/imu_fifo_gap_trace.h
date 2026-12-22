/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IMU_FIFO_GAP_TRACE_H
#define IMU_FIFO_GAP_TRACE_H

#include "cyclo_service_event.h"
#include "icm42670p.h"

/* Single foreground writer. The caller owns the sensor, IRQ event and CT. */
void fifo_gap_trace_reset(void);
void fifo_gap_trace_update_ct(void (*diag_write32)(uint16_t, uint32_t));
void fifo_gap_trace_note_decode(icm42670p_t *sensor);
void fifo_gap_trace_note_count_start(icm42670p_t *sensor,
                                     const cyclo_service_event_t *event,
                                     uint8_t async_before);
void fifo_gap_trace_add_imu_poll(uint32_t cycles);
void fifo_gap_trace_add_imu_samples(uint32_t cycles, uint8_t samples);
void fifo_gap_trace_add_dxl_rt(uint32_t cycles);
void fifo_gap_trace_add_dxl_slow(uint32_t cycles);
void fifo_gap_trace_add_led(uint32_t cycles);

#endif
