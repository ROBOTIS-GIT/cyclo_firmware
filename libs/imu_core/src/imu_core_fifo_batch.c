/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_fifo_batch.h"

#include <stddef.h>
#include <string.h>

#define IMU_FIFO_BATCH_HALF_RANGE UINT32_C(0x80000000)

static uint32_t saturating_increment(uint32_t value)
{
    return (value == UINT32_MAX) ? value : value + 1u;
}

static void clear_lifecycle(imu_fifo_batch_tracker_t *tracker)
{
    tracker->sequence = 0u;
    tracker->declared_count = 0u;
    tracker->next_index = 0u;
    tracker->irq_timestamp_us = 0u;
    tracker->dma_complete_timestamp_us = 0u;
    tracker->irq_timestamp_valid = false;
    tracker->dma_complete_timestamp_valid = false;
    tracker->expected_sequence = 0u;
    tracker->latched_fault = IMU_FIFO_BATCH_NONE;
    tracker->state = IMU_FIFO_BATCH_STATE_READY;
    tracker->expected_sequence_valid = false;
}

static imu_fifo_batch_result_t latch_fault(
    imu_fifo_batch_tracker_t *tracker,
    imu_fifo_batch_result_t fault)
{
    tracker->latched_fault = fault;
    tracker->state = IMU_FIFO_BATCH_STATE_FAULTED;
    tracker->rejected_sample_count =
        saturating_increment(tracker->rejected_sample_count);
    return fault;
}

static bool timestamp_order_valid(const imu_fifo_batch_item_t *item)
{
    uint32_t irq_to_dma;

    if (!item->irq_timestamp_valid ||
        !item->dma_complete_timestamp_valid) {
        return true;
    }

    irq_to_dma =
        item->dma_complete_timestamp_us - item->irq_timestamp_us;
    return irq_to_dma < IMU_FIFO_BATCH_HALF_RANGE;
}

static imu_fifo_batch_result_t accept_first_item(
    imu_fifo_batch_tracker_t *tracker,
    const imu_fifo_batch_item_t *item)
{
    tracker->sequence = item->sequence;
    tracker->declared_count = item->declared_count;
    tracker->next_index = 1u;
    tracker->irq_timestamp_us = item->irq_timestamp_us;
    tracker->dma_complete_timestamp_us =
        item->dma_complete_timestamp_us;
    tracker->irq_timestamp_valid = item->irq_timestamp_valid;
    tracker->dma_complete_timestamp_valid =
        item->dma_complete_timestamp_valid;
    tracker->accepted_sample_count =
        saturating_increment(tracker->accepted_sample_count);

    if (item->declared_count == 1u) {
        tracker->completed_batch_count =
            saturating_increment(tracker->completed_batch_count);
        tracker->expected_sequence = item->sequence + 1u;
        tracker->expected_sequence_valid = true;
        tracker->state = IMU_FIFO_BATCH_STATE_READY;
        return IMU_FIFO_BATCH_END;
    }

    tracker->state = IMU_FIFO_BATCH_STATE_ACTIVE;
    return IMU_FIFO_BATCH_NEW;
}

bool imu_fifo_batch_tracker_init(imu_fifo_batch_tracker_t *tracker,
                                 uint32_t maximum_sample_count)
{
    if (tracker == NULL) {
        return false;
    }

    (void)memset(tracker, 0, sizeof(*tracker));
    if ((maximum_sample_count == 0u) ||
        (maximum_sample_count > IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT)) {
        return false;
    }

    tracker->maximum_sample_count = maximum_sample_count;
    tracker->initialized = true;
    tracker->state = IMU_FIFO_BATCH_STATE_READY;
    return true;
}

void imu_fifo_batch_tracker_reset(imu_fifo_batch_tracker_t *tracker)
{
    if ((tracker == NULL) || !tracker->initialized) {
        return;
    }

    clear_lifecycle(tracker);
    tracker->reset_count = saturating_increment(tracker->reset_count);
}

bool imu_fifo_batch_tracker_resync(imu_fifo_batch_tracker_t *tracker,
                                   uint32_t next_sequence)
{
    if ((tracker == NULL) || !tracker->initialized) {
        return false;
    }

    clear_lifecycle(tracker);
    tracker->expected_sequence = next_sequence;
    tracker->expected_sequence_valid = true;
    tracker->resync_count = saturating_increment(tracker->resync_count);
    return true;
}

imu_fifo_batch_result_t imu_fifo_batch_tracker_push(
    imu_fifo_batch_tracker_t *tracker,
    const imu_fifo_batch_item_t *item)
{
    if ((tracker == NULL) || !tracker->initialized) {
        return IMU_FIFO_BATCH_INVALID_ARGUMENT;
    }

    if (tracker->state == IMU_FIFO_BATCH_STATE_FAULTED) {
        return IMU_FIFO_BATCH_FAULTED;
    }

    if (item == NULL) {
        return latch_fault(tracker, IMU_FIFO_BATCH_INVALID_ARGUMENT);
    }

    if ((tracker->maximum_sample_count == 0u) ||
        (tracker->maximum_sample_count >
         IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT) ||
        ((tracker->state != IMU_FIFO_BATCH_STATE_READY) &&
         (tracker->state != IMU_FIFO_BATCH_STATE_ACTIVE))) {
        return latch_fault(tracker, IMU_FIFO_BATCH_INVALID_ARGUMENT);
    }

    if ((item->declared_count == 0u) ||
        (item->declared_count > tracker->maximum_sample_count)) {
        return latch_fault(tracker, IMU_FIFO_BATCH_COUNT_ERROR);
    }

    if (tracker->state == IMU_FIFO_BATCH_STATE_ACTIVE) {
        if (item->sequence != tracker->sequence) {
            return latch_fault(tracker, IMU_FIFO_BATCH_SEQUENCE_GAP);
        }
        if (item->declared_count != tracker->declared_count) {
            return latch_fault(tracker, IMU_FIFO_BATCH_COUNT_CHANGED);
        }
        if (!timestamp_order_valid(item) ||
            (item->irq_timestamp_valid !=
             tracker->irq_timestamp_valid) ||
            (item->dma_complete_timestamp_valid !=
             tracker->dma_complete_timestamp_valid) ||
            (item->irq_timestamp_us != tracker->irq_timestamp_us) ||
            (item->dma_complete_timestamp_us !=
             tracker->dma_complete_timestamp_us)) {
            return latch_fault(tracker, IMU_FIFO_BATCH_TIME_ORDER_ERROR);
        }
        if (item->index >= item->declared_count) {
            return latch_fault(tracker, IMU_FIFO_BATCH_INDEX_ERROR);
        }
        if (item->index < tracker->next_index) {
            return latch_fault(tracker, IMU_FIFO_BATCH_DUPLICATE);
        }
        if (item->index > tracker->next_index) {
            return latch_fault(tracker, IMU_FIFO_BATCH_INDEX_ERROR);
        }

        tracker->next_index += 1u;
        tracker->accepted_sample_count =
            saturating_increment(tracker->accepted_sample_count);
        if (tracker->next_index == tracker->declared_count) {
            tracker->completed_batch_count =
                saturating_increment(tracker->completed_batch_count);
            tracker->expected_sequence = tracker->sequence + 1u;
            tracker->expected_sequence_valid = true;
            tracker->state = IMU_FIFO_BATCH_STATE_READY;
            return IMU_FIFO_BATCH_END;
        }
        return IMU_FIFO_BATCH_CONTINUE;
    }

    if (tracker->expected_sequence_valid &&
        (item->sequence != tracker->expected_sequence)) {
        if (item->sequence == (tracker->expected_sequence - 1u)) {
            return latch_fault(tracker, IMU_FIFO_BATCH_DUPLICATE);
        }
        return latch_fault(tracker, IMU_FIFO_BATCH_SEQUENCE_GAP);
    }

    if ((item->index >= item->declared_count) || (item->index != 0u)) {
        return latch_fault(tracker, IMU_FIFO_BATCH_INDEX_ERROR);
    }
    if (!timestamp_order_valid(item)) {
        return latch_fault(tracker, IMU_FIFO_BATCH_TIME_ORDER_ERROR);
    }

    return accept_first_item(tracker, item);
}

bool imu_fifo_batch_result_is_accepted(imu_fifo_batch_result_t result)
{
    return (result == IMU_FIFO_BATCH_NEW) ||
           (result == IMU_FIFO_BATCH_CONTINUE) ||
           (result == IMU_FIFO_BATCH_END);
}
