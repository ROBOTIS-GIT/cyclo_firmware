/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_fifo_batch.h"

#include <string.h>

#include "test_cases.h"
#include "test_support.h"

static imu_fifo_batch_item_t batch_item(uint32_t sequence,
                                        uint32_t count,
                                        uint32_t index,
                                        uint32_t irq_timestamp_us,
                                        uint32_t dma_complete_timestamp_us)
{
    imu_fifo_batch_item_t item;

    item.sequence = sequence;
    item.declared_count = count;
    item.index = index;
    item.irq_timestamp_us = irq_timestamp_us;
    item.dma_complete_timestamp_us = dma_complete_timestamp_us;
    item.irq_timestamp_valid = true;
    item.dma_complete_timestamp_valid = true;
    return item;
}

static void test_init_and_result_contract(void)
{
    imu_fifo_batch_tracker_t tracker;

    (void)memset(&tracker, 0xa5, sizeof(tracker));
    TEST_CHECK(!imu_fifo_batch_tracker_init(NULL, 1u));
    TEST_CHECK(!imu_fifo_batch_tracker_init(&tracker, 0u));
    TEST_CHECK(!tracker.initialized);
    TEST_CHECK(tracker.state == IMU_FIFO_BATCH_STATE_UNINITIALIZED);
    TEST_CHECK(!imu_fifo_batch_tracker_init(
        &tracker, IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT + 1u));
    TEST_CHECK(!tracker.initialized);
    TEST_CHECK(imu_fifo_batch_tracker_init(
        &tracker, IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT));
    TEST_CHECK(tracker.initialized);
    TEST_CHECK(tracker.state == IMU_FIFO_BATCH_STATE_READY);
    TEST_CHECK(tracker.latched_fault == IMU_FIFO_BATCH_NONE);

    TEST_CHECK(!imu_fifo_batch_result_is_accepted(IMU_FIFO_BATCH_NONE));
    TEST_CHECK(imu_fifo_batch_result_is_accepted(IMU_FIFO_BATCH_NEW));
    TEST_CHECK(imu_fifo_batch_result_is_accepted(IMU_FIFO_BATCH_CONTINUE));
    TEST_CHECK(imu_fifo_batch_result_is_accepted(IMU_FIFO_BATCH_END));
    TEST_CHECK(!imu_fifo_batch_result_is_accepted(
        IMU_FIFO_BATCH_DUPLICATE));
    TEST_CHECK(!imu_fifo_batch_result_is_accepted(
        IMU_FIFO_BATCH_INDEX_ERROR));
    TEST_CHECK(!imu_fifo_batch_result_is_accepted(
        IMU_FIFO_BATCH_FAULTED));

    imu_fifo_batch_tracker_reset(NULL);
    (void)memset(&tracker, 0, sizeof(tracker));
    imu_fifo_batch_tracker_reset(&tracker);
    TEST_CHECK(!imu_fifo_batch_tracker_resync(NULL, 0u));
    TEST_CHECK(!imu_fifo_batch_tracker_resync(&tracker, 0u));
    TEST_CHECK(imu_fifo_batch_tracker_push(NULL, NULL) ==
               IMU_FIFO_BATCH_INVALID_ARGUMENT);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, NULL) ==
               IMU_FIFO_BATCH_INVALID_ARGUMENT);
}

static void test_all_counts_and_sequence_wrap(void)
{
    imu_fifo_batch_tracker_t tracker;
    imu_fifo_batch_item_t item;
    uint32_t batch;
    uint32_t index;
    uint32_t total_samples = 0u;
    const uint32_t first_sequence = UINT32_MAX - 63u;

    TEST_CHECK(imu_fifo_batch_tracker_init(
        &tracker, IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT));
    for (batch = 0u; batch < 128u; ++batch) {
        const uint32_t count =
            (batch % IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT) + 1u;
        const uint32_t sequence = first_sequence + batch;
        const uint32_t irq = UINT32_C(0xffff0000) + (batch * 100u);
        const uint32_t dma = irq + 25u;

        for (index = 0u; index < count; ++index) {
            imu_fifo_batch_result_t expected;
            imu_fifo_batch_result_t actual;

            if (count == 1u) {
                expected = IMU_FIFO_BATCH_END;
            } else if (index == 0u) {
                expected = IMU_FIFO_BATCH_NEW;
            } else if (index == (count - 1u)) {
                expected = IMU_FIFO_BATCH_END;
            } else {
                expected = IMU_FIFO_BATCH_CONTINUE;
            }

            item = batch_item(sequence, count, index, irq, dma);
            actual = imu_fifo_batch_tracker_push(&tracker, &item);
            TEST_CHECK(actual == expected);
            TEST_CHECK(imu_fifo_batch_result_is_accepted(actual));
            total_samples += 1u;
        }

        TEST_CHECK(tracker.state == IMU_FIFO_BATCH_STATE_READY);
        TEST_CHECK(tracker.sequence == sequence);
        TEST_CHECK(tracker.declared_count == count);
        TEST_CHECK(tracker.next_index == count);
        TEST_CHECK(tracker.expected_sequence == (sequence + 1u));
        TEST_CHECK(tracker.expected_sequence_valid);
    }

    TEST_CHECK(tracker.accepted_sample_count == total_samples);
    TEST_CHECK(tracker.completed_batch_count == 128u);
    TEST_CHECK(tracker.rejected_sample_count == 0u);
    TEST_CHECK(tracker.latched_fault == IMU_FIFO_BATCH_NONE);
}

static void test_count_and_index_rejections(void)
{
    imu_fifo_batch_tracker_t tracker;
    imu_fifo_batch_item_t item;

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 4u));
    item = batch_item(10u, 0u, 0u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_COUNT_ERROR);
    TEST_CHECK(tracker.latched_fault == IMU_FIFO_BATCH_COUNT_ERROR);

    imu_fifo_batch_tracker_reset(&tracker);
    item = batch_item(10u, 5u, 0u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_COUNT_ERROR);

    imu_fifo_batch_tracker_reset(&tracker);
    item = batch_item(10u, 2u, 1u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_INDEX_ERROR);

    imu_fifo_batch_tracker_reset(&tracker);
    item = batch_item(10u, 2u, 2u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_INDEX_ERROR);

    imu_fifo_batch_tracker_reset(&tracker);
    item = batch_item(10u, 4u, 0u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    item = batch_item(10u, 3u, 1u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_COUNT_CHANGED);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 11u));
    item = batch_item(11u, 4u, 0u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    item.index = 2u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_INDEX_ERROR);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 12u));
    item = batch_item(12u, 4u, 0u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    item.index = 4u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_INDEX_ERROR);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 13u));
    item = batch_item(13u, 4u, 0u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_DUPLICATE);
}

static void test_sequence_continuity_and_wrap(void)
{
    imu_fifo_batch_tracker_t tracker;
    imu_fifo_batch_item_t item;

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 4u));
    item = batch_item(UINT32_MAX, 1u, 0u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);
    item = batch_item(0u, 1u, 0u, 120u, 130u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);
    TEST_CHECK(tracker.expected_sequence == 1u);

    /* Replaying the most recently completed sequence is a duplicate. */
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_DUPLICATE);
    TEST_CHECK(tracker.state == IMU_FIFO_BATCH_STATE_FAULTED);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, UINT32_MAX));
    item = batch_item(UINT32_MAX, 2u, 0u, 200u, 210u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    item.sequence = 0u;
    item.index = 1u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_SEQUENCE_GAP);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 50u));
    item = batch_item(51u, 1u, 0u, 200u, 210u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_SEQUENCE_GAP);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 0u));
    item = batch_item(UINT32_MAX, 1u, 0u, 200u, 210u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_DUPLICATE);

    /* A verified cold producer reset intentionally permits a new origin. */
    imu_fifo_batch_tracker_reset(&tracker);
    item = batch_item(UINT32_C(0x80000000), 1u, 0u, 200u, 210u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);
}

static void test_timestamp_modular_order(void)
{
    imu_fifo_batch_tracker_t tracker;
    imu_fifo_batch_item_t item;

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 2u));

    item = batch_item(1u, 1u, 0u,
                      UINT32_C(0xfffffff0), UINT32_C(0x00000010));
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);

    item = batch_item(2u, 1u, 0u, 1u, UINT32_C(0x80000000));
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);

    /* Exactly half range is ambiguous. */
    item = batch_item(3u, 1u, 0u, 1u, UINT32_C(0x80000001));
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_TIME_ORDER_ERROR);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 3u));
    item.dma_complete_timestamp_us = UINT32_C(0x80000002);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_TIME_ORDER_ERROR);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 3u));
    item.irq_timestamp_us = 100u;
    item.dma_complete_timestamp_us = 90u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_TIME_ORDER_ERROR);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 3u));
    item.irq_timestamp_us = 100u;
    item.dma_complete_timestamp_us = 100u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);

    /* Missing provenance is explicit; the diagnostic value is unrestricted. */
    item = batch_item(4u, 1u, 0u, 0u, UINT32_MAX);
    item.irq_timestamp_valid = false;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);
    item = batch_item(5u, 1u, 0u, UINT32_MAX, 0u);
    item.dma_complete_timestamp_valid = false;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);

    /* Zero itself is a valid timestamp after the 32-bit counter wraps. */
    item = batch_item(6u, 1u, 0u, 0u, 10u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);
}

static void test_timestamp_must_be_shared(void)
{
    imu_fifo_batch_tracker_t tracker;
    imu_fifo_batch_item_t item;

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 4u));
    item = batch_item(1u, 3u, 0u, 100u, 120u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    item.index = 1u;
    item.irq_timestamp_us = 101u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_TIME_ORDER_ERROR);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 2u));
    item = batch_item(2u, 3u, 0u, 100u, 120u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    item.index = 1u;
    item.dma_complete_timestamp_us = 121u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_TIME_ORDER_ERROR);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 3u));
    item = batch_item(3u, 3u, 0u, 100u, 120u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    item.index = 1u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_CONTINUE);
    item.index = 2u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);
}

static void test_fault_latch_reset_and_resync(void)
{
    imu_fifo_batch_tracker_t tracker;
    imu_fifo_batch_item_t item;
    uint32_t rejected;

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 4u));
    item = batch_item(10u, 3u, 0u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    item.index = 2u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_INDEX_ERROR);
    TEST_CHECK(tracker.state == IMU_FIFO_BATCH_STATE_FAULTED);
    TEST_CHECK(tracker.latched_fault == IMU_FIFO_BATCH_INDEX_ERROR);
    TEST_CHECK(tracker.sequence == 10u);
    TEST_CHECK(tracker.declared_count == 3u);
    TEST_CHECK(tracker.next_index == 1u);
    TEST_CHECK(tracker.irq_timestamp_us == 100u);
    TEST_CHECK(tracker.dma_complete_timestamp_us == 110u);
    rejected = tracker.rejected_sample_count;

    item.index = 1u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_FAULTED);
    TEST_CHECK(tracker.latched_fault == IMU_FIFO_BATCH_INDEX_ERROR);
    TEST_CHECK(tracker.rejected_sample_count == rejected);
    TEST_CHECK(tracker.next_index == 1u);

    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 11u));
    TEST_CHECK(tracker.state == IMU_FIFO_BATCH_STATE_READY);
    TEST_CHECK(tracker.latched_fault == IMU_FIFO_BATCH_NONE);
    TEST_CHECK(tracker.expected_sequence_valid);
    TEST_CHECK(tracker.expected_sequence == 11u);
    item = batch_item(11u, 1u, 0u, 200u, 210u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);

    item = batch_item(12u, 2u, 0u, 220u, 230u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    imu_fifo_batch_tracker_reset(&tracker);
    TEST_CHECK(tracker.state == IMU_FIFO_BATCH_STATE_READY);
    TEST_CHECK(!tracker.expected_sequence_valid);
    TEST_CHECK(tracker.sequence == 0u);
    item = batch_item(900u, 1u, 0u, 300u, 310u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);
}

static void test_invalid_state_and_saturating_counters(void)
{
    imu_fifo_batch_tracker_t tracker;
    imu_fifo_batch_item_t item = batch_item(1u, 1u, 0u, 10u, 20u);

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 1u));
    tracker.accepted_sample_count = UINT32_MAX;
    tracker.completed_batch_count = UINT32_MAX;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_END);
    TEST_CHECK(tracker.accepted_sample_count == UINT32_MAX);
    TEST_CHECK(tracker.completed_batch_count == UINT32_MAX);

    tracker.reset_count = UINT32_MAX;
    imu_fifo_batch_tracker_reset(&tracker);
    TEST_CHECK(tracker.reset_count == UINT32_MAX);
    tracker.resync_count = UINT32_MAX;
    TEST_CHECK(imu_fifo_batch_tracker_resync(&tracker, 2u));
    TEST_CHECK(tracker.resync_count == UINT32_MAX);

    tracker.rejected_sample_count = UINT32_MAX;
    item.sequence = 3u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_SEQUENCE_GAP);
    TEST_CHECK(tracker.rejected_sample_count == UINT32_MAX);

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 1u));
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, NULL) ==
               IMU_FIFO_BATCH_INVALID_ARGUMENT);
    TEST_CHECK(tracker.latched_fault == IMU_FIFO_BATCH_INVALID_ARGUMENT);

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 1u));
    tracker.state = (imu_fifo_batch_state_t)99;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_INVALID_ARGUMENT);

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 1u));
    tracker.maximum_sample_count = 0u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_INVALID_ARGUMENT);

    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 1u));
    tracker.maximum_sample_count =
        IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT + 1u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_INVALID_ARGUMENT);

    /*
     * A stored timestamp pair can become invalid only through state-memory
     * corruption because the first item is validated.  The ACTIVE path must
     * still detect that corruption before accepting another item.
     */
    TEST_CHECK(imu_fifo_batch_tracker_init(&tracker, 2u));
    item = batch_item(20u, 2u, 0u, 100u, 110u);
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_NEW);
    tracker.dma_complete_timestamp_us = 90u;
    item.index = 1u;
    item.dma_complete_timestamp_us = 90u;
    TEST_CHECK(imu_fifo_batch_tracker_push(&tracker, &item) ==
               IMU_FIFO_BATCH_TIME_ORDER_ERROR);
}

void test_fifo_batch(void)
{
    test_init_and_result_contract();
    test_all_counts_and_sequence_wrap();
    test_count_and_index_rejections();
    test_sequence_continuity_and_wrap();
    test_timestamp_modular_order();
    test_timestamp_must_be_shared();
    test_fault_latch_reset_and_resync();
    test_invalid_state_and_saturating_counters();
}
