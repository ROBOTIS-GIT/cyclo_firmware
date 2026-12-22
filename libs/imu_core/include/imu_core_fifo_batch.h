/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Strict, allocation-free FIFO batch lifecycle validation.
 */

#ifndef IMU_CORE_FIFO_BATCH_H
#define IMU_CORE_FIFO_BATCH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The ICM-42688 frontend drains at most 32 FIFO samples per transaction.
 * Keeping a hard upper bound prevents corrupt metadata from creating an
 * unbounded batch lifecycle.
 */
#define IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT UINT32_C(32)

/*
 * Values are explicit because callers map rejected results to persistent
 * health/fault telemetry.  NONE is stored before any fault; NEW, CONTINUE,
 * and END are the only accepted push results.
 */
typedef enum {
    IMU_FIFO_BATCH_NONE = 0,
    IMU_FIFO_BATCH_NEW = 1,
    IMU_FIFO_BATCH_CONTINUE = 2,
    IMU_FIFO_BATCH_END = 3,

    IMU_FIFO_BATCH_DUPLICATE = 16,
    IMU_FIFO_BATCH_INDEX_ERROR = 17,
    IMU_FIFO_BATCH_COUNT_CHANGED = 18,
    IMU_FIFO_BATCH_SEQUENCE_GAP = 19,
    IMU_FIFO_BATCH_TIME_ORDER_ERROR = 20,
    IMU_FIFO_BATCH_COUNT_ERROR = 21,
    IMU_FIFO_BATCH_INVALID_ARGUMENT = 22,
    IMU_FIFO_BATCH_FAULTED = 23
} imu_fifo_batch_result_t;

typedef enum {
    IMU_FIFO_BATCH_STATE_UNINITIALIZED = 0,
    IMU_FIFO_BATCH_STATE_READY,
    IMU_FIFO_BATCH_STATE_ACTIVE,
    IMU_FIFO_BATCH_STATE_FAULTED
} imu_fifo_batch_state_t;

typedef struct {
    uint32_t sequence;
    uint32_t declared_count;
    uint32_t index;
    uint32_t irq_timestamp_us;
    uint32_t dma_complete_timestamp_us;
    bool irq_timestamp_valid;
    bool dma_complete_timestamp_valid;
} imu_fifo_batch_item_t;

typedef struct {
    uint32_t maximum_sample_count;

    /* Active batch, or the most recently completed batch while READY. */
    uint32_t sequence;
    uint32_t declared_count;
    uint32_t next_index;
    uint32_t irq_timestamp_us;
    uint32_t dma_complete_timestamp_us;
    bool irq_timestamp_valid;
    bool dma_complete_timestamp_valid;

    /* Exact next sequence required after completion or explicit resync. */
    uint32_t expected_sequence;

    /* Lifetime diagnostics; every counter saturates at UINT32_MAX. */
    uint32_t accepted_sample_count;
    uint32_t completed_batch_count;
    uint32_t rejected_sample_count;
    uint32_t reset_count;
    uint32_t resync_count;

    /*
     * The first rejected result is retained until reset/resync.  Calls made
     * while faulted return FAULTED without replacing this evidence.
     */
    imu_fifo_batch_result_t latched_fault;
    imu_fifo_batch_state_t state;
    bool expected_sequence_valid;
    bool initialized;
} imu_fifo_batch_tracker_t;

/*
 * maximum_sample_count must be in [1, HARD_MAX].  A declared count of zero is
 * never interpreted as "unknown" or "single"; callers must provide 1.
 */
bool imu_fifo_batch_tracker_init(imu_fifo_batch_tracker_t *tracker,
                                 uint32_t maximum_sample_count);

/*
 * Cold reset preserves configuration and lifetime counters, cancels any
 * partial batch, clears the fault, and deliberately removes sequence history.
 * Therefore the next index-zero batch may use any sequence.  Production code
 * should use this only after a verified producer reset and must independently
 * invalidate prior output / advance its reset generation.
 */
void imu_fifo_batch_tracker_reset(imu_fifo_batch_tracker_t *tracker);

/*
 * Resync preserves configuration/counters, cancels any partial batch, clears
 * the fault, and requires the next index-zero batch to have next_sequence.
 * This is the fail-closed recovery operation when stream continuity is known.
 */
bool imu_fifo_batch_tracker_resync(imu_fifo_batch_tracker_t *tracker,
                                   uint32_t next_sequence);

/*
 * Push one decoded FIFO item.
 *
 * - Batch sequences must be consecutive modulo 2^32.
 * - Indices are zero-based, consecutive, and strictly less than count.
 * - Count and both timestamps must be identical for every item in a batch.
 * - When IRQ and DMA timestamps are both nonzero, DMA must be at or after IRQ
 *   in uint32 modular half-range order.  A distance of exactly 2^31 is
 *   ambiguous and rejected; short wraparound intervals are accepted.
 *   Zero is the existing transport sentinel for an unavailable timestamp.
 * - This tracker validates pair order and within-batch identity only.
 *   Inter-batch timestamp continuity belongs to the tick unwrapper, which can
 *   apply profile-specific maximum-gap limits.
 *
 * A singleton batch returns END.  For a longer batch, index zero returns NEW,
 * interior items return CONTINUE, and its final item returns END.  Every
 * rejected result latches FAULTED; an explicit reset/resync is then required.
 */
imu_fifo_batch_result_t imu_fifo_batch_tracker_push(
    imu_fifo_batch_tracker_t *tracker,
    const imu_fifo_batch_item_t *item);

bool imu_fifo_batch_result_is_accepted(imu_fifo_batch_result_t result);

#ifdef __cplusplus
}
#endif

#endif
