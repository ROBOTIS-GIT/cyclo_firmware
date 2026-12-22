#ifndef IMU_SERVICE_POLICY_H
#define IMU_SERVICE_POLICY_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_health.h"

typedef enum {
  IMU_SERVICE_ACTION_NONE = 0,
  IMU_SERVICE_ACTION_POLL_DRIVER,
  IMU_SERVICE_ACTION_PROCESS_SAMPLES,
} imu_service_action_t;

typedef struct {
  uint32_t cycle;
  bool cycle_valid;
} imu_service_event_anchor_t;

typedef enum {
  IMU_SERVICE_ACQUISITION_PRE_RUNNING = 0,
  IMU_SERVICE_ACQUISITION_WAIT_FIRST_TIMESTAMPED_IRQ,
  IMU_SERVICE_ACQUISITION_ACTIVE,
} imu_service_acquisition_state_t;

typedef enum {
  IMU_SERVICE_ACQUISITION_NONE = 0,
  IMU_SERVICE_ACQUISITION_DRIVER_PROGRESS,
  IMU_SERVICE_ACQUISITION_IRQ,
  IMU_SERVICE_ACQUISITION_FALLBACK,
} imu_service_acquisition_decision_t;

typedef struct {
  uint32_t reset_generation;
  uint32_t running_enter_cycle;
  imu_service_acquisition_state_t state;
  bool initialized;
} imu_service_acquisition_epoch_t;

typedef enum {
  IMU_SERVICE_SAMPLE_FRESHNESS_INVALID = 0,
  IMU_SERVICE_SAMPLE_FRESHNESS_FRESH,
  IMU_SERVICE_SAMPLE_FRESHNESS_EXPIRED,
} imu_service_sample_freshness_t;

typedef bool (*imu_service_work_fn)(void *user);
typedef void (*imu_service_housekeeping_fn)(void *user);

typedef uint32_t imu_service_driver_fault_policy_t;

#define IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL \
  (UINT32_C(1) << 0)
#define IMU_SERVICE_DRIVER_FAULT_STARTUP_CONFIGURATION \
  (UINT32_C(1) << 1)
#define IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION \
  (UINT32_C(1) << 2)
#define IMU_SERVICE_DRIVER_FAULT_RECOVERY_EXHAUSTED \
  (UINT32_C(1) << 3)

typedef struct {
  bool accepted_sample_seen;
  bool identity_error;
  bool self_test_failed;
  bool configuration_error;
  bool driver_error;
  uint32_t recovery_attempt_count;
  uint32_t maximum_recovery_attempts;
} imu_service_driver_fault_observation_t;

/*
 * Select one bounded unit of IMU foreground work. A completed DMA is reaped
 * first. An idle driver may then start an acquisition admitted by the caller.
 * While DMA is still in flight, an immutable staged sample may use otherwise
 * idle CPU time; driver polling remains foreground-only.
 */
imu_service_action_t imu_service_select_action(bool event_pending,
                                               bool acquisition_allowed,
                                               bool driver_pending,
                                               bool driver_ready,
                                               bool sample_pending);

/*
 * Execute exactly one bounded action selected from a single state snapshot.
 * Polling and sample processing are mutually exclusive in one invocation.
 * Newly decoded samples remain visible to the next scheduler visit.
 */
bool imu_service_execute_one(bool event_pending,
                             bool acquisition_allowed,
                             bool driver_pending,
                             bool driver_ready,
                             bool sample_pending,
                             imu_service_work_fn poll_driver,
                             imu_service_work_fn process_sample,
                             void *user);

/*
 * Keep the primary acquisition interrupt authoritative when both interrupt
 * sources are pending. The exception interrupt may anchor a transaction only
 * when it is the sole trigger. Timestamp validity is never inferred.
 */
imu_service_event_anchor_t imu_service_select_event_anchor(
    bool primary_pending,
    uint32_t primary_cycle,
    bool primary_cycle_valid,
    bool exception_pending,
    uint32_t exception_cycle,
    bool exception_cycle_valid);

/*
 * Keep driver startup/recovery polling separate from acquisition triggering.
 * On each transition into RUNNING, wait one bounded watchdog interval for the
 * first timestamped hardware interrupt. A real pending IRQ always wins at the
 * deadline. If no IRQ arrives, the caller is instructed to perform the normal
 * invalid-provenance fallback, preserving genuine fault latching.
 */
void imu_service_acquisition_epoch_init(
    imu_service_acquisition_epoch_t *epoch,
    uint32_t reset_generation);
void imu_service_acquisition_epoch_observe_driver(
    imu_service_acquisition_epoch_t *epoch,
    bool driver_running,
    uint32_t reset_generation,
    uint32_t now_cycle);
imu_service_acquisition_decision_t
imu_service_acquisition_epoch_decide(
    imu_service_acquisition_epoch_t *epoch,
    bool driver_running,
    uint32_t reset_generation,
    bool irq_pending,
    bool irq_timestamp_valid,
    bool watchdog_due,
    uint32_t now_cycle,
    uint32_t cycles_per_us,
    uint32_t watchdog_timeout_us);

/*
 * Background DXL dispatch may execute a previously accepted write, including
 * calibration/configuration callbacks. Keep it completely outside a private
 * sample transaction so the transaction cannot later overwrite that mutation
 * with its older candidate copy. Realtime snapshot reads are a separate path.
 */
bool imu_service_dxl_background_allowed(
    bool sample_transaction_active);

/*
 * Admit a new FIFO transaction only after every previously decoded sample has
 * left the driver queue. This bounds sample age instead of merely preventing
 * overflow. Invalid queue metadata fails closed.
 *
 * The estimator may still own one by-value sample outside this queue, allowing
 * SPI/DMA acquisition to overlap its bounded stages without accumulating an
 * additional decoded backlog.
 */
bool imu_service_decoded_queue_empty(
    uint8_t pending_count,
    uint8_t pending_index);

/*
 * Prove that a decoded sample can still meet the control-loop freshness
 * contract. A proven sensor-edge timestamp anchors the newest packet in a
 * batch; older packets include their remaining sample periods in the age
 * estimate.
 *
 * Unsigned subtraction handles one MCU-timer wrap. Metadata and timestamps
 * that cannot be proven to be within the wrap-safe half range fail closed as
 * INVALID. A sample exactly on the deadline is already expired.
 */
imu_service_sample_freshness_t
imu_service_classify_sample_freshness(
    uint32_t now_us,
    uint32_t irq_timestamp_us,
    bool batch_end_anchor_valid,
    uint8_t fifo_batch_index,
    uint8_t fifo_batch_count,
    uint32_t sample_period_us,
    uint32_t maximum_age_us,
    uint32_t *estimated_age_us);

typedef enum {
  IMU_SERVICE_FIFO_PROCESS = 0,
  IMU_SERVICE_FIFO_DISCARD_REMAINDER,
  IMU_SERVICE_FIFO_RESYNC_AT_START
} imu_service_fifo_gap_action_t;

/* An application-rejected sample breaks FIFO continuity even if the driver
 * lost no bytes. Discard that batch's remainder, then explicitly mark the next
 * well-formed batch start as a gap. The pipeline still validates timestamps
 * and latches the fault; this never resets the sensor or revives FAILED health. */
imu_service_fifo_gap_action_t imu_service_fifo_gap_action(
    bool known_gap_pending,
    uint8_t batch_index,
    uint8_t batch_count);

/*
 * Execute the production slow tail without exposing a raw-RX callback.
 *
 * New UART bytes may arrive after the shared scheduler's final pending-work
 * probe. They must remain buffered for scheduler_process_dxl_realtime() on a
 * later turn; the slow tail may only advance an already-committed control
 * transaction and update diagnostics. Keeping raw admission absent from this
 * API makes that TOCTOU boundary structural rather than dependent on another
 * racy "RX pending" check.
 */
bool imu_service_execute_production_slow(
    bool committed_control_slot_granted,
    imu_service_work_fn process_committed_control,
    imu_service_housekeeping_fn update_housekeeping,
    void *user);

/*
 * An accepted control-table write must not wait for all periodic work to
 * disappear: at the production 1 kHz cadence either a decoded successor or
 * the next latched acquisition event can be present at every sample commit.
 * Grant exactly one deferred-control transaction at the first safe boundary.
 *
 * A private sample transaction and a completed driver transfer remain hard
 * preemption points. After a granted transaction, require one real IMU step
 * before another forced transaction whenever IMU progress is already due.
 * If no IMU work is ready (for example while DMA is in flight), foreground
 * idle time may advance the next bounded control step.
 */
bool imu_service_deferred_control_slot_due(
    bool deferred_control_pending,
    bool sample_transaction_active,
    bool driver_completion_ready,
    bool imu_progress_due,
    bool previous_control_slot_consumed);

/*
 * Once a scheduler-owned control grant starts, decoded successors, latched
 * acquisition events, and newly received DXL packets remain buffered for the
 * next turn. Only a private sample transaction, a newly completed driver
 * transfer, or unfinished response/TX ordering may cancel service entry.
 */
bool imu_service_deferred_control_grant_should_yield(
    bool sample_transaction_active,
    bool driver_completion_ready,
    bool dxl_response_pending,
    bool dxl_tx_busy);

/*
 * Once a control write owns the deferred-command mailbox, stop dispatching
 * newer RX immediately. The accepted write's already-owned response continues
 * through the response-only path, while later bytes remain in the UART ring.
 * This prevents phase-aligned reads from continuously replacing the response
 * fence before the committed control transaction can run.
 */
bool imu_service_deferred_control_blocks_new_rx(
    bool deferred_control_pending);

/*
 * Raw streaming RX never shares a scheduler turn with response construction,
 * physical half-duplex TX, or an owned deferred-control mailbox. Active sample
 * work is deliberately not a fence: the estimator is split into bounded
 * stages and the realtime drain checks for newly arrived DXL work between
 * stages.
 */
bool imu_service_new_rx_fenced(
    bool dxl_response_pending,
    bool dxl_tx_busy,
    bool deferred_control_pending);

/*
 * Self-clearing control commands are single-entry mailboxes. Once a nonzero
 * command has been accepted, reject every host write to that byte until the
 * deferred control service consumes it. This prevents range coalescing or a
 * rapid second packet from replacing an accepted command.
 */
bool imu_service_control_command_write_allowed(
    uint8_t current_command,
    uint8_t incoming_command,
    uint8_t maximum_command);

/*
 * Classify driver evidence without changing driver or estimator state.
 *
 * Identity and completed physical self-test failures are fatal at any time.
 * Configuration corruption is recoverable and latched during both startup
 * and runtime so the driver's bounded retry sequence can run. It becomes
 * fatal only when that explicit retry budget is exhausted.
 */
imu_service_driver_fault_policy_t
imu_service_classify_driver_fault(
    const imu_service_driver_fault_observation_t *observation);

/*
 * Translate the classification into the exact internal fault bits consumed
 * by imu_pipeline_report_fault_event(). Transport, timing and FIFO faults are
 * orthogonal and are added by the caller from its own direct evidence.
 */
imu_faults_t imu_service_driver_policy_faults(
    imu_service_driver_fault_policy_t policy);

#endif
