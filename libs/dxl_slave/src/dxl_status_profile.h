/* Private status builder instrumentation. The disabled path allocates no probe. */
#ifndef DXL_STATUS_PROFILE_H
#define DXL_STATUS_PROFILE_H

#include "dxl_slave.h"

#ifndef DXL_NORMAL_PROFILE_DETAIL
#define DXL_NORMAL_PROFILE_DETAIL 0
#endif

typedef enum {
    DXL_NORMAL_PROFILE_MAGIC = 0,
    DXL_NORMAL_PROFILE_VERSION,
    DXL_NORMAL_PROFILE_START_COUNT,
    DXL_NORMAL_PROFILE_COMPLETE_COUNT,
    DXL_NORMAL_PROFILE_LAST_PARAM_LEN,
    DXL_NORMAL_PROFILE_MAX_PARAM_LEN,
    DXL_NORMAL_PROFILE_LAST_PACKET_LEN,
    DXL_NORMAL_PROFILE_MAX_PACKET_LEN,
    DXL_NORMAL_PROFILE_READ_HANDLER_LAST,
    DXL_NORMAL_PROFILE_READ_HANDLER_MAX,
    DXL_NORMAL_PROFILE_READ_VIEW_LAST,
    DXL_NORMAL_PROFILE_READ_VIEW_MAX,
    DXL_NORMAL_PROFILE_CAPTURE_LAST,
    DXL_NORMAL_PROFILE_CAPTURE_MAX,
    DXL_NORMAL_PROFILE_STUFF_LAST,
    DXL_NORMAL_PROFILE_STUFF_MAX,
    DXL_NORMAL_PROFILE_BUILD_LAST,
    DXL_NORMAL_PROFILE_BUILD_MAX,
    DXL_NORMAL_PROFILE_CRC_LAST,
    DXL_NORMAL_PROFILE_CRC_MAX,
    DXL_NORMAL_PROFILE_TX_START_LAST,
    DXL_NORMAL_PROFILE_TX_START_MAX,
    DXL_NORMAL_PROFILE_PACKET_WORK_LAST,
    DXL_NORMAL_PROFILE_PACKET_WORK_MAX,
    DXL_NORMAL_PROFILE_BYTE_BUDGET_EXHAUST,
    DXL_NORMAL_PROFILE_CYCLE_BUDGET_EXHAUST,
    DXL_NORMAL_PROFILE_STEP_COUNT,
    DXL_NORMAL_PROFILE_DEFERRED_COUNT,
    DXL_NORMAL_PROFILE_DEFERRED_PROCESS_COUNT,
    DXL_NORMAL_PROFILE_DEFERRED_OVERFLOW_COUNT,
    DXL_NORMAL_PROFILE_LAST_PHASE,
    DXL_NORMAL_PROFILE_LAST_BUDGET_REMAIN,
    DXL_NORMAL_PROFILE_JOB_KNOWN_UNSTUFFED,
    DXL_NORMAL_PROFILE_KNOWN_UNSTUFFED_COUNT,
    DXL_NORMAL_PROFILE_STUFF_FD_SEARCH_LAST,
    DXL_NORMAL_PROFILE_STUFF_FD_SEARCH_MAX,
    DXL_NORMAL_PROFILE_STUFF_COPY_LAST,
    DXL_NORMAL_PROFILE_STUFF_COPY_MAX,
    DXL_NORMAL_PROFILE_STUFF_INSERT_LAST,
    DXL_NORMAL_PROFILE_STUFF_INSERT_MAX,
    DXL_NORMAL_PROFILE_STUFF_CANDIDATE_LAST,
    DXL_NORMAL_PROFILE_STUFF_CANDIDATE_MAX,
    DXL_NORMAL_PROFILE_STUFF_INSERT_COUNT_LAST,
    DXL_NORMAL_PROFILE_STUFF_INSERT_COUNT_MAX,
    DXL_NORMAL_PROFILE_WORDS
} dxl_normal_profile_slot_t;

#if DXL_NORMAL_PROFILE_DETAIL
extern volatile uint32_t dxl_normal_profile_probe[DXL_NORMAL_PROFILE_WORDS];

static uint32_t dxl_normal_profile_cycle_now(const dxl_slave_t *slave)
{
    if (slave == NULL || slave->hal == NULL || slave->hal->cycle_now == NULL) {
        return 0u;
    }
    return slave->hal->cycle_now(slave->hal);
}

static uint32_t dxl_normal_profile_elapsed(const dxl_slave_t *slave, uint32_t start_cycle)
{
    uint32_t now;

    if (start_cycle == 0u) {
        return 0u;
    }
    now = dxl_normal_profile_cycle_now(slave);
    return now == 0u ? 0u : now - start_cycle;
}

static void dxl_normal_profile_observe(uint8_t last_slot, uint8_t max_slot, uint32_t cycles)
{
    if (cycles == 0u || last_slot >= DXL_NORMAL_PROFILE_WORDS ||
        max_slot >= DXL_NORMAL_PROFILE_WORDS) {
        return;
    }
    dxl_normal_profile_probe[last_slot] = cycles;
    if (cycles > dxl_normal_profile_probe[max_slot]) {
        dxl_normal_profile_probe[max_slot] = cycles;
    }
}

static void dxl_normal_profile_observe_elapsed(const dxl_slave_t *slave,
                                               uint8_t last_slot,
                                               uint8_t max_slot,
                                               uint32_t start_cycle)
{
    dxl_normal_profile_observe(last_slot,
                               max_slot,
                               dxl_normal_profile_elapsed(slave, start_cycle));
}

static void dxl_normal_profile_add(uint8_t last_slot, uint8_t max_slot, uint32_t cycles)
{
    uint32_t total;

    if (cycles == 0u || last_slot >= DXL_NORMAL_PROFILE_WORDS ||
        max_slot >= DXL_NORMAL_PROFILE_WORDS) {
        return;
    }
    total = dxl_normal_profile_probe[last_slot] + cycles;
    dxl_normal_profile_probe[last_slot] = total;
    if (total > dxl_normal_profile_probe[max_slot]) {
        dxl_normal_profile_probe[max_slot] = total;
    }
}

static void dxl_normal_profile_add_elapsed(const dxl_slave_t *slave,
                                           uint8_t last_slot,
                                           uint8_t max_slot,
                                           uint32_t start_cycle)
{
    dxl_normal_profile_add(last_slot,
                           max_slot,
                           dxl_normal_profile_elapsed(slave, start_cycle));
}

static void dxl_normal_profile_mark_job_known_unstuffed(bool known_unstuffed)
{
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_JOB_KNOWN_UNSTUFFED] =
        known_unstuffed ? 1u : 0u;
    if (known_unstuffed) {
        dxl_normal_profile_probe[DXL_NORMAL_PROFILE_KNOWN_UNSTUFFED_COUNT]++;
    }
}

static void dxl_normal_profile_refresh_stats(const dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_MAGIC] = 0x4e4c5844u; /* DXLN */
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_VERSION] = 1u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_START_COUNT] = slave->pending_status_start_count;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_COMPLETE_COUNT] = slave->pending_status_complete_count;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_BYTE_BUDGET_EXHAUST] =
        slave->pending_status_byte_budget_exhaust_count;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_CYCLE_BUDGET_EXHAUST] =
        slave->pending_status_cycle_budget_exhaust_count;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_STEP_COUNT] = slave->pending_status_step_count;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_DEFERRED_COUNT] =
        slave->deferred_instruction_count;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_DEFERRED_PROCESS_COUNT] =
        slave->deferred_instruction_process_count;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_DEFERRED_OVERFLOW_COUNT] =
        slave->deferred_instruction_overflow_count;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_LAST_PHASE] = slave->pending_status_phase;
}

static void dxl_normal_profile_start_job(dxl_slave_t *slave, uint16_t param_length)
{
    if (slave == NULL) {
        return;
    }
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_LAST_PARAM_LEN] = param_length;
    if (param_length > dxl_normal_profile_probe[DXL_NORMAL_PROFILE_MAX_PARAM_LEN]) {
        dxl_normal_profile_probe[DXL_NORMAL_PROFILE_MAX_PARAM_LEN] = param_length;
    }
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_LAST_PACKET_LEN] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_STUFF_LAST] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_BUILD_LAST] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_CRC_LAST] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_TX_START_LAST] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_PACKET_WORK_LAST] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_JOB_KNOWN_UNSTUFFED] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_STUFF_FD_SEARCH_LAST] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_STUFF_COPY_LAST] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_STUFF_INSERT_LAST] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_STUFF_CANDIDATE_LAST] = 0u;
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_STUFF_INSERT_COUNT_LAST] = 0u;
    dxl_normal_profile_refresh_stats(slave);
}

static void dxl_normal_profile_complete_job(dxl_slave_t *slave, uint16_t packet_length)
{
    uint32_t packet_work;

    if (slave == NULL) {
        return;
    }
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_LAST_PACKET_LEN] = packet_length;
    if (packet_length > dxl_normal_profile_probe[DXL_NORMAL_PROFILE_MAX_PACKET_LEN]) {
        dxl_normal_profile_probe[DXL_NORMAL_PROFILE_MAX_PACKET_LEN] = packet_length;
    }
    packet_work = dxl_normal_profile_probe[DXL_NORMAL_PROFILE_CAPTURE_LAST] +
                  dxl_normal_profile_probe[DXL_NORMAL_PROFILE_STUFF_LAST] +
                  dxl_normal_profile_probe[DXL_NORMAL_PROFILE_BUILD_LAST] +
                  dxl_normal_profile_probe[DXL_NORMAL_PROFILE_CRC_LAST] +
                  dxl_normal_profile_probe[DXL_NORMAL_PROFILE_TX_START_LAST];
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_PACKET_WORK_LAST] = packet_work;
    if (packet_work > dxl_normal_profile_probe[DXL_NORMAL_PROFILE_PACKET_WORK_MAX]) {
        dxl_normal_profile_probe[DXL_NORMAL_PROFILE_PACKET_WORK_MAX] = packet_work;
    }
    dxl_normal_profile_refresh_stats(slave);
}
#else
static uint32_t dxl_normal_profile_cycle_now(const dxl_slave_t *slave)
{
    (void)slave;
    return 0u;
}
#define dxl_normal_profile_observe_elapsed(slave, last_slot, max_slot, start_cycle) \
    do { (void)(slave); (void)(last_slot); (void)(max_slot); (void)(start_cycle); } while (0)
#define dxl_normal_profile_observe(last_slot, max_slot, cycles) \
    do { (void)(last_slot); (void)(max_slot); (void)(cycles); } while (0)
#define dxl_normal_profile_add(last_slot, max_slot, cycles) \
    do { (void)(last_slot); (void)(max_slot); (void)(cycles); } while (0)
#define dxl_normal_profile_add_elapsed(slave, last_slot, max_slot, start_cycle) \
    do { (void)(slave); (void)(last_slot); (void)(max_slot); (void)(start_cycle); } while (0)
#define dxl_normal_profile_mark_job_known_unstuffed(known_unstuffed) \
    do { (void)(known_unstuffed); } while (0)
#define dxl_normal_profile_refresh_stats(slave) \
    do { (void)(slave); } while (0)
#define dxl_normal_profile_start_job(slave, param_length) \
    do { (void)(slave); (void)(param_length); } while (0)
#define dxl_normal_profile_complete_job(slave, packet_length) \
    do { (void)(slave); (void)(packet_length); } while (0)
#endif

#endif
