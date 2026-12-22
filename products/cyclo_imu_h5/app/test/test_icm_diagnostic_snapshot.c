#include "icm_realtime_snapshot.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void fill_snapshot(icm_realtime_snapshot_t *snapshot, uint8_t hw,
                          uint32_t count, uint32_t sequence)
{
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->hw_error = hw;
    assert(cyclo_ct_snapshot_write_u32_le(snapshot->primary_imu,
        sizeof(snapshot->primary_imu), CT_PRIMARY_IMU_ADDR, ICM_CT_SAMPLE_COUNT, count));
    assert(cyclo_ct_snapshot_write_u32_le(snapshot->production_imu,
        sizeof(snapshot->production_imu), CT_PRODUCTION_IMU_ADDR, ICM_CT_IMU_SEQUENCE, sequence));
    assert(cyclo_ct_snapshot_write_u32_le(snapshot->production_imu,
        sizeof(snapshot->production_imu), CT_PRODUCTION_IMU_ADDR, ICM_CT_IMU_VALIDITY_FLAGS, 9u));
    assert(cyclo_ct_snapshot_write_u32_le(snapshot->production_imu,
        sizeof(snapshot->production_imu), CT_PRODUCTION_IMU_ADDR, ICM_CT_IMU_LATCHED_FAULT_FLAGS, 4u));
    assert(cyclo_ct_snapshot_write_u32_le(snapshot->raw_native,
        sizeof(snapshot->raw_native), ICM_CT_RAW_NATIVE_BASE, ICM_CT_RAW_NATIVE_SEQUENCE, count));
    snapshot->raw_native[0] = 1u;
}

static dxl_dispatch_decision_t dispatch(dxl_slave_t *slave, uint8_t subcommand,
                                        uint16_t packet_length)
{
    uint8_t packet[16] = {0};
    packet[DXL_PKT_PARAMETER0] = subcommand;
    return icm_dxl_realtime_dispatch_policy(
        slave, DXL_DISPATCH_CONTEXT_REALTIME, DXL_BROADCAST_ID, DXL_INST_FAST_SYNC_OPT,
        packet, packet_length, dxl_get_total_packet_size(packet_length), NULL);
}

static void test_optimized_read_dispatch(dxl_control_table_t *ct)
{
    uint8_t *data = ct->data;
    dxl_ct_indirect_map_entry_t map[4];
    dxl_slave_t slave = {0};
    slave.control_table = ct;
    slave.opt_read_address = CT_PRIMARY_IMU_ADDR;
    slave.opt_read_length = CT_PRIMARY_IMU_LEN;
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_READ, 4u) == DXL_DISPATCH_DECISION_DEFER);
    slave.opt_read_configured = true;
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_READ, 4u) == DXL_DISPATCH_DECISION_ALLOW);
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_READ, 5u) == DXL_DISPATCH_DECISION_DEFER);
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_WRITE, 4u) == DXL_DISPATCH_DECISION_DEFER);
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_READ_WRITE, 6u) == DXL_DISPATCH_DECISION_DEFER);
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_CONFIG_READ, 9u) == DXL_DISPATCH_DECISION_DEFER);
    /* Dispatch is independent of which published registers the master selected. */
    slave.opt_read_address--;
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_READ, 4u) == DXL_DISPATCH_DECISION_ALLOW);
    slave.opt_read_address = ICM_CT_ID;
    slave.opt_read_length = 1u;
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_READ, 4u) == DXL_DISPATCH_DECISION_ALLOW);

    dxl_ct_configure_indirect(ct, ICM_CT_INDIRECT_ADDRESS_BASE, 4u, ICM_CT_INDIRECT_DATA_BASE, 4u);
    dxl_ct_configure_indirect_map_cache(ct, map, 4u);
    for (uint16_t i = 0; i < 4u; ++i) {
        uint16_t source = i < 2u ? CT_PRIMARY_IMU_ADDR + i : CT_PRODUCTION_IMU_ADDR + i;
        uint8_t value[] = {DXL_LOBYTE(source), DXL_HIBYTE(source)};
        assert(dxl_ct_write(ct, ICM_CT_INDIRECT_ADDRESS_BASE + 2u * i, value, 2u) == 2);
    }
    size_t offset;
    assert(icm_snapshot_capture_offset(ct, CT_PRODUCTION_IMU_ADDR, 40u, &offset));
    assert(offset == offsetof(icm_realtime_snapshot_t, production_imu));
    assert(icm_snapshot_capture_offset(ct, ICM_CT_INDIRECT_DATA_BASE, 2u, &offset));
    assert(offset == offsetof(icm_realtime_snapshot_t, primary_imu));
    assert(!icm_snapshot_capture_offset(ct, ICM_CT_INDIRECT_DATA_BASE, 4u, &offset));
    assert(!icm_snapshot_capture_offset(ct, ICM_CT_HW_ERROR, 1u, &offset));
    assert(!icm_snapshot_capture_offset(ct, CT_PRODUCTION_IMU_ADDR - 1u, 2u, &offset));
    slave.opt_read_address = ICM_CT_INDIRECT_DATA_BASE;
    slave.opt_read_length = 4u;
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_READ, 4u) == DXL_DISPATCH_DECISION_ALLOW);
    const uint8_t remap[] = {ICM_CT_MOUNT_ROLL_STAGING_CDEG, 0u};
    assert(dxl_ct_write(ct, ICM_CT_INDIRECT_ADDRESS_BASE + 4u, remap, sizeof(remap)) == 2);
    assert(dispatch(&slave, DXL_FAST_SYNC_OPT_READ, 4u) == DXL_DISPATCH_DECISION_ALLOW);
    assert(dxl_ct_init(ct, data, ICM_CT_SIZE));
}

/* Drive the actual follower handler and then exercise the active-sample gate. */
static void test_sample_chain_gate(dxl_control_table_t *ct)
{
    dxl_slave_t slave;
    dxl_packet_t request = {0};
    uint8_t params[] = {DXL_LOBYTE(CT_PRIMARY_IMU_ADDR), DXL_HIBYTE(CT_PRIMARY_IMU_ADDR),
                        4u, 0u, 1u, 2u};
    assert(dxl_slave_init(&slave, 2u, ICM_MODEL_NUMBER, ICM_FIRMWARE_VERSION));
    assert(dxl_slave_attach_control_table(&slave, ct));
    assert(!icm_dxl_sample_can_service_chain(&slave));
    request.param_length = sizeof(params);
    memcpy(&request.data[DXL_PKT_PARAMETER0], params, sizeof(params));
    assert(dxl_handle_fast_sync_read(&slave, &request) == DXL_ERR_NONE);
    assert(slave.deferred_response_len == 8u && slave.deferred_fast_bytes_before == 16u);
    assert(icm_dxl_sample_can_service_chain(&slave));
    slave.pending_status_active = 1u;
    assert(!icm_dxl_sample_can_service_chain(&slave));
    slave.pending_status_active = 0u;
    slave.delayed_tx_active = 1u;
    assert(!icm_dxl_sample_can_service_chain(&slave));
    slave.delayed_tx_active = 0u;
    dxl_slave_cancel_deferred(&slave);
    assert(!icm_dxl_sample_can_service_chain(&slave));
    dxl_slave_deinit(&slave);
}

static void test_deferred_mirror_uses_latest_sample(void)
{
    cyclo_ct_publish_gate_t gate;
    icm_realtime_snapshot_t latest;
    uint8_t mirror[ICM_CT_SIZE];
    uint8_t expected[ICM_CT_SIZE];
    memset(mirror, 0x42, sizeof(mirror));
    mirror[ICM_CT_HW_ERROR] = ICM_HW_ERR_PERSISTENCE | ICM_HW_ERR_CONTROL_SERVICE;
    memcpy(expected, mirror, sizeof(mirror));
    cyclo_ct_publish_gate_init(&gate);
    assert(cyclo_ct_publish_gate_acquire(&gate));
    assert(cyclo_ct_publish_gate_acquire(&gate));
    fill_snapshot(&latest, 0u, 1u, 10u);
    assert(!icm_realtime_snapshot_flush_ct(&gate, &latest, mirror));
    assert(cyclo_ct_publish_gate_release(&gate));
    fill_snapshot(&latest, ICM_HW_ERR_IMU_TRANSFER, 2u, 11u);
    assert(!icm_realtime_snapshot_flush_ct(&gate, &latest, mirror));
    assert(memcmp(mirror, expected, sizeof(mirror)) == 0);
    assert(cyclo_ct_publish_gate_release(&gate));
    assert(icm_realtime_snapshot_flush_ct(&gate, &latest, mirror));
    for (size_t i = 0; i < ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT; ++i) {
        const cyclo_ct_snapshot_segment_layout_t *field = &realtime_snapshot_segment_layout[i];
        memcpy(expected + field->address, (const uint8_t *)&latest + field->data_offset, field->length);
    }
    expected[ICM_CT_HW_ERROR] |= ICM_HW_ERR_PERSISTENCE | ICM_HW_ERR_CONTROL_SERVICE;
    assert(memcmp(mirror, expected, sizeof(mirror)) == 0);
    assert(gate.publish_count == 1 && gate.publish_hold_skip_count == 0);
}

int main(void)
{
    test_deferred_mirror_uses_latest_sample();
    uint8_t data[ICM_CT_SIZE] = {0};
    icm_realtime_snapshot_t snapshots[3];
    cyclo_ct_snapshot_segment_t segments[ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT];
    cyclo_ct_snapshot_struct_segment_provider_t provider;
    cyclo_ct_snapshot_bank_t bank;
    cyclo_ct_publish_gate_t gate;
    dxl_control_table_t ct;
    dxl_ct_indirect_map_entry_t map[21] = {{0}};
    uint8_t out[21];
    const uint16_t fields[] = {ICM_CT_SAMPLE_COUNT, ICM_CT_IMU_SEQUENCE,
        ICM_CT_IMU_VALIDITY_FLAGS, ICM_CT_IMU_LATCHED_FAULT_FLAGS,
        ICM_CT_RAW_NATIVE_SEQUENCE};

    assert(ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT ==
           (ICM_CT_DEBUG_DIAGNOSTICS ? 7u : 6u));
    assert(dxl_ct_init(&ct, data, sizeof(data)));
    test_optimized_read_dispatch(&ct);
    test_sample_chain_gate(&ct);
    assert(cyclo_ct_snapshot_bank_init(&bank, 3));
    cyclo_ct_publish_gate_init(&gate);
    cyclo_ct_snapshot_struct_segment_provider_init(&provider, snapshots,
        sizeof(snapshots[0]), 3u, realtime_snapshot_segment_layout,
        ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT);
    ct.indirect_data_base = ICM_CT_INDIRECT_DATA_BASE;
    ct.indirect_data_count = 21;
    ct.indirect_map_count = 21;
    ct.indirect_map = map;
    map[0].target = ICM_CT_HW_ERROR;
    for (unsigned f = 0; f < 5; ++f)
        for (unsigned b = 0; b < 4; ++b) map[1 + f * 4 + b].target = fields[f] + b;
    for (unsigned i = 0; i < 21; ++i) {
        map[i].contiguous_run = 1;
        map[i].valid = 1;
        map[i].access = DXL_ACCESS_R;
    }

    fill_snapshot(&snapshots[1], ICM_HW_ERR_IMU_TRANSFER, 7u, 11u);
    assert(cyclo_ct_snapshot_struct_segments(&provider, 1u, segments,
        ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT) == ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT);
    assert(cyclo_ct_snapshot_publish_segments_to_ct(&bank, 1u, &gate, &ct,
        segments, ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT) == 3u);
    assert(data[70] == ICM_HW_ERR_IMU_TRANSFER && data[124] == 7u && data[628] == 7u);

    assert(cyclo_ct_snapshot_bank_acquire(&bank, NULL));
    fill_snapshot(&snapshots[2], 0u, 8u, 12u);
    assert(cyclo_ct_snapshot_struct_segments(&provider, 2u, segments,
        ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT) == ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT);
    assert(cyclo_ct_snapshot_publish_segments_to_ct(&bank, 2u, &gate, &ct,
        segments, ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT) == 0u);
    assert(data[70] == ICM_HW_ERR_IMU_TRANSFER && data[124] == 7u);
    assert(cyclo_ct_snapshot_bank_release(&bank));

    /* A held CT gate can lag the bank. Every captured field must use the bank. */
    assert(cyclo_ct_publish_gate_acquire(&gate));
    assert(cyclo_ct_snapshot_publish_segments_to_ct(&bank, 2u, &gate, &ct,
        segments, ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT) == 1u);
    assert(data[70] == ICM_HW_ERR_IMU_TRANSFER && data[260] == 11u);
    assert(cyclo_ct_snapshot_gather_indirect(&ct, segments,
        ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT, ct.indirect_data_base, sizeof(out), out));
    assert(out[0] == 0u && out[1] == 8u && out[5] == 12u);
    assert(out[9] == 9u && out[13] == 4u && out[17] == 8u);
    assert(cyclo_ct_publish_gate_release(&gate));
    assert(cyclo_ct_snapshot_publish_segments_to_ct(&bank, 2u, &gate, &ct,
        segments, ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT) == 3u);
    assert(data[70] == 0u && data[124] == 8u && data[304] == 4u);
    assert(cyclo_ct_snapshot_gather_indirect(&ct, segments,
        ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT, ct.indirect_data_base, sizeof(out), out));
    assert(out[13] == 4u); /* Reads and recovery never clear fault history. */
    puts("REV07 actual-layout diagnostic snapshot tests passed");
    return 0;
}
