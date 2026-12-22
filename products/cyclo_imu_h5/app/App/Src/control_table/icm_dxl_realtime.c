#include "icm_realtime_snapshot.h"
#include "cyclo_dxl_device.h"

dxl_dispatch_decision_t icm_dxl_realtime_dispatch_policy(
    dxl_slave_t *slave, dxl_dispatch_context_t context, uint8_t packet_id,
    uint8_t instruction, const uint8_t *packet, uint16_t packet_length,
    uint16_t total_length, void *user_data)
{
#if DXL_ENABLE_FAST_SYNC_OPT
  if (context == DXL_DISPATCH_CONTEXT_REALTIME && instruction == DXL_INST_FAST_SYNC_OPT &&
      packet != NULL && packet_length == 4u && total_length == dxl_get_total_packet_size(4u) &&
      packet[DXL_PKT_PARAMETER0] == DXL_FAST_SYNC_OPT_READ &&
      slave != NULL && slave->opt_read_configured) {
    return DXL_DISPATCH_DECISION_ALLOW;
  }
#endif
  return cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
      slave, context, packet_id, instruction, packet, packet_length, total_length, user_data);
}
