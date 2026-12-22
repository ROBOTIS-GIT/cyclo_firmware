#include "services/remote_control_service.h"
#include "services/remote_crsf_service.h"
#include "platform/board.h"
#include "dxl/k1_dxl_table.h"

/* Only the pre-existing personal CH12 and physical E-stop protection remain.
 * SE, modes, group membership and every Remote 2 channel belong to sim2real. */
static uint8_t s_personal_stop;
static uint8_t s_stop_mask;
static uint8_t s_store_pending;
void remote_control_service_init(void)
{
  s_store_pending = 0u;
  s_personal_stop = board_remote_stop_read();
  s_stop_mask = s_personal_stop ? 2u : 0u;
}
uint8_t remote_control_service_stop_mask(void) { return s_stop_mask; }
void remote_control_service_process(uint32_t now_ms)
{
  const remote_crsf_input_t *a = remote_crsf_service_input(REMOTE_CRSF_PERSONAL, now_ms);
  if (remote_crsf_input_valid(a)) {
    if (a->channels[11] >= 1800 && !s_personal_stop) {
      s_personal_stop = 1;
      s_store_pending = 1u;
    } else if (a->channels[11] <= 1200 && s_personal_stop) {
      s_store_pending = 0u;
      board_remote_stop_store(0);
      s_personal_stop = board_remote_stop_read();
    }
  }
  if (s_store_pending) {
    board_remote_stop_store(1);
    s_store_pending = !board_remote_stop_read();
  }
  /* An invalid link, passthrough or Remote 2 cannot release personal STOP. */
  s_stop_mask = (uint8_t)((board_estop1_read() == 0 || board_estop2_read() == 0 ? 1u : 0u) |
                          (s_personal_stop ? 2u : 0u));
  k1_dxl_table_write16(K1_CT_REMOTE_FORMAT, K1_REMOTE_INTERFACE_VERSION);
  k1_dxl_table_write16(K1_CT_REMOTE_CAPABILITIES, K1_REMOTE_CAPABILITIES_VALUE);
  k1_dxl_table_write8(K1_CT_REMOTE_STOP_MASK, s_stop_mask);
  /* Reserved ABI 1 policy fields are never presented as runtime state. */
  for (uint16_t address = K1_CT_REMOTE_SOURCE; address <= K1_CT_REMOTE_LED_HINT; ++address)
    if (address != K1_CT_REMOTE_STOP_MASK) k1_dxl_table_write8(address, 0);
}
