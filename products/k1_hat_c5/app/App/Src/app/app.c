#include "app/app.h"

#include "dxl/k1_dxl_table.h"

#include "platform/board.h"
#include "platform/k1_watchdog.h"
#include "services/bms_service.h"
#include "services/c5_dxl_boot_service.h"
#include "services/estop_service.h"
#include "services/led_service.h"
#include "services/k1_fault_log_service.h"
#include "services/remote_passthrough_service.h"
#include "services/remote_crsf_service.h"
#include "services/remote_control_service.h"
#include "services/status_service.h"
#include "stm32_hal.h"

static uint8_t s_app_ready;

#define K1_WATCHDOG_NORMAL_SERVICES                                      \
  (K1_WATCHDOG_SERVICE_CRSF | K1_WATCHDOG_SERVICE_BMS |                 \
   K1_WATCHDOG_SERVICE_ESTOP | K1_WATCHDOG_SERVICE_DXL |                \
   K1_WATCHDOG_SERVICE_LED | K1_WATCHDOG_SERVICE_STATUS |               \
   K1_WATCHDOG_SERVICE_FAULT_LOG)

#define K1_WATCHDOG_PASSTHROUGH_SERVICES                                 \
  (K1_WATCHDOG_SERVICE_PASSTHROUGH | K1_WATCHDOG_SERVICE_ESTOP |        \
   K1_WATCHDOG_SERVICE_LED | K1_WATCHDOG_SERVICE_STATUS |               \
   K1_WATCHDOG_SERVICE_FAULT_LOG)

void app_init(void)
{
  const board_init_result_t board_result = board_init();
  c5_dxl_boot_service_init_result_t dxl_result;

  s_app_ready = 0u;
  if (board_result != BOARD_INIT_OK) {
    k1_fault_log_capture_startup_failure((uint32_t)board_result);
  }
  k1_fault_log_service_init();
  status_service_init();
  dxl_result = c5_dxl_boot_service_init();
  if (dxl_result != C5_DXL_BOOT_SERVICE_INIT_OK) {
    estop_service_force_fet_off_early();
    status_service_set_mode(STATUS_SERVICE_MODE_FAULT);
    k1_fault_log_record_dxl_init_failure((uint32_t)dxl_result);
    return;
  }
  remote_control_service_init();
  remote_crsf_service_init();
  bms_service_init();
  remote_passthrough_service_init();
  estop_service_init();
  c5_dxl_boot_service_refresh_status();
  led_service_init();
  status_service_set_mode(STATUS_SERVICE_MODE_READY);
  if (!k1_watchdog_init()) {
    k1_fault_log_capture_startup_failure(K1_STARTUP_FAILURE_WATCHDOG);
  }
  s_app_ready = 1u;
}

void app_run(void)
{
  const uint32_t now_ms = HAL_GetTick();

  if (s_app_ready == 0u) {
    estop_service_force_fet_off_early();
    status_service_process(now_ms);
    k1_fault_log_service_process(now_ms);
    return;
  }

  k1_dxl_table_publish_clock(now_ms);

  if (remote_passthrough_service_is_active()) {
    k1_watchdog_begin(K1_WATCHDOG_PASSTHROUGH_SERVICES);
    /* Selected owner is suspended; keep the other receiver and personal STOP live. */
    remote_crsf_service_process(now_ms);
    remote_control_service_process(now_ms);
    remote_passthrough_service_process(now_ms);
    k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_PASSTHROUGH);
    estop_service_process(now_ms);
    k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_ESTOP);
    led_service_process(now_ms);
    k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_LED);
    status_service_process(now_ms);
    k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_STATUS);
    k1_fault_log_service_process(now_ms);
    k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_FAULT_LOG);
    k1_watchdog_complete();
    return;
  }

  k1_watchdog_begin(K1_WATCHDOG_NORMAL_SERVICES);
  remote_crsf_service_process(now_ms);
  remote_control_service_process(now_ms);
  k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_CRSF);
  bms_service_process(now_ms);
  k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_BMS);
  estop_service_process(now_ms);
  k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_ESTOP);
  c5_dxl_boot_service_process();
  k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_DXL);
  led_service_process(now_ms);
  k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_LED);
  status_service_process(now_ms);
  k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_STATUS);
  k1_fault_log_service_process(now_ms);
  k1_watchdog_heartbeat(K1_WATCHDOG_SERVICE_FAULT_LOG);
  k1_watchdog_complete();
}
