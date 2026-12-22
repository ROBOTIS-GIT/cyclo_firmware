/* Reuse the register-level fake SPI fixture, not its MCU-gated clock tests. */
#define main gated_clock_fixture_main
#include "test_icm42670p_async.c"
#undef main

int main(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    icm42670p_init(&device, &test_spi, &test_gpio, 0u);
    require_true(device.source_rate_hz == 1024u && device.sample_period_us == 977u,
                 "32768 Hz clock exposes the actual acquisition rate");
    icm42670p_start(&device);
    require_true(device.state != ICM42670P_STATE_ERROR,
                 "always-on oscillator requires no MCU clock callbacks");

    start_sensor_to_power_fence(&device, &script, &capture);
    memset(&device.external_clock_io, 0, sizeof(device.external_clock_io));
    require_true(device.external_clock_running && device.external_clock_rtc_mode_selected,
                 "RTC and pin-9 CLKIN configuration are read back");
    require_true((test_sensor_model.registers[0][TEST_REG_INT_CONFIG] & 0x38u) == 0u &&
                 (test_sensor_model.registers[0][TEST_REG_INT_SOURCE3] & 0x02u) == 0u,
                 "INT2 cannot drive against the always-on oscillator");
    require_true(test_external_clock_model.start_calls == 0u &&
                 test_external_clock_model.stop_calls == 0u &&
                 device.external_clock_start_count == 0u && device.external_clock_stop_count == 0u,
                 "sensor setup never gates the physical oscillator");
    require_true(icm42670p_prepare_mcu_reset(&device), "commanded reset clears RTC safely");
    require_true((test_sensor_model.registers[0][TEST_REG_INTF_CONFIG1] & 0x04u) == 0u &&
                 test_external_clock_model.stop_calls == 0u,
                 "reset preparation clears sensor RTC but does not stop CLKIN");

    start_sensor_to_power_fence(&device, &script, &capture);
    memset(&device.external_clock_io, 0, sizeof(device.external_clock_io));
    device.state = ICM42670P_STATE_ERROR;
    device.state_tick = test_tick_ms;
    device.startup_power_command_attempted = false;
    test_tick_ms += 100u;
    (void)icm42670p_poll(&device);
    require_true(test_external_clock_model.start_calls == 0u &&
                 test_external_clock_model.stop_calls == 0u,
                 "error recovery does not dereference absent clock callbacks");

    test_power_on_register_fence_handles_tick_wrap();
    test_startup_power_is_last_and_fence_has_no_io();
    test_startup_fence_requires_200us_fine_deadline();
    puts("PASS: REV07 always-on clock, RTC/INT2 isolation, recovery and wrap");
    return 0;
}
