CC ?= cc
PYTHON ?= python3
BUILD_DIR ?= build/$(REV)
CPPFLAGS += -I../../boards/$(REV) -I../App/Inc
CPPFLAGS += -I../../../../libs/cyclo_firmware_framework/include
CPPFLAGS += -I../../../../libs/stm32_eeprom/include
CPPFLAGS += -I../../../../libs/dxl_slave/include
CPPFLAGS += -I../../../../libs/persistent_fault_log/include
CPPFLAGS += -I../../../../libs/cyclo_startup_wait/include
CPPFLAGS += -I../../../../libs/cyclo_stm32_timebase/include
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Werror -pedantic

BMS_MODBUS_TEST := $(BUILD_DIR)/test_bms_modbus_protocol
BMS_MODBUS_SOURCES := \
	../App/Src/services/bms_modbus_protocol.c \
	../App/Src/services/bms_modbus_stream.c \
	test_bms_modbus_protocol.c

DXL_PERSIST_TEST := $(BUILD_DIR)/test_k1_dxl_persist
DXL_PERSIST_SOURCES := \
	../App/Src/dxl/k1_dxl_persist.c \
	../../../../libs/cyclo_firmware_framework/src/cyclo_persist_runtime.c \
	../../../../libs/stm32_eeprom/src/stm32_eeprom.c \
	test_k1_dxl_persist.c

DXL_TABLE_TEST := $(BUILD_DIR)/test_k1_dxl_table
DXL_TABLE_SOURCES := \
	../App/Src/dxl/k1_dxl_ct.c \
	../App/Src/dxl/k1_dxl_table.c \
	../App/Src/services/k1_status_policy.c \
	test_k1_dxl_table.c

DXL_HEALTH_TEST := $(BUILD_DIR)/test_c5_dxl_health
DXL_HEALTH_SOURCES := \
	../App/Src/services/c5_dxl_health.c \
	test_c5_dxl_health.c

.PHONY: all test clean

all: test

$(BUILD_DIR):
	mkdir -p $@

$(BMS_MODBUS_TEST): $(BMS_MODBUS_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(filter %.c,$^) -o $@

$(DXL_PERSIST_TEST): $(DXL_PERSIST_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(filter %.c,$^) -o $@

$(DXL_TABLE_TEST): $(DXL_TABLE_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(filter %.c,$^) -o $@

$(DXL_HEALTH_TEST): $(DXL_HEALTH_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(filter %.c,$^) -o $@

LED_TEST := $(BUILD_DIR)/test_led_service
LED_SOURCES := test_led_service.c ../App/Src/services/k1_status_policy.c
$(LED_TEST): $(LED_SOURCES) ../App/Src/services/led_service.c $(wildcard remote_stubs/*.h) | $(BUILD_DIR)
	$(CC) -Iremote_stubs $(CPPFLAGS) $(CFLAGS) -Wno-pointer-to-int-cast $(LED_SOURCES) -o $@

test: $(BMS_MODBUS_TEST) $(DXL_PERSIST_TEST) $(DXL_TABLE_TEST) $(DXL_HEALTH_TEST) $(LED_TEST)
	./$(BMS_MODBUS_TEST)
	./$(DXL_PERSIST_TEST)
	./$(DXL_TABLE_TEST)
	./$(DXL_HEALTH_TEST)
	./$(LED_TEST)

clean:
	rm -rf $(BUILD_DIR)

DUAL_REMOTE_TEST := $(BUILD_DIR)/test_dual_remote
$(DUAL_REMOTE_TEST): test_dual_remote.c ../App/Src/services/remote_crsf_input.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(filter %.c,$^) -o $@

REMOTE_SERVICE_TEST := $(BUILD_DIR)/test_remote_crsf_service
REMOTE_SERVICE_SOURCES := test_remote_crsf_service.c ../App/Src/services/remote_crsf_input.c \
  bms_service_test_support.c ../App/Src/services/bms_modbus_protocol.c \
  ../App/Src/services/bms_modbus_stream.c \
  ../App/Src/services/remote_control_service.c ../App/Src/services/estop_service.c \
  ../App/Src/platform/remote_uart5.c ../../../../libs/cyclo_firmware_framework/src/cyclo_dma_ring.c \
  ../../../../libs/cyclo_startup_wait/src/cyclo_startup_wait.c
$(REMOTE_SERVICE_TEST): $(REMOTE_SERVICE_SOURCES) ../App/Src/services/remote_crsf_service.c ../App/Src/services/bms_service.c $(wildcard remote_stubs/*.h remote_stubs/platform/*.h) | $(BUILD_DIR)
	$(CC) -Iremote_stubs $(CPPFLAGS) $(CFLAGS) -Wno-pointer-to-int-cast $(REMOTE_SERVICE_SOURCES) -o $@

.PHONY: test-remote test-dma-ownership
test-remote: $(DUAL_REMOTE_TEST) $(REMOTE_SERVICE_TEST)
	./$(DUAL_REMOTE_TEST)
	./$(REMOTE_SERVICE_TEST)
	./$(REMOTE_SERVICE_TEST) init-failed
	./$(REMOTE_SERVICE_TEST) budget-gap
	./$(REMOTE_SERVICE_TEST) cycle-wrap
	./$(REMOTE_SERVICE_TEST) partial-idle
	./$(REMOTE_SERVICE_TEST) stuck-rx
	./$(REMOTE_SERVICE_TEST) frozen-clock
	./$(REMOTE_SERVICE_TEST) restart-irq
	./$(REMOTE_SERVICE_TEST) stale-release
	./$(REMOTE_SERVICE_TEST) startup-retry
	./$(REMOTE_SERVICE_TEST) raw-passthrough
	./$(REMOTE_SERVICE_TEST) remote2-raw
	./$(REMOTE_SERVICE_TEST) led-source
	./$(REMOTE_SERVICE_TEST) bms-current
	./$(REMOTE_SERVICE_TEST) bms-version
test-dma-ownership:
	$(PYTHON) test_dma_ownership.py
test: test-remote test-dma-ownership

# Include profile and service headers when checking for stale tests.
COMMON_DEPS := $(wildcard ../App/Inc/*/*.h) ../../boards/$(REV)/platform/k1_hat_profile.h
$(BMS_MODBUS_TEST) $(DXL_PERSIST_TEST) $(DXL_TABLE_TEST) $(DXL_HEALTH_TEST) $(DUAL_REMOTE_TEST) $(REMOTE_SERVICE_TEST) $(LED_TEST): $(COMMON_DEPS)
