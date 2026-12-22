CC ?= cc
REPO_ROOT := ../../../..
BOARD_PROFILE ?= BSS10_A01_E001_REV07
FUZZ_CC ?= clang
FUZZ_RUNS ?= 1000000
FUZZ_SECONDS ?= 3600

HOST_OS := $(shell uname -s)
SANITIZE_NO_PIE_CFLAGS :=
SANITIZE_NO_PIE_LDFLAGS :=
ifeq ($(HOST_OS),Linux)
SANITIZE_NO_PIE_CFLAGS := -fno-pie
SANITIZE_NO_PIE_LDFLAGS := -no-pie
endif

ifeq ($(BOARD_PROFILE),BSS10_A01_E001_REV07)
BOARD_PROFILE_ID := 7
BOARD_SENSOR_CLKIN_32KHZ_DEFAULT := 1
else
$(error Unsupported BOARD_PROFILE '$(BOARD_PROFILE)')
endif

ICM42688_USE_CLKIN_32KHZ ?= $(BOARD_SENSOR_CLKIN_32KHZ_DEFAULT)
IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ ?= 0
ifneq ($(ICM42688_USE_CLKIN_32KHZ),0)
ifneq ($(ICM42688_USE_CLKIN_32KHZ),1)
$(error ICM42688_USE_CLKIN_32KHZ must be 0 or 1)
endif
endif
ifneq ($(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ),0)
ifneq ($(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ),1)
$(error IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ must be 0 or 1)
endif
endif

BUILD_DIR ?= build/$(BOARD_PROFILE)-clkin32k$(ICM42688_USE_CLKIN_32KHZ)
CPPFLAGS += -Ifakes \
	-I../App/Inc/control_table \
	-I../App/Inc/services \
	-I../../boards/rev07 \
	-DICM_BOARD_PROFILE=$(BOARD_PROFILE_ID) \
	-DICM42688_USE_CLKIN_32KHZ=$(ICM42688_USE_CLKIN_32KHZ) \
	-I$(REPO_ROOT)/libs/cyclo_firmware_framework/include \
	-I$(REPO_ROOT)/libs/icm426xx_imu/include \
	-I$(REPO_ROOT)/libs/imu_calibration/include \
	-I$(REPO_ROOT)/libs/imu_core/include \
	-I$(REPO_ROOT)/libs/imu_pipeline/include \
	-I$(REPO_ROOT)/libs/imu_vqf/include \
	-I$(REPO_ROOT)/libs/stm32_eeprom/include \
	-I$(REPO_ROOT)/libs/dxl_stm32_uart_lpdma/include
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Werror -pedantic
LDLIBS += -lm

FAST_PACKET_TEST := $(BUILD_DIR)/test_icm_fast_packet
FAST_PACKET_SOURCES := \
	../App/Src/control_table/icm_fast_packet.c \
	test_icm_fast_packet.c
IMUDBG_TEST_SOURCE_SHA256 := \
	aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa
IMUDBG_TEST_BUILD_CONFIG_SHA256 := \
	bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb
PUBLIC_CONTRACT_TEST := $(BUILD_DIR)/test_icm_imu_public_contract
PUBLIC_CONTRACT_SOURCES := \
	../App/Src/control_table/icm_imu_public_contract.c \
	test_icm_imu_public_contract.c
FATAL_STOP_TEST := $(BUILD_DIR)/test_icm_fatal_stop
FATAL_STOP_SOURCES := ../App/Src/services/icm_fatal_stop.c test_icm_fatal_stop.c
FIFO_TRACE_TEST := $(BUILD_DIR)/test_imu_fifo_trace
DIAGNOSTIC_SNAPSHOT_TEST := $(BUILD_DIR)/test_icm_diagnostic_snapshot
DXL_CORE := $(addprefix $(REPO_ROOT)/libs/dxl_slave/src/,$(file <$(REPO_ROOT)/libs/dxl_slave/sources.txt))
DIAGNOSTIC_SNAPSHOT_DEBUG_TEST := $(BUILD_DIR)/test_icm_diagnostic_snapshot_debug
DIAGNOSTIC_SNAPSHOT_SOURCES := \
	../App/Src/control_table/icm_dxl_realtime.c \
	$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_dxl_device.c \
	$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_ct_snapshot.c \
	$(REPO_ROOT)/libs/dxl_slave/src/dxl_crc_sw.c \
	$(DXL_CORE) \
	test_icm_diagnostic_snapshot.c
PERSIST_TEST := $(BUILD_DIR)/test_icm_persist
PERSIST_SOURCES := \
	$(REPO_ROOT)/libs/icm426xx_imu/src/icm_persist.c \
	test_icm_persist.c
CAL_BACKUP_TEST := $(BUILD_DIR)/test_calibration_backup
CAL_BACKUP_SOURCES := \
	$(REPO_ROOT)/libs/retained_storage/src/retained_storage.c \
	$(REPO_ROOT)/libs/icm426xx_imu/src/icm_persist.c \
	$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_persist_runtime.c \
	$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_dxl_baud.c \
	$(REPO_ROOT)/libs/stm32_eeprom/src/stm32_eeprom.c \
	test_calibration_backup.c
HANDOFF_LAYOUT_TEST := $(BUILD_DIR)/test_icm_handoff_layout
HANDOFF_LAYOUT_SOURCES := test_icm_handoff_layout.c
DEBUG_ARM_TEST := $(BUILD_DIR)/test_imu_debug_arm
DEBUG_ARM_SOURCES := \
	../App/Src/services/imu_debug_arm.c \
	test_imu_debug_arm.c
LPDMA_TX_COMPLETION_TEST := \
	$(BUILD_DIR)/test_dxl_stm32_uart_lpdma_tx_completion
LPDMA_TX_COMPLETION_SOURCES := \
	$(REPO_ROOT)/libs/dxl_stm32_uart_lpdma/src/dxl_stm32_uart_lpdma_tx_completion.c \
	test_dxl_stm32_uart_lpdma_tx_completion.c
IMU_SERVICE_POLICY_TEST := $(BUILD_DIR)/test_imu_service_policy
IMU_SERVICE_POLICY_SOURCES := \
	../App/Src/services/imu_service_policy.c \
	test_imu_service_policy.c
IMU_CONTROL_SERVICE_LIVENESS_TEST := \
	$(BUILD_DIR)/test_imu_control_service_liveness
IMU_CONTROL_SERVICE_LIVENESS_SOURCES := \
	../App/Src/services/imu_control_service_liveness.c \
	test_imu_control_service_liveness.c
IMU_CALIBRATION_ADMISSION_TEST := \
	$(BUILD_DIR)/test_imu_calibration_admission
IMU_CALIBRATION_ADMISSION_SOURCES := \
	../App/Src/services/imu_calibration_admission.c \
	$(REPO_ROOT)/libs/imu_calibration/src/imu_accel_calibration.c \
	$(REPO_ROOT)/libs/imu_calibration/src/imu_gyro_calibration.c \
	test_imu_calibration_admission.c
IMU_CALIBRATION_PERSISTENCE_POLICY_TEST := \
	$(BUILD_DIR)/test_imu_calibration_persistence_policy
IMU_CALIBRATION_PERSISTENCE_POLICY_SOURCES := \
	../App/Src/services/imu_calibration_persistence_policy.c \
	test_imu_calibration_persistence_policy.c
IMU_MOUNT_ALIGNMENT_CAPTURE_TEST := \
	$(BUILD_DIR)/test_imu_mount_alignment_capture
IMU_MOUNT_ALIGNMENT_CAPTURE_SOURCES := \
	../App/Src/services/imu_mount_alignment_capture.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_frame.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_mount_alignment.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_stationary.c \
	test_imu_mount_alignment_capture.c
IMU_MOUNT_ALIGNMENT_POLICY_TEST := \
	$(BUILD_DIR)/test_imu_mount_alignment_policy
IMU_MOUNT_ALIGNMENT_POLICY_SOURCES := \
	../App/Src/services/imu_mount_alignment_policy.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_frame.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_mount_alignment.c \
	test_imu_mount_alignment_policy.c
IMU_PRECISION_LEVEL_SERVICE_TEST := \
	$(BUILD_DIR)/test_imu_precision_level_service
IMU_PRECISION_LEVEL_SERVICE_SOURCES := \
	../App/Src/services/imu_precision_level_service.c \
	../App/Src/services/imu_mount_alignment_capture.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_frame.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_mount_alignment.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_precision_level.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_stationary.c \
	test_imu_precision_level_service.c
IMU_PRECISION_LEVEL_SERVICE_FUZZ := \
	$(BUILD_DIR)/fuzz_imu_precision_level_service
IMU_PRECISION_LEVEL_SERVICE_FUZZ_SOURCES := \
	../App/Src/services/imu_precision_level_service.c \
	../App/Src/services/imu_mount_alignment_capture.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_frame.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_mount_alignment.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_precision_level.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_stationary.c \
	fuzz_imu_precision_level_service.c
IMU_PIPELINE_COORDINATOR_TEST := \
	$(BUILD_DIR)/test_imu_pipeline_coordinator
IMU_PIPELINE_COORDINATOR_SOURCES := \
	../App/Src/services/imu_pipeline_coordinator.c \
	../App/Src/services/imu_service_policy.c \
	$(REPO_ROOT)/libs/imu_pipeline/src/imu_pipeline.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_confidence.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_fifo_batch.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_filter.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_frame.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_health.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_preintegration.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_profile.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_stationary.c \
	$(REPO_ROOT)/libs/imu_core/src/imu_core_time.c \
	$(REPO_ROOT)/libs/imu_vqf/src/imu_vqf.c \
	test_imu_pipeline_coordinator.c
IMU_VQF_BUILD_CONFIG_TEST := \
	$(BUILD_DIR)/test_imu_vqf_build_config
IMU_VQF_BUILD_CONFIG_SOURCES := \
	test_imu_vqf_build_config.c
MIXED_READ_TEST := $(BUILD_DIR)/test_icm_mixed_read
MIXED_READ_SOURCES := test_icm_mixed_read.c ../App/Src/control_table/icm_mixed_read.c \
    $(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_ct_snapshot.c \
    $(REPO_ROOT)/libs/dxl_slave/src/dxl_control_table.c
TESTS := $(MIXED_READ_TEST) $(FAST_PACKET_TEST) \
	$(FATAL_STOP_TEST) \
	$(PUBLIC_CONTRACT_TEST) \
	$(PERSIST_TEST) \
	$(HANDOFF_LAYOUT_TEST) $(DEBUG_ARM_TEST) \
	$(LPDMA_TX_COMPLETION_TEST) \
	$(IMU_SERVICE_POLICY_TEST) $(IMU_CONTROL_SERVICE_LIVENESS_TEST) \
	$(IMU_CALIBRATION_ADMISSION_TEST) \
	$(IMU_CALIBRATION_PERSISTENCE_POLICY_TEST) \
	$(IMU_MOUNT_ALIGNMENT_CAPTURE_TEST) \
	$(IMU_MOUNT_ALIGNMENT_POLICY_TEST) \
	$(IMU_PRECISION_LEVEL_SERVICE_TEST) \
	$(IMU_PIPELINE_COORDINATOR_TEST) \
	$(IMU_VQF_BUILD_CONFIG_TEST)

.PHONY: all test test-imu-control-service-liveness sanitize \
	fuzz-precision-level-smoke fuzz-precision-level-hour clean

all: test

.PHONY: test-calibration-backup
test-calibration-backup: $(CAL_BACKUP_TEST)
	$(CAL_BACKUP_TEST)

$(CAL_BACKUP_TEST): $(CAL_BACKUP_SOURCES) | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/retained_storage/include -DICM_PERSIST_DEDICATED_BACKUP=1 $(CFLAGS) $^ $(LDLIBS) -o $@

$(BUILD_DIR):
	mkdir -p $@

$(FAST_PACKET_TEST): $(FAST_PACKET_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@

$(MIXED_READ_TEST): $(MIXED_READ_SOURCES) ../App/Inc/control_table/icm_mixed_read.h ../App/Inc/control_table/icm_indirect_read_plan.h | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/dxl_slave/include -DCYCLO_CT_DIRECT_READ_SPANS=1 $(CFLAGS) $(MIXED_READ_SOURCES) $(LDLIBS) -o $@

$(FATAL_STOP_TEST): $(FATAL_STOP_SOURCES) ../App/Inc/services/icm_fatal_stop.h fault_fakes/main.h | $(BUILD_DIR)
	$(CC) -Ifault_fakes $(CPPFLAGS) $(CFLAGS) $(FATAL_STOP_SOURCES) $(LDLIBS) -o $@

$(PUBLIC_CONTRACT_TEST): $(PUBLIC_CONTRACT_SOURCES) ../App/Inc/control_table/icm_dxl_ct.h | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) $(CFLAGS) $(PUBLIC_CONTRACT_SOURCES) $(LDLIBS) -o $@

$(FIFO_TRACE_TEST): test_imu_fifo_trace.c ../App/Src/services/imu_fifo_trace.c \
                    ../App/Inc/services/imu_fifo_trace.h ../App/Inc/control_table/icm_dxl_ct.h \
                    $(REPO_ROOT)/libs/stm32_spi_lpdma/include/stm32_spi_lpdma_profile.h | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/icm426xx_imu/test/fakes \
		-I$(REPO_ROOT)/libs/stm32_spi_lpdma/include $(CFLAGS) $(filter %.c,$^) $(LDLIBS) -o $@

$(DIAGNOSTIC_SNAPSHOT_TEST) $(DIAGNOSTIC_SNAPSHOT_DEBUG_TEST): $(DIAGNOSTIC_SNAPSHOT_SOURCES) ../App/Inc/control_table/icm_realtime_snapshot.h ../App/Inc/control_table/icm_dxl_ct.h | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/dxl_slave/include \
		$(CFLAGS) $(if $(filter $(DIAGNOSTIC_SNAPSHOT_DEBUG_TEST),$@),-DICM_CT_DEBUG_DIAGNOSTICS=1,) \
		-ffunction-sections -fdata-sections $(DIAGNOSTIC_SNAPSHOT_SOURCES) \
		-Wl,--gc-sections $(LDLIBS) -o $@

$(PERSIST_TEST): $(PERSIST_SOURCES) | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) $(CFLAGS) \
		$^ $(LDLIBS) -o $@

$(HANDOFF_LAYOUT_TEST): $(HANDOFF_LAYOUT_SOURCES) ../App/Inc/control_table/icm_dxl_ct.h | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) \
		-DICM_HANDOFF_DIAGNOSTICS=1 \
		-DICM_CT_DEBUG_DIAGNOSTICS=0 \
		$(HANDOFF_LAYOUT_SOURCES) $(LDLIBS) -o $@

$(DEBUG_ARM_TEST): $(DEBUG_ARM_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) \
		-DIMU_DEBUG_ARM_HOST_TEST=1 \
		$^ $(LDLIBS) -o $@

$(LPDMA_TX_COMPLETION_TEST): $(LPDMA_TX_COMPLETION_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@

$(IMU_SERVICE_POLICY_TEST): $(IMU_SERVICE_POLICY_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@

$(IMU_CONTROL_SERVICE_LIVENESS_TEST): \
		$(IMU_CONTROL_SERVICE_LIVENESS_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@

test-imu-control-service-liveness: $(IMU_CONTROL_SERVICE_LIVENESS_TEST)
	$(IMU_CONTROL_SERVICE_LIVENESS_TEST)

$(IMU_CALIBRATION_ADMISSION_TEST): \
		$(IMU_CALIBRATION_ADMISSION_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) \
		-Wshadow -Wconversion -fno-fast-math -ffp-contract=off \
		$^ $(LDLIBS) -o $@

$(IMU_CALIBRATION_PERSISTENCE_POLICY_TEST): \
		$(IMU_CALIBRATION_PERSISTENCE_POLICY_SOURCES) | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) $(CFLAGS) \
		-Wshadow -Wconversion \
		$^ $(LDLIBS) -o $@

$(IMU_MOUNT_ALIGNMENT_CAPTURE_TEST): \
		$(IMU_MOUNT_ALIGNMENT_CAPTURE_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) \
		-Wshadow -Wconversion -fno-fast-math -ffp-contract=off \
		$^ $(LDLIBS) -o $@

$(IMU_MOUNT_ALIGNMENT_POLICY_TEST): \
		$(IMU_MOUNT_ALIGNMENT_POLICY_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) \
		-Wshadow -Wconversion \
		$^ $(LDLIBS) -o $@

$(IMU_PRECISION_LEVEL_SERVICE_TEST): \
		$(IMU_PRECISION_LEVEL_SERVICE_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) \
		-Wshadow -Wconversion -fno-fast-math -ffp-contract=off \
		$^ $(LDLIBS) -o $@

$(IMU_PRECISION_LEVEL_SERVICE_FUZZ): \
		$(IMU_PRECISION_LEVEL_SERVICE_FUZZ_SOURCES) | $(BUILD_DIR)
	$(FUZZ_CC) $(CPPFLAGS) -std=c11 -O1 -g \
		-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion \
		-fno-fast-math -ffp-contract=off -fno-omit-frame-pointer \
		-fsanitize=fuzzer,address,undefined -fno-sanitize-recover=undefined $(SANITIZE_NO_PIE_CFLAGS) \
		$^ $(SANITIZE_NO_PIE_LDFLAGS) -lm -o $@

fuzz-precision-level-smoke: $(IMU_PRECISION_LEVEL_SERVICE_FUZZ)
	$< -runs=$(FUZZ_RUNS) -max_len=512 -artifact_prefix=$(BUILD_DIR)/

fuzz-precision-level-hour: $(IMU_PRECISION_LEVEL_SERVICE_FUZZ)
	$< -max_total_time=$(FUZZ_SECONDS) -max_len=512 -artifact_prefix=$(BUILD_DIR)/

$(IMU_PIPELINE_COORDINATOR_TEST): \
		$(IMU_PIPELINE_COORDINATOR_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) \
		-DIMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ=$(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ) \
		-Wshadow -Wconversion -fno-fast-math -ffp-contract=off \
		$^ $(LDLIBS) -o $@

$(IMU_VQF_BUILD_CONFIG_TEST): \
		$(IMU_VQF_BUILD_CONFIG_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) \
		-Wshadow -Wconversion -fno-fast-math -ffp-contract=off \
		$^ $(LDLIBS) -o $@

SENSOR_CLOCK_TEST := $(BUILD_DIR)/test_icm_sensor_clock
SAMPLE_FRAME_TEST := $(BUILD_DIR)/test_icm_sample_frame
SAMPLE_FRAME_BYPASS_TEST := $(BUILD_DIR)/test_icm_sample_frame_bypass
$(SAMPLE_FRAME_TEST): BYPASS := 0
$(SAMPLE_FRAME_BYPASS_TEST): BYPASS := 1
$(SAMPLE_FRAME_TEST) $(SAMPLE_FRAME_BYPASS_TEST): test_icm_sample_frame.c \
		../App/Src/services/icm_sample_frame.c ../App/Inc/services/icm_sample_frame.h \
		$(filter-out test_imu_mount_alignment_policy.c,$(IMU_MOUNT_ALIGNMENT_POLICY_SOURCES)) \
		$(REPO_ROOT)/libs/imu_frontend/src/imu_frontend.c \
		$(REPO_ROOT)/libs/icm426xx_imu/src/icm42688_fifo_codec.c \
		$(REPO_ROOT)/libs/imu_calibration/src/imu_gyro_calibration.c \
		$(REPO_ROOT)/libs/imu_calibration/src/imu_accel_calibration.c | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/icm426xx_imu/test/fakes \
		-I$(REPO_ROOT)/libs/imu_frontend/include -DICM_MOUNT_ALIGNMENT_AB_BYPASS=$(BYPASS) \
		$(CFLAGS) -fno-fast-math -ffp-contract=off $(filter %.c,$^) $(LDLIBS) -o $@

SAMPLE_EVIDENCE_TEST := $(BUILD_DIR)/test_icm_sample_evidence
$(SAMPLE_EVIDENCE_TEST): test_icm_sample_evidence.c \
		../App/Src/services/icm_sample_evidence.c ../App/Src/services/imu_service_policy.c \
		../App/Inc/services/icm_sample_evidence.h ../App/Inc/services/imu_service_policy.h \
		$(REPO_ROOT)/libs/icm426xx_imu/include/icm42670p.h | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/icm426xx_imu/test/fakes \
		$(CFLAGS) $(filter %.c,$^) $(LDLIBS) -o $@

SAMPLE_CALIBRATION_TEST := $(BUILD_DIR)/test_icm_sample_calibration
SAMPLE_CALIBRATION_SOURCES := test_icm_sample_calibration.c \
	../App/Src/services/icm_sample_calibration.c \
	$(filter-out test_imu_calibration_admission.c,$(IMU_CALIBRATION_ADMISSION_SOURCES))
$(SAMPLE_CALIBRATION_TEST): $(SAMPLE_CALIBRATION_SOURCES) \
	../App/Inc/services/icm_sample_calibration.h ../App/Inc/services/imu_calibration_admission.h \
	../App/Inc/control_table/icm_dxl_ct.h | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/icm426xx_imu/test/fakes \
		$(CFLAGS) -Wshadow -Wconversion -fno-fast-math -ffp-contract=off \
		$(SAMPLE_CALIBRATION_SOURCES) $(LDLIBS) -o $@

WRITE_POLICY_TEST := $(BUILD_DIR)/test_icm_write_policy
WRITE_POLICY_BYPASS_TEST := $(BUILD_DIR)/test_icm_write_policy_bypass
WRITE_POLICY_SOURCES := test_icm_write_policy.c \
	../App/Src/control_table/icm_write_policy.c ../App/Src/services/imu_service_policy.c \
	$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_dxl_indirect.c \
	$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_dxl_baud.c \
	$(REPO_ROOT)/libs/dxl_slave/src/dxl_control_table.c

$(WRITE_POLICY_TEST): WRITE_POLICY_FLAGS := -DICM_MOUNT_ALIGNMENT_WORKFLOW=1
$(WRITE_POLICY_BYPASS_TEST): WRITE_POLICY_FLAGS := -DICM_MOUNT_ALIGNMENT_WORKFLOW=0
$(WRITE_POLICY_TEST) $(WRITE_POLICY_BYPASS_TEST): $(WRITE_POLICY_SOURCES) \
	../App/Inc/control_table/icm_write_policy.h ../App/Inc/control_table/icm_dxl_ct.h | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/dxl_slave/include \
		$(WRITE_POLICY_FLAGS) $(CFLAGS) $(WRITE_POLICY_SOURCES) $(LDLIBS) -o $@

REALTIME_PACK_TEST := $(BUILD_DIR)/test_icm_realtime_pack
REALTIME_PACK_SOURCES := test_icm_realtime_pack.c \
	../App/Src/control_table/icm_realtime_pack.c \
	../App/Src/control_table/icm_imu_public_contract.c \
	../App/Src/control_table/icm_raw_snapshot.c
$(REALTIME_PACK_TEST): $(REALTIME_PACK_SOURCES) ../App/Inc/control_table/icm_realtime_pack.h \
	../App/Inc/control_table/icm_realtime_snapshot.h ../App/Inc/control_table/icm_dxl_ct.h \
	../App/Inc/control_table/icm_imu_public_contract.h ../App/Inc/control_table/icm_raw_snapshot.h \
	../App/Inc/services/imu_profile.h | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/dxl_slave/include \
		-I$(REPO_ROOT)/libs/icm426xx_imu/test/fakes \
		$(CFLAGS) $(REALTIME_PACK_SOURCES) $(LDLIBS) -o $@

RAW_SNAPSHOT_TEST := $(BUILD_DIR)/test_icm_raw_snapshot
$(RAW_SNAPSHOT_TEST): test_icm_raw_snapshot.c ../App/Src/control_table/icm_raw_snapshot.c | $(BUILD_DIR)
	$(CC) -I$(REPO_ROOT)/libs/icm426xx_imu/include -I$(REPO_ROOT)/libs/icm426xx_imu/test/fakes $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@
$(SENSOR_CLOCK_TEST): test_icm_sensor_clock.c ../App/Src/services/icm_sensor_clock.c ../App/Inc/services/icm_sensor_clock.h clock_fakes/main.h clock_fakes/stm32_system.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iclock_fakes -I../App/Inc/services test_icm_sensor_clock.c ../App/Src/services/icm_sensor_clock.c $(LDLIBS) -o $@

test: $(TESTS) $(SAMPLE_FRAME_TEST) $(SAMPLE_FRAME_BYPASS_TEST) \
		$(SAMPLE_EVIDENCE_TEST) $(FIFO_TRACE_TEST) $(WRITE_POLICY_TEST) $(WRITE_POLICY_BYPASS_TEST) $(CAL_BACKUP_TEST) $(SENSOR_CLOCK_TEST) $(RAW_SNAPSHOT_TEST) $(REALTIME_PACK_TEST) $(SAMPLE_CALIBRATION_TEST) $(DIAGNOSTIC_SNAPSHOT_TEST) $(DIAGNOSTIC_SNAPSHOT_DEBUG_TEST)
	$(MIXED_READ_TEST)
	$(CAL_BACKUP_TEST)
	$(FIFO_TRACE_TEST)
	$(DIAGNOSTIC_SNAPSHOT_TEST)
	$(DIAGNOSTIC_SNAPSHOT_DEBUG_TEST)
	$(RAW_SNAPSHOT_TEST)
	$(REALTIME_PACK_TEST)
	$(WRITE_POLICY_TEST)
	$(WRITE_POLICY_BYPASS_TEST)
	$(SAMPLE_CALIBRATION_TEST)
	$(SAMPLE_EVIDENCE_TEST)
	$(SAMPLE_FRAME_TEST)
	$(SAMPLE_FRAME_BYPASS_TEST)
	$(SENSOR_CLOCK_TEST)
	$(FATAL_STOP_TEST)
	$(FAST_PACKET_TEST)
	$(PUBLIC_CONTRACT_TEST)
	$(PERSIST_TEST)
	$(HANDOFF_LAYOUT_TEST)
	$(DEBUG_ARM_TEST)
	$(LPDMA_TX_COMPLETION_TEST)
	$(IMU_SERVICE_POLICY_TEST)
	$(IMU_CONTROL_SERVICE_LIVENESS_TEST)
	$(IMU_CALIBRATION_ADMISSION_TEST)
	$(IMU_CALIBRATION_PERSISTENCE_POLICY_TEST)
	$(IMU_MOUNT_ALIGNMENT_CAPTURE_TEST)
	$(IMU_MOUNT_ALIGNMENT_POLICY_TEST)
	$(IMU_PRECISION_LEVEL_SERVICE_TEST)
	$(IMU_PIPELINE_COORDINATOR_TEST)
	$(IMU_VQF_BUILD_CONFIG_TEST)

sanitize:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/sanitize \
		CFLAGS="-O1 -g -std=c11 -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined -fno-omit-frame-pointer $(SANITIZE_NO_PIE_CFLAGS)" \
		LDLIBS="-lm -fsanitize=address,undefined $(SANITIZE_NO_PIE_LDFLAGS)" \
		test

clean:
	rm -rf $(BUILD_DIR)

# PC-only integrated DXL/IMU timeline. All protocol and estimator sources are
# production sources; this target does not invoke firmware/flash recipes.
DXL_IMU_TEST := $(BUILD_DIR)/dxl_imu_harness
DXL_IMU_SLAVE_SOURCE ?= $(REPO_ROOT)/libs/dxl_slave/src/dxl_slave.c
DXL_IMU_POLICY_SOURCE ?= ../App/Src/services/imu_service_policy.c
DXL_IMU_SOURCES := $(filter-out test_imu_pipeline_coordinator.c ../App/Src/services/imu_service_policy.c,$(IMU_PIPELINE_COORDINATOR_SOURCES)) \
	$(DXL_IMU_POLICY_SOURCE) \
	$(REPO_ROOT)/libs/dxl_slave/src/dxl_crc_sw.c \
	$(filter-out %/dxl_slave.c,$(DXL_CORE)) $(DXL_IMU_SLAVE_SOURCE) \
	$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_ct_snapshot.c \
	integration/dxl_imu_harness.c

DXL_IMU_HEADERS := $(wildcard ../App/Inc/control_table/icm_dxl_ct.h \
	../App/Inc/services/imu_pipeline_coordinator.h \
	../App/Inc/services/imu_service_policy.h \
	$(REPO_ROOT)/libs/dxl_slave/include/*.h \
	$(REPO_ROOT)/libs/imu_pipeline/include/*.h \
	$(REPO_ROOT)/libs/imu_core/include/*.h \
	$(REPO_ROOT)/libs/imu_vqf/include/*.h \
	$(REPO_ROOT)/libs/cyclo_firmware_framework/include/cyclo_ct_snapshot.h)

$(DXL_IMU_TEST): CPPFLAGS += -I$(REPO_ROOT)/libs/dxl_slave/src
$(DXL_IMU_TEST): $(REPO_ROOT)/libs/dxl_slave/src/dxl_status_profile.h $(DXL_IMU_SOURCES) $(DXL_IMU_HEADERS) Makefile | $(BUILD_DIR)
	$(CC) $(filter-out -Ifakes,$(CPPFLAGS)) -I$(REPO_ROOT)/libs/dxl_slave/include \
		$(CFLAGS) $(DXL_IMU_EXTRA_CFLAGS) -DDXL_ENABLE_FAST_SYNC_OPT=0 -DDXL_ENABLE_TIMED_SLOT=0 \
		$(DXL_IMU_SOURCES) $(LDLIBS) -o $@

.PHONY: test-dxl-imu
test-dxl-imu: $(DXL_IMU_TEST)
	timeout 30s $(DXL_IMU_TEST) --scenario all

# Keep the integration oracle in the ordinary host suite and sanitizer run.
test: test-dxl-imu

.PHONY: test-dxl-imu-negative-controls test-dxl-imu-sanitize
test-dxl-imu-negative-controls:
	python3 integration/check_negative_controls.py --cc $(CC)

test-dxl-imu-sanitize:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/dxl-imu-sanitize \
		CFLAGS="-O1 -g -std=c11 -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined -fno-omit-frame-pointer $(SANITIZE_NO_PIE_CFLAGS)" \
		LDLIBS="-lm -fsanitize=address,undefined $(SANITIZE_NO_PIE_LDFLAGS)" \
		test-dxl-imu
