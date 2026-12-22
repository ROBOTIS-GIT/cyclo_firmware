TARGET = k1_imu_rev07
.DEFAULT_GOAL := all
.PHONY: print-app-bin
print-app-bin:
	@printf '%s\n' '$(BUILD_DIR)/$(TARGET).bin'
PYTHON ?= python3
SOURCE_TREE_SHA256 ?= unavailable
ifneq ($(SOURCE_TREE_SHA256),unavailable)
SOURCE_HASH_AVAILABLE := 1
else
SOURCE_HASH_AVAILABLE := 0
endif

DEBUG ?= 0
OPT ?= -Os
LTO ?= 1
WARNINGS_AS_ERRORS ?= 0
EXTRA_CFLAGS ?=
IMU_PROFILE ?= production_1k
ifneq ($(IMU_PROFILE),production_1k)
$(error REV07 currently supports production_1k only: 1000 Hz with MCU-generated 32 kHz CLKIN)
endif
BOARD_PROFILE ?= BSS10_A01_E001_REV07
SUPPORTED_BOARD_PROFILES := BSS10_A01_E001_REV07
ifeq ($(strip $(BOARD_PROFILE)),)
$(error BOARD_PROFILE is required; choose one of: $(SUPPORTED_BOARD_PROFILES))
endif
ifneq ($(words $(BOARD_PROFILE)),1)
$(error Unsupported BOARD_PROFILE '$(BOARD_PROFILE)'; choose one of: $(SUPPORTED_BOARD_PROFILES))
endif
ifeq ($(filter $(SUPPORTED_BOARD_PROFILES),$(BOARD_PROFILE)),)
$(error Unsupported BOARD_PROFILE '$(BOARD_PROFILE)'; choose one of: $(SUPPORTED_BOARD_PROFILES))
endif
ICM_IMU_DEBUG_STREAM ?= 0
ifneq ($(ICM_IMU_DEBUG_STREAM),0)
$(error REV07 debug streaming is not ported; use the production_1k application)
endif
ICM_IMU_SCHEDULER_DIAGNOSTICS ?= 0
ICM_DXL_LATENCY_TEST_NO_IMU ?= 0
ICM_DXL_LATENCY_DIAGNOSTICS ?= 0
ifneq ($(filter-out 0,$(ICM_ENABLE_MADGWICK_COMPARATOR)),)
$(error Only the VQF estimator is supported)
endif
ICM_MOUNT_ALIGNMENT_AB_BYPASS ?= 0
IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ ?= 0
ifneq ($(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ),0)
$(error REV07 requires rate-aware VQF for sensor timestamp intervals)
endif
IMU_VQF_FAST_M33 ?= 1
ICM_USE_FAST_MEMORY ?= 1
ICM_MIXED_READ_PLAN ?= 1
ICM_VQF_TAU_ACC_MS ?= 3000
STM32C5_CORDIC_MATH ?= 1
STM32C5_CORDIC_HIL ?= 0
ICM42688_POST_SELF_TEST_SOFT_RESET ?= 0
ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD ?= 0
override ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US := 160000

# REV07 has no raw FIFO recorder role.
ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS ?= 0
ifneq ($(ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS),0)
$(error REV07 does not support characterization observers)
endif

ifeq ($(ICM_IMU_SCHEDULER_DIAGNOSTICS)$(ICM_DXL_LATENCY_DIAGNOSTICS),11)
$(error ICM_IMU_SCHEDULER_DIAGNOSTICS and ICM_DXL_LATENCY_DIAGNOSTICS are mutually exclusive)
endif
ifneq ($(words $(ICM_VQF_TAU_ACC_MS)),1)
$(error ICM_VQF_TAU_ACC_MS must be one positive integer)
endif
ifeq ($(shell printf '%s' '$(ICM_VQF_TAU_ACC_MS)' | grep -Eq '^[1-9][0-9]*$$' && echo valid),)
$(error ICM_VQF_TAU_ACC_MS must be one positive integer)
endif
ifeq ($(STM32C5_CORDIC_HIL),1)
ifneq ($(STM32C5_CORDIC_MATH),1)
$(error STM32C5_CORDIC_HIL=1 requires STM32C5_CORDIC_MATH=1)
endif
ifneq ($(ICM_DXL_LATENCY_TEST_NO_IMU),0)
$(error STM32C5_CORDIC_HIL=1 forbids the DXL latency test mode)
endif
endif
ifeq ($(ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD),1)
ICM42688_GYRO_RINGDOWN_GUARD_EFFECTIVE_REQUESTED_DWELL_US := $(ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US)
else
ICM42688_GYRO_RINGDOWN_GUARD_EFFECTIVE_REQUESTED_DWELL_US := 0
endif

BOARD_PROFILE_ID := 7
BOARD_SENSOR_CLKIN_32KHZ_DEFAULT := 1
BOARD_SUPPORTS_SENSOR_CLKIN_32KHZ := 1
BOARD_SUPPORTS_INT2_FIFO_FULL := 0
BOARD_SENSOR_TO_BODY_TRANSFORM_ID := 0x00020007
BOARD_SENSOR_TO_BODY_TRANSFORM_NAME := REV07_ICM42688_TO_FLU_V2
BOARD_SENSOR_TO_BODY_MATRIX := [[0,0,-1],[-1,0,0],[0,1,0]]
BOARD_SENSOR_TO_BODY_QUALIFICATION := DEFERRED_HW_SIX_FACE

ICM42688_USE_CLKIN_32KHZ ?= $(BOARD_SENSOR_CLKIN_32KHZ_DEFAULT)
ifneq ($(ICM42688_USE_CLKIN_32KHZ),1)
$(error REV07 requires MCU-generated 32 kHz sensor CLKIN; internal clock override is unsupported)
endif
ICM42688_ENABLE_INT2_FIFO_FULL ?= 0

ifneq ($(ICM42688_ENABLE_INT2_FIFO_FULL),0)
$(error REV07 uses ICM-42688-P pin 9 for CLKIN and cannot route INT2)
endif

# REV07 supports only production_1k, validated above.
IMU_PROFILE_ID := 0
IMU_PROFILE_ODR_HZ := 1000
IMU_PROFILE_WATERMARK := 1
IMU_PROFILE_FILTER_HASH := 0xd718aa25
IMU_PROFILE_CONFIG_SHA256 := d718aa25b4483a990529aa6a1cc24fb043f52746b16312ee8638f8c4890bbcdd
IMU_PROFILE_COEFFICIENT_HASH := 0x4f53cda1
IMU_PROFILE_COEFFICIENT_SHA256 := 4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945

ICM42688_ODR_HZ ?= $(IMU_PROFILE_ODR_HZ)
ifneq ($(ICM42688_ODR_HZ),$(IMU_PROFILE_ODR_HZ))
$(error ICM42688_ODR_HZ=$(ICM42688_ODR_HZ) does not match IMU_PROFILE=$(IMU_PROFILE))
endif

# The sensor-authored INT1 edge is the production acquisition anchor.  CLKIN
# makes the ICM sample clock accurate; it does not phase-lock a free-running
# MCU timer to the FIFO sample that the timer happens to service.  Mode 2 stays
# available as an explicitly keyed lab characterization option.
ICM_IMU_CANONICAL_TRIGGER_MODE := 1
ICM_IMU_TRIGGER_MODE ?= $(ICM_IMU_CANONICAL_TRIGGER_MODE)

ifeq ($(words $(ICM_IMU_TRIGGER_MODE)),1)
ifneq ($(filter $(ICM_IMU_TRIGGER_MODE),1 2),$(ICM_IMU_TRIGGER_MODE))
$(error ICM_IMU_TRIGGER_MODE must be 1 (INT1 trigger) or 2 (lab timer trigger))
endif
else
$(error ICM_IMU_TRIGGER_MODE must be 1 (INT1 trigger) or 2 (lab timer trigger))
endif
ICM_LAB_TRIGGER := $(if $(filter 2,$(ICM_IMU_TRIGGER_MODE)),1,0)

BUILD_CLOCK_SUFFIX := -clkin32k$(ICM42688_USE_CLKIN_32KHZ)
BUILD_CANONICAL_VARIANT_SUFFIX := $(BUILD_CLOCK_SUFFIX)-post-self-test-soft-reset$(ICM42688_POST_SELF_TEST_SOFT_RESET)-gyro-ringdown-guard$(ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX :=
ifneq ($(ICM_IMU_TRIGGER_MODE),$(ICM_IMU_CANONICAL_TRIGGER_MODE))
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-trigger-mode$(ICM_IMU_TRIGGER_MODE)
endif
ifneq ($(ICM_DXL_LATENCY_TEST_NO_IMU),0)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-dxl-latency-no-imu$(ICM_DXL_LATENCY_TEST_NO_IMU)
endif
ifeq ($(ICM_MIXED_READ_PLAN),1)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-mixed-read-plan
endif
ifeq ($(IMU_VQF_FAST_M33),1)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-vqf-fast-m33
endif
ifeq ($(ICM_USE_FAST_MEMORY),1)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-fast-memory
endif
ifneq ($(ICM_DXL_LATENCY_DIAGNOSTICS),0)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-dxl-latency-diag$(ICM_DXL_LATENCY_DIAGNOSTICS)
endif
ifneq ($(ICM_IMU_SCHEDULER_DIAGNOSTICS),0)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-imu-scheduler-diag$(ICM_IMU_SCHEDULER_DIAGNOSTICS)
endif
ifneq ($(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ),1)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-fixed-vqf-1khz$(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ)
endif
ifneq ($(ICM_VQF_TAU_ACC_MS),3000)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-vqf-tau-acc-ms$(ICM_VQF_TAU_ACC_MS)
endif
ifneq ($(STM32C5_CORDIC_MATH),1)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-cordic-math$(STM32C5_CORDIC_MATH)
endif
ifneq ($(STM32C5_CORDIC_HIL),0)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-cordic-hil$(STM32C5_CORDIC_HIL)
endif
ifneq ($(ICM_MOUNT_ALIGNMENT_AB_BYPASS),0)
BUILD_NONCANONICAL_BEHAVIOR_SUFFIX := $(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)-mount-bypass$(ICM_MOUNT_ALIGNMENT_AB_BYPASS)
endif
BUILD_VARIANT_SUFFIX := $(BUILD_CANONICAL_VARIANT_SUFFIX)$(BUILD_NONCANONICAL_BEHAVIOR_SUFFIX)
FIFO_TRACE_FLAGS = $(ICM_RUNTIME_DIAGNOSTICS) $(ICM_READ_VIEW_DIAGNOSTICS)
ICM_RUNTIME_DIAGNOSTICS ?= 0
ICM_READ_VIEW_DIAGNOSTICS ?= 0
ICM_DXL_PROFILE_MARKS ?= 0
DXL_STM32_UART_LPDMA_DIAGNOSTICS ?= 0
DXL_FAST_PROFILE_DETAIL ?= 0
DXL_NORMAL_PROFILE_DETAIL ?= 0
ICM_PROFILE_ORIENTATION_LED ?= 0
ICM_IMU_PROFILE_DETAIL ?= 0
ICM_SPI_DMA_PROFILE ?= 0
APP_PROFILE_FLAGS := DEBUG ICM_RUNTIME_DIAGNOSTICS ICM_READ_VIEW_DIAGNOSTICS ICM_DXL_PROFILE_MARKS \
  DXL_STM32_UART_LPDMA_DIAGNOSTICS DXL_FAST_PROFILE_DETAIL DXL_NORMAL_PROFILE_DETAIL \
  ICM_PROFILE_ORIENTATION_LED ICM_IMU_PROFILE_DETAIL ICM_SPI_DMA_PROFILE \
  ICM_DXL_LATENCY_DIAGNOSTICS ICM_IMU_SCHEDULER_DIAGNOSTICS
APP_EXPERIMENT_FLAGS := ICM_DXL_LATENCY_TEST_NO_IMU ICM_MOUNT_ALIGNMENT_AB_BYPASS \
  STM32C5_CORDIC_HIL ICM_LAB_TRIGGER \
  ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD ICM42688_POST_SELF_TEST_SOFT_RESET
APP_OPTION_FLAGS := IMU_VQF_FAST_M33 ICM_MIXED_READ_PLAN ICM_USE_FAST_MEMORY STM32C5_CORDIC_MATH
include ../../app-build.mk
BUILD_DIR ?= build/$(APP_VARIANT)$(BOARD_PROFILE)-$(IMU_PROFILE)-lto$(LTO)-debug$(DEBUG)-imudbg$(ICM_IMU_DEBUG_STREAM)$(BUILD_VARIANT_SUFFIX)
ifneq ($(ICM_IMU_TRIGGER_MODE),$(ICM_IMU_CANONICAL_TRIGGER_MODE))
ifeq ($(findstring -trigger-mode$(ICM_IMU_TRIGGER_MODE),$(BUILD_DIR)),)
$(error noncanonical ICM_IMU_TRIGGER_MODE requires a configuration-keyed BUILD_DIR)
endif
endif
ifeq ($(ICM_MIXED_READ_PLAN),1)
ifeq ($(findstring -mixed-read-plan,$(BUILD_DIR)),)
$(error ICM_MIXED_READ_PLAN=1 requires a configuration-keyed BUILD_DIR)
endif
endif
ifneq ($(ICM_DXL_LATENCY_TEST_NO_IMU),0)
ifeq ($(findstring -dxl-latency-no-imu$(ICM_DXL_LATENCY_TEST_NO_IMU),$(BUILD_DIR)),)
$(error noncanonical ICM_DXL_LATENCY_TEST_NO_IMU requires a configuration-keyed BUILD_DIR)
endif
endif
ifneq ($(ICM_DXL_LATENCY_DIAGNOSTICS),0)
ifeq ($(findstring -dxl-latency-diag$(ICM_DXL_LATENCY_DIAGNOSTICS),$(BUILD_DIR)),)
$(error noncanonical ICM_DXL_LATENCY_DIAGNOSTICS requires a configuration-keyed BUILD_DIR)
endif
endif
ifneq ($(ICM_IMU_SCHEDULER_DIAGNOSTICS),0)
ifeq ($(findstring -imu-scheduler-diag$(ICM_IMU_SCHEDULER_DIAGNOSTICS),$(BUILD_DIR)),)
$(error noncanonical ICM_IMU_SCHEDULER_DIAGNOSTICS requires a configuration-keyed BUILD_DIR)
endif
endif
ifeq ($(IMU_VQF_FAST_M33),1)
ifeq ($(findstring -vqf-fast-m33,$(BUILD_DIR)),)
$(error IMU_VQF_FAST_M33=1 requires a configuration-keyed BUILD_DIR)
endif
endif
ifeq ($(ICM_USE_FAST_MEMORY),1)
ifeq ($(findstring -fast-memory,$(BUILD_DIR)),)
$(error ICM_USE_FAST_MEMORY=1 requires a configuration-keyed BUILD_DIR)
endif
endif
ifneq ($(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ),1)
ifeq ($(findstring -fixed-vqf-1khz$(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ),$(BUILD_DIR)),)
$(error noncanonical IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ requires a configuration-keyed BUILD_DIR)
endif
endif
ifneq ($(ICM_VQF_TAU_ACC_MS),3000)
ifeq ($(findstring -vqf-tau-acc-ms$(ICM_VQF_TAU_ACC_MS),$(BUILD_DIR)),)
$(error noncanonical ICM_VQF_TAU_ACC_MS requires a configuration-keyed BUILD_DIR)
endif
endif
ifneq ($(STM32C5_CORDIC_MATH),1)
ifeq ($(findstring -cordic-math$(STM32C5_CORDIC_MATH),$(BUILD_DIR)),)
$(error noncanonical STM32C5_CORDIC_MATH requires a configuration-keyed BUILD_DIR)
endif
endif
ifneq ($(STM32C5_CORDIC_HIL),0)
ifeq ($(findstring -cordic-hil$(STM32C5_CORDIC_HIL),$(BUILD_DIR)),)
$(error STM32C5_CORDIC_HIL requires a configuration-keyed BUILD_DIR)
endif
endif
ifneq ($(ICM_MOUNT_ALIGNMENT_AB_BYPASS),0)
ifeq ($(findstring -mount-bypass$(ICM_MOUNT_ALIGNMENT_AB_BYPASS),$(BUILD_DIR)),)
$(error ICM_MOUNT_ALIGNMENT_AB_BYPASS requires a configuration-keyed BUILD_DIR)
endif
endif
BUILD_CONFIG_HEADER := $(BUILD_DIR)/effective-build-config.h

REPO_ROOT = ../../..
DXL_SLAVE_DIR = $(REPO_ROOT)/libs/dxl_slave
DXL_STM32_UART_LPDMA_DIR = $(REPO_ROOT)/libs/dxl_stm32_uart_lpdma
STM32_SPI_LPDMA_DIR = $(REPO_ROOT)/libs/stm32_spi_lpdma
STM32_SYSTEM_DIR = $(REPO_ROOT)/libs/stm32_system
CYCLO_FIRMWARE_FRAMEWORK_DIR = $(REPO_ROOT)/libs/cyclo_firmware_framework
STM32_EEPROM_DIR = $(REPO_ROOT)/libs/stm32_eeprom
BOOTLOADER_LIB_DIR = $(REPO_ROOT)/libs/bootloader
IMU_CALIBRATION_DIR = $(REPO_ROOT)/libs/imu_calibration
IMU_FRONTEND_DIR = $(REPO_ROOT)/libs/imu_frontend
ICM426XX_IMU_DIR = $(REPO_ROOT)/libs/icm426xx_imu
CYCLO_STM32_TIMEBASE_DIR = $(REPO_ROOT)/libs/cyclo_stm32_timebase
IMU_CORE_DIR = $(REPO_ROOT)/libs/imu_core
IMU_VQF_DIR = $(REPO_ROOT)/libs/imu_vqf
IMU_PIPELINE_DIR = $(REPO_ROOT)/libs/imu_pipeline
STM32C5_CORDIC_MATH_DIR = $(REPO_ROOT)/libs/stm32_cordic_math

H5_ROOT = $(REPO_ROOT)/platform/stm32h5
H5_DRIVERS = $(REPO_ROOT)/third_party/stm32h5/STM32H5xx_HAL_Driver
H5_CMSIS = $(REPO_ROOT)/third_party/stm32h5/CMSIS

C_SOURCES = \
$(REPO_ROOT)/libs/retained_storage/src/retained_storage.c \
$(REPO_ROOT)/libs/retained_storage/src/factory_data.c \
$(REPO_ROOT)/libs/retained_storage/ports/retained_h562.c \
Core/Src/main.c \
Core/Src/stm32h5xx_it.c \
../platform/syscalls.c \
$(H5_ROOT)/Core/Src/sysmem.c \
../bootloader/App/bootloader/icm_boot_flash.c \
App/Src/bootloader/icm_app_boot_entry.c \
$(if $(filter 1,$(ICM_MIXED_READ_PLAN)),App/Src/control_table/icm_mixed_read.c) \
App/Src/control_table/icm_dxl_realtime.c \
App/Src/control_table/icm_fast_packet.c \
App/Src/control_table/icm_raw_snapshot.c \
App/Src/control_table/icm_realtime_pack.c \
App/Src/control_table/icm_write_policy.c \
App/Src/control_table/icm_imu_public_contract.c \
App/Src/control_table/icm_dxl_uart.c \
App/Src/services/icm_spi_dma.c \
App/Src/services/icm_dxl_capture_timer.c \
App/Src/services/icm_sensor_clock.c \
App/Src/services/icm_fatal_stop.c \
App/Src/services/imu_build_manifest.c \
App/Src/services/imu_service_policy.c \
$(STM32_SPI_LPDMA_DIR)/src/stm32_spi_lpdma.c \
$(STM32_SYSTEM_DIR)/src/stm32_system.c \
$(ICM426XX_IMU_DIR)/src/icm_persist.c \
$(ICM426XX_IMU_DIR)/src/icm42688_fifo_codec.c \
$(ICM426XX_IMU_DIR)/src/icm42688_self_test_core.c \
$(ICM426XX_IMU_DIR)/src/icm42688_self_test_runtime.c \
App/Src/control_table/icm_stm32_eeprom_port.c \
$(ICM426XX_IMU_DIR)/src/icm42670p.c \
$(CYCLO_STM32_TIMEBASE_DIR)/src/cyclo_stm32_timebase.c \
$(addprefix $(DXL_SLAVE_DIR)/src/,$(file <$(DXL_SLAVE_DIR)/sources.txt)) \
$(DXL_SLAVE_DIR)/src/dxl_crc_sw.c \
$(DXL_STM32_UART_LPDMA_DIR)/src/dxl_stm32_uart_lpdma_tx_completion.c \
$(DXL_STM32_UART_LPDMA_DIR)/src/dxl_stm32_uart_lpdma.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_dxl_baud.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_ct_memory.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_ct_snapshot.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_diag.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_dxl_device.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_runtime.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_boot_policy.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_persist_runtime.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_deferred_notify.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_dxl_indirect.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_dynamic_ct.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_service_event.c \
$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/src/cyclo_status_led.c \
$(STM32_EEPROM_DIR)/src/stm32_eeprom.c \
../platform/rev07_platform.c \
$(H5_ROOT)/Core/Src/system_stm32h5xx.c \
$(H5_DRIVERS)/Src/stm32h5xx_hal.c \
$(H5_DRIVERS)/Src/stm32h5xx_hal_cortex.c \
$(H5_DRIVERS)/Src/stm32h5xx_hal_rcc.c \
$(H5_DRIVERS)/Src/stm32h5xx_hal_rcc_ex.c \
$(H5_DRIVERS)/Src/stm32h5xx_hal_pwr.c \
$(H5_DRIVERS)/Src/stm32h5xx_hal_pwr_ex.c \
$(H5_DRIVERS)/Src/stm32h5xx_hal_flash.c \
$(H5_DRIVERS)/Src/stm32h5xx_hal_flash_ex.c \
$(H5_DRIVERS)/Src/stm32h5xx_hal_gpio.c \
../platform/vendor/stm32h5xx_hal_icache.c

PREFIX = arm-none-eabi-
ifdef GCC_PATH
CC = $(GCC_PATH)/$(PREFIX)gcc
CP = $(GCC_PATH)/$(PREFIX)objcopy
SZ = $(GCC_PATH)/$(PREFIX)size
else
CC = $(PREFIX)gcc
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size
endif
HEX = $(CP) -O ihex
BIN = $(CP) -O binary -S

MCU = -mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard

ICM_CT_DEBUG_DIAGNOSTICS ?= 0
ICM_HANDOFF_DIAGNOSTICS ?= 0
ifneq ($(ICM_HANDOFF_DIAGNOSTICS),0)
$(error REV07 handoff capture is not ported; use the production_1k application)
endif
ifneq ($(ICM_CT_DEBUG_DIAGNOSTICS),0)
$(error Legacy debug firmware is retired. Use the profiles target for timing instrumentation)
endif
ICM_MOUNT_ALIGNMENT_WORKFLOW ?= 1
ifeq ($(ICM_MOUNT_ALIGNMENT_AB_BYPASS),1)
ifneq ($(ICM_MOUNT_ALIGNMENT_WORKFLOW),0)
$(error ICM_MOUNT_ALIGNMENT_AB_BYPASS=1 requires ICM_MOUNT_ALIGNMENT_WORKFLOW=0)
endif
else ifneq ($(ICM_MOUNT_ALIGNMENT_WORKFLOW),1)
$(error Ordinary IMU roles require ICM_MOUNT_ALIGNMENT_WORKFLOW=1)
endif
DXL_FAST_STREAMING_PREFILL_PARAMS ?= 0
DXL_CRC_STM32_HW ?= 1
DXL_CRC_STM32_STRICT_HW ?= 1
# Include Cyclo optimized read/write (0x70) in release and DEBUG images so
# DHI can configure its RAM read/write windows without a special firmware.
DXL_ENABLE_FAST_SYNC_OPT ?= 1
ifneq ($(words $(DXL_ENABLE_FAST_SYNC_OPT)),1)
$(error DXL_ENABLE_FAST_SYNC_OPT must be 0 or 1)
endif
ifneq ($(filter 0 1,$(DXL_ENABLE_FAST_SYNC_OPT)),$(DXL_ENABLE_FAST_SYNC_OPT))
$(error DXL_ENABLE_FAST_SYNC_OPT must be 0 or 1)
endif
# Every ICM release role uses bounded response snooping exclusively. The shared
# library and DEBUG builds keep timed slots; release images remove the unused
# scheduler and explicitly reject attempts to select it.
ifeq ($(DEBUG),0)
ifneq ($(origin DXL_ENABLE_TIMED_SLOT),undefined)
ifneq ($(DXL_ENABLE_TIMED_SLOT),0)
$(error release images require DXL_ENABLE_TIMED_SLOT=0)
endif
endif
override DXL_ENABLE_TIMED_SLOT := 0
else
DXL_ENABLE_TIMED_SLOT ?= 1
endif
ifneq ($(words $(DXL_ENABLE_TIMED_SLOT)),1)
$(error DXL_ENABLE_TIMED_SLOT must be 0 or 1)
endif
ifneq ($(filter 0 1,$(DXL_ENABLE_TIMED_SLOT)),$(DXL_ENABLE_TIMED_SLOT))
$(error DXL_ENABLE_TIMED_SLOT must be 0 or 1)
endif
DXL_MAX_PACKET_SIZE ?= 1024
ifeq ($(DXL_CRC_STM32_HW), 1)
DXL_FAST_SW_CRC_MAX_BYTES ?= 0
else
DXL_FAST_SW_CRC_MAX_BYTES ?= 32
endif
ifneq ($(words $(DXL_CRC_STM32_STRICT_HW)),1)
$(error DXL_CRC_STM32_STRICT_HW must be 0 or 1)
endif
ifneq ($(filter 0 1,$(DXL_CRC_STM32_STRICT_HW)),$(DXL_CRC_STM32_STRICT_HW))
$(error DXL_CRC_STM32_STRICT_HW must be 0 or 1)
endif
ifeq ($(DXL_CRC_STM32_STRICT_HW),1)
ifneq ($(DXL_CRC_STM32_HW),1)
$(error strict hardware CRC policy requires DXL_CRC_STM32_HW=1)
endif
ifneq ($(DXL_FAST_SW_CRC_MAX_BYTES),0)
$(error strict hardware CRC policy forbids software CRC; DXL_FAST_SW_CRC_MAX_BYTES must be 0)
endif
endif
ifeq ($(IMU_PROFILE),production_1k)
ifneq ($(DXL_CRC_STM32_STRICT_HW),1)
$(error IMU_PROFILE=production_1k requires DXL_CRC_STM32_STRICT_HW=1)
endif
endif
ifeq ($(DXL_CRC_STM32_STRICT_HW),1)
# A fail-closed target does not compile the software backend into the link at
# all. The ELF symbol gate independently proves that it did not re-enter.
C_SOURCES := $(filter-out $(DXL_SLAVE_DIR)/src/dxl_crc_sw.c,$(C_SOURCES))
endif
ifeq ($(DXL_CRC_STM32_HW), 1)
C_SOURCES += $(DXL_SLAVE_DIR)/hal/dxl_crc_stm32.c
endif

ifeq ($(ICM_IMU_PROFILE_DETAIL),1)
C_SOURCES += App/Src/services/imu_profile.c
endif
ifeq ($(STM32C5_CORDIC_MATH),1)
C_SOURCES += \
$(STM32C5_CORDIC_MATH_DIR)/src/stm32_cordic_math.c \
$(STM32C5_CORDIC_MATH_DIR)/hal/stm32h5_cordic_math_stm32.c
endif

ifeq ($(STM32C5_CORDIC_HIL),1)
C_SOURCES += \
$(STM32C5_CORDIC_MATH_DIR)/src/stm32c5_cordic_hil.c
endif

C_SOURCES += \
$(IMU_CALIBRATION_DIR)/src/imu_accel_calibration.c \
$(IMU_CALIBRATION_DIR)/src/imu_gyro_calibration.c \
$(IMU_FRONTEND_DIR)/src/imu_frontend.c \
$(IMU_CORE_DIR)/src/imu_core_confidence.c \
$(IMU_CORE_DIR)/src/imu_core_fifo_batch.c \
$(IMU_CORE_DIR)/src/imu_core_filter.c \
$(IMU_CORE_DIR)/src/imu_core_frame.c \
$(IMU_CORE_DIR)/src/imu_core_health.c \
$(IMU_CORE_DIR)/src/imu_core_mount_alignment.c \
$(IMU_CORE_DIR)/src/imu_core_precision_level.c \
$(IMU_CORE_DIR)/src/imu_core_preintegration.c \
$(IMU_CORE_DIR)/src/imu_core_profile.c \
$(IMU_CORE_DIR)/src/imu_core_stationary.c \
$(IMU_CORE_DIR)/src/imu_core_time.c \
$(IMU_VQF_DIR)/src/imu_vqf.c \
$(IMU_PIPELINE_DIR)/src/imu_pipeline.c \
App/Src/services/imu_calibration_admission.c \
App/Src/services/icm_sample_calibration.c \
App/Src/services/icm_sample_evidence.c \
App/Src/services/icm_sample_frame.c \
App/Src/services/imu_calibration_persistence_policy.c \
App/Src/services/imu_control_service_liveness.c \
App/Src/services/imu_mount_alignment_policy.c \
App/Src/services/imu_pipeline_coordinator.c
ifneq ($(filter 1,$(FIFO_TRACE_FLAGS)),)
C_SOURCES += App/Src/services/imu_fifo_gap_trace.c App/Src/services/imu_fifo_trace.c
endif
ifeq ($(ICM_MOUNT_ALIGNMENT_WORKFLOW),1)
C_SOURCES += \
App/Src/services/imu_mount_alignment_capture.c \
App/Src/services/imu_precision_level_service.c
endif
ICM_IMU_PRODUCTION_PIPELINE := 1

# Capture provenance once per make invocation to avoid rescanning VM file shares.
ifeq ($(origin GIT_REVISION),undefined)
GIT_REVISION := $(shell git rev-parse --short=12 HEAD 2>/dev/null || echo unknown)
endif
ifeq ($(origin GIT_DIRTY),undefined)
GIT_DIRTY := $(shell test -n "$$(git status --porcelain --untracked-files=normal 2>/dev/null | head -n 1)" && echo 1 || echo 0)
endif

C_DEFS = \
-DSTM32H562xx \
-DSTM32H5xx \
-DHSE_VALUE=16000000U \
-DICM42688_CLKIN_ALWAYS_ON=0 \
-DICM42688_CLKIN_FREQUENCY_HZ=32000u \
-D_RTE_ \
-DUSE_EXTERNAL_ENV \
-DUSE_FULL_LL_DRIVER \
-DUSE_HAL_DRIVER \
-DUSER_VECT_TAB_ADDRESS \
-DICM_BOARD_PROFILE=$(BOARD_PROFILE_ID) \
-DIMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ=$(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ) \
-DICM_VQF_TAU_ACC_MS=$(ICM_VQF_TAU_ACC_MS) \
-DICM42688_USE_CLKIN_32KHZ=$(ICM42688_USE_CLKIN_32KHZ) \
-DICM42688_ENABLE_INT2_FIFO_FULL=$(ICM42688_ENABLE_INT2_FIFO_FULL) \
-DICM42688_ENABLE_CHARACTERIZATION_OBSERVERS=$(ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS) \
-DDXL_FAST_PROFILE_DETAIL=$(DXL_FAST_PROFILE_DETAIL) \
-DDXL_NORMAL_PROFILE_DETAIL=$(DXL_NORMAL_PROFILE_DETAIL) \
-DICM_CT_DEBUG_DIAGNOSTICS=$(ICM_CT_DEBUG_DIAGNOSTICS) \
-DICM_HANDOFF_DIAGNOSTICS=$(ICM_HANDOFF_DIAGNOSTICS) \
-DICM_MOUNT_ALIGNMENT_WORKFLOW=$(ICM_MOUNT_ALIGNMENT_WORKFLOW) \
-DICM_MOUNT_ALIGNMENT_AB_BYPASS=$(ICM_MOUNT_ALIGNMENT_AB_BYPASS) \
-DICM_DXL_LATENCY_DIAGNOSTICS=$(ICM_DXL_LATENCY_DIAGNOSTICS) \
-DICM_IMU_SCHEDULER_DIAGNOSTICS=$(ICM_IMU_SCHEDULER_DIAGNOSTICS) \
-DSTM32C5_CORDIC_MATH=$(STM32C5_CORDIC_MATH) \
-DSTM32C5_CORDIC_HIL=$(STM32C5_CORDIC_HIL) \
-DICM_DXL_PROFILE_MARKS=$(ICM_DXL_PROFILE_MARKS) \
-DDXL_ENABLE_PROFILE_MARKS=$(ICM_DXL_PROFILE_MARKS) \
-DDXL_STM32_UART_LPDMA_PROFILE_MARKS=$(ICM_DXL_PROFILE_MARKS) \
-DDXL_STM32_UART_LPDMA_DIAGNOSTICS=$(DXL_STM32_UART_LPDMA_DIAGNOSTICS) \
-DDXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS=$(ICM_DXL_LATENCY_DIAGNOSTICS) \
-DDXL_FAST_STREAMING_PREFILL_PARAMS=$(DXL_FAST_STREAMING_PREFILL_PARAMS) \
-DICM_MIXED_READ_PLAN=$(ICM_MIXED_READ_PLAN) \
-DCYCLO_CT_DIRECT_READ_SPANS=1 \
-DDXL_STATUS_PAYLOAD_CHUNK_BYTES=32u \
	-DDXL_ENABLE_FAST_SYNC_OPT=$(DXL_ENABLE_FAST_SYNC_OPT) \
	-DDXL_UART_POLL_TX_COMPLETE=$(DXL_ENABLE_FAST_SYNC_OPT) -DDXL_UART_RX_END_TIMESTAMP=$(DXL_ENABLE_FAST_SYNC_OPT) \
-DDXL_ENABLE_TIMED_SLOT=$(DXL_ENABLE_TIMED_SLOT) \
-DDXL_FAST_SW_CRC_MAX_BYTES=$(DXL_FAST_SW_CRC_MAX_BYTES) \
-DDXL_CRC_STM32_HW=$(DXL_CRC_STM32_HW) \
-DDXL_CRC_STM32_STRICT_HW=$(DXL_CRC_STM32_STRICT_HW) \
-DDXL_MAX_PACKET_SIZE=$(DXL_MAX_PACKET_SIZE) -DDXL_TX_BUFFER_SIZE=DXL_MAX_STUFFED_STATUS_SIZE \
-DICM_PROFILE_ORIENTATION_LED=$(ICM_PROFILE_ORIENTATION_LED) \
		-DICM42688_ENABLE_SELF_TEST=0 \
	-DICM42688_POST_SELF_TEST_SOFT_RESET=$(ICM42688_POST_SELF_TEST_SOFT_RESET) \
	-DICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD=$(ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD) \
	-DICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US=$(ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US)u \
	-DICM42688_ODR_HZ=$(ICM42688_ODR_HZ) \
	-DICM_IMU_PROFILE_ID=$(IMU_PROFILE_ID) \
	-DICM_IMU_FIFO_WATERMARK=$(IMU_PROFILE_WATERMARK) \
	-DICM_CHARACTERIZATION_ONLY=1 \
	-DICM_ATTITUDE_UNQUALIFIED=1 \
	-DICM_BUILD_GIT_REVISION=\"$(GIT_REVISION)\" \
	-DICM_BUILD_GIT_DIRTY=$(GIT_DIRTY) \
	-DICM_BUILD_SOURCE_TREE_SHA256=\"$(SOURCE_TREE_SHA256)\" \
	-DICM_BUILD_SOURCE_HASH_AVAILABLE=$(SOURCE_HASH_AVAILABLE) \
	-DICM_BUILD_LTO=$(LTO) \
	-DICM_BUILD_PROFILE_NAME=\"$(IMU_PROFILE)\" \
	-DICM_PROFILE_CONFIG_HASH=$(IMU_PROFILE_FILTER_HASH) \
	-DICM_PROFILE_CONFIG_SHA256=\"$(IMU_PROFILE_CONFIG_SHA256)\" \
	-DICM_FILTER_COEFFICIENT_HASH=$(IMU_PROFILE_COEFFICIENT_HASH) \
	-DICM_FILTER_COEFFICIENT_SHA256=\"$(IMU_PROFILE_COEFFICIENT_SHA256)\" \
	-DICM_IMU_PROFILE_DETAIL=$(ICM_IMU_PROFILE_DETAIL) \
	-DIMU_PIPELINE_PROFILE_DETAIL=$(ICM_IMU_PROFILE_DETAIL) \
	-DICM_IMU_TRIGGER_MODE=$(ICM_IMU_TRIGGER_MODE) \
	-DICM_DXL_LATENCY_TEST_NO_IMU=$(ICM_DXL_LATENCY_TEST_NO_IMU) \
	-DICM_READ_VIEW_DIAGNOSTICS=$(ICM_READ_VIEW_DIAGNOSTICS) \
	-DICM_RUNTIME_DIAGNOSTICS=$(ICM_RUNTIME_DIAGNOSTICS) \
	-DICM_SPI_DMA_PROFILE=$(ICM_SPI_DMA_PROFILE) \
	-DICM_IMU_DEBUG_STREAM=$(ICM_IMU_DEBUG_STREAM) \
	-DICM_IMU_PRODUCTION_PIPELINE=$(ICM_IMU_PRODUCTION_PIPELINE) \
	-DSTM32_SPI_LPDMA_PROFILE=$(ICM_SPI_DMA_PROFILE) \
	-DVECT_TAB_OFFSET=0x00020000U

C_INCLUDES = \
-I$(REPO_ROOT)/libs/retained_storage/include \
-DICM_PERSIST_DEDICATED_BACKUP=1 \
-ICore/Inc \
	-I../boards/rev07 \
	-IApp/Inc/bootloader \
	-IApp/Inc/control_table \
	-IApp/Inc/services \
-I../platform \
-I../platform/vendor \
-I$(H5_ROOT)/Core/Inc \
-I../bootloader/App/bootloader \
-I$(H5_DRIVERS)/Inc \
-I$(H5_CMSIS)/Device/ST/STM32H5xx/Include \
-I$(H5_CMSIS)/Include \
-I$(BOOTLOADER_LIB_DIR)/include \
-I$(DXL_SLAVE_DIR)/include \
-I$(DXL_STM32_UART_LPDMA_DIR)/include \
-I$(STM32_SPI_LPDMA_DIR)/include \
-I$(STM32_SYSTEM_DIR)/include \
-I$(CYCLO_FIRMWARE_FRAMEWORK_DIR)/include \
-I$(STM32_EEPROM_DIR)/include \
-I$(IMU_CALIBRATION_DIR)/include \
-I$(IMU_FRONTEND_DIR)/include \
-I$(ICM426XX_IMU_DIR)/include \
-I$(IMU_CORE_DIR)/include \
	-I$(IMU_VQF_DIR)/include \
	-I$(IMU_PIPELINE_DIR)/include \
	-I$(CYCLO_STM32_TIMEBASE_DIR)/include \
	-I$(STM32C5_CORDIC_MATH_DIR)/include \
	-I$(STM32C5_CORDIC_MATH_DIR)/src

ifeq ($(IMU_VQF_FAST_M33),1)
C_DEFS += -DIMU_VQF_FAST_M33=1
endif

CFLAGS += $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -Wall -Wextra \
	-fdata-sections -ffunction-sections -fstack-usage -fno-math-errno \
	-fno-fast-math -ffp-contract=off \
	-std=gnu11 -include $(BUILD_CONFIG_HEADER)
ifeq ($(WARNINGS_AS_ERRORS),1)
CFLAGS += -Werror
endif
CFLAGS += $(EXTRA_CFLAGS)
ifeq ($(DEBUG), 1)
CFLAGS += -g -gdwarf-2
endif
ifeq ($(LTO), 1)
CFLAGS += -flto=1 -flto-partition=one
ASSEMBLER_LISTING :=
else
ASSEMBLER_LISTING = -Wa,-a,-ad,-alms=$(BUILD_DIR)/$(notdir $(<:.c=.lst))
endif
EFFECTIVE_CFLAGS := $(strip $(CFLAGS))
CFLAGS += -MMD -MP -MF"$(@:%.o=%.d)"

LDSCRIPT = linker/STM32H562XX_FLASH.ld
LIBS = -lc -lm -lnosys
ifeq ($(ICM_USE_FAST_MEMORY),1)
MEMORY_CPU_FLAGS := $(MCU)
include ../../newlib-memory.mk
endif
LDFLAGS = $(SPEED_MEMORY_OBJECTS) $(MCU) -specs=nano.specs -T$(LDSCRIPT) $(LIBS) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections
ifeq ($(LTO), 1)
LDFLAGS += -flto=1 -flto-partition=one
endif
EFFECTIVE_LDFLAGS := $(strip $(LDFLAGS))
BUILD_CONFIG_TOOL := $(REPO_ROOT)/tools/build_config_manifest.py
BUILD_CONFIG_MANIFEST := $(BUILD_DIR)/build-config.json

.PHONY: all clean profiles profile-production_1k board-profile-tests FORCE_BUILD_CONFIG

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

profiles: profile-production_1k

profile-production_1k:
	$(MAKE) BOARD_PROFILE="$(BOARD_PROFILE)" IMU_PROFILE=production_1k \
		ICM_IMU_TRIGGER_MODE=$(ICM_IMU_CANONICAL_TRIGGER_MODE) \
		ICM_DXL_LATENCY_TEST_NO_IMU=0 \
		ICM_MOUNT_ALIGNMENT_WORKFLOW=1 STM32C5_CORDIC_MATH=1 \
		IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ=0 all

board-profile-tests:
	$(MAKE) -C ../boards/rev07/test test

OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o))) $(BUILD_DIR)/startup_stm32h562xx.o
vpath %.c Core/Src $(sort $(dir $(C_SOURCES)))

FORCE_BUILD_CONFIG:

$(BUILD_CONFIG_MANIFEST): FORCE_BUILD_CONFIG $(BUILD_CONFIG_TOOL) Makefile | $(BUILD_DIR)
	$(PYTHON) $(BUILD_CONFIG_TOOL) \
		--output "$@" \
		--header-output "$(BUILD_CONFIG_HEADER)" \
		--profile "$(IMU_PROFILE)" \
		--board-profile "$(BOARD_PROFILE)" \
		--frame-transform-id "$(BOARD_SENSOR_TO_BODY_TRANSFORM_ID)" \
		--frame-transform-name "$(BOARD_SENSOR_TO_BODY_TRANSFORM_NAME)" \
		--sensor-to-body-matrix "$(BOARD_SENSOR_TO_BODY_MATRIX)" \
		--frame-qualification "$(BOARD_SENSOR_TO_BODY_QUALIFICATION)" \
		--lto "$(LTO)" \
		--debug "$(DEBUG)" \
		--warnings-as-errors "$(WARNINGS_AS_ERRORS)" \
			--handoff-diagnostics "$(ICM_HANDOFF_DIAGNOSTICS)" \
			--mount-alignment-workflow "$(ICM_MOUNT_ALIGNMENT_WORKFLOW)" \
			--mount-alignment-ab-bypass "$(ICM_MOUNT_ALIGNMENT_AB_BYPASS)" \
			--legacy-debug-diagnostics "$(ICM_CT_DEBUG_DIAGNOSTICS)" \
		--imu-debug-stream "$(ICM_IMU_DEBUG_STREAM)" \
		--imu-trigger-mode "$(ICM_IMU_TRIGGER_MODE)" \
		--dxl-latency-test-no-imu "$(ICM_DXL_LATENCY_TEST_NO_IMU)" \
		--dxl-latency-diagnostics "$(ICM_DXL_LATENCY_DIAGNOSTICS)" \
		--dxl-crc-strict-hw "$(DXL_CRC_STM32_STRICT_HW)" \
		--stm32-cordic-math "$(STM32C5_CORDIC_MATH)" \
		--stm32c5-cordic-hil "$(STM32C5_CORDIC_HIL)" \
		--fixed-default-vqf-1khz "$(IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ)" \
		--sensor-clkin-32000hz "$(ICM42688_USE_CLKIN_32KHZ)" \
		--int2-fifo-full "$(ICM42688_ENABLE_INT2_FIFO_FULL)" \
		--post-self-test-soft-reset "$(ICM42688_POST_SELF_TEST_SOFT_RESET)" \
		--characterize-gyro-ringdown-guard "$(ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD)" \
		--gyro-ringdown-guard-requested-dwell-us "$(ICM42688_GYRO_RINGDOWN_GUARD_EFFECTIVE_REQUESTED_DWELL_US)" \
		--git-revision "$(GIT_REVISION)" \
		--git-dirty "$(GIT_DIRTY)" \
		--source-tree-sha256 "$(SOURCE_TREE_SHA256)" \
		--compiler "$(CC)" \
		--objcopy "$(CP)" \
		--size-tool "$(SZ)" \
		--sources "$(strip $(C_SOURCES))" \
		--definitions "$(strip $(C_DEFS))" \
		--includes "$(strip $(C_INCLUDES))" \
		--cflags "$(EFFECTIVE_CFLAGS)" \
		--ldflags "$(EFFECTIVE_LDFLAGS)" \
		--linker-script "$(LDSCRIPT)"

$(BUILD_CONFIG_HEADER): $(BUILD_CONFIG_MANIFEST)
	@test -f "$@"

# Pinned ST non-TrustZone attribute stubs leave their Item argument unused.
$(BUILD_DIR)/stm32h5xx_hal_rcc.o $(BUILD_DIR)/stm32h5xx_hal_pwr.o: CFLAGS += -Wno-unused-parameter

$(BUILD_DIR)/%.o: %.c Makefile $(BUILD_CONFIG_MANIFEST) $(BUILD_CONFIG_HEADER) | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) $(ASSEMBLER_LISTING) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(SPEED_MEMORY_OBJECTS) Makefile $(LDSCRIPT) $(BUILD_CONFIG_MANIFEST)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(HEX) $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(BIN) $< $@

$(BUILD_DIR):
	mkdir -p $@

clean:
	rm -rf $(BUILD_DIR)

flash-swd:
	@echo "ERROR: direct SWD application flashing bypasses bootloader size/CRC metadata." >&2
	@echo "Install $(TARGET).bin through the 115200-baud bootloader verify/commit path." >&2
	@false

-include $(wildcard $(BUILD_DIR)/*.d)

ASM_OBJECT = $(BUILD_DIR)/startup_stm32h562xx.o
$(ASM_OBJECT): $(H5_ROOT)/Core/Startup/startup_stm32h562agix.s | $(BUILD_DIR)
	$(CC) $(MCU) -c -x assembler-with-cpp $< -o $@
