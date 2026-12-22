ifneq ($(REV),rev05)
ifneq ($(REV),rev07)
$(error Choose REV=rev05 or REV=rev07)
endif
endif
include ../boards/$(REV)/board.mk
TARGET := $(APP_NAME)
K1_HAT_DETAILED_PROFILING ?= 0
APP_PROFILE_FLAGS := K1_HAT_DETAILED_PROFILING
H5_FMC_EXPERIMENT ?= 0
APP_EXPERIMENT_FLAGS := H5_FMC_EXPERIMENT
include ../../app-build.mk
BUILD_DIR ?= build/$(APP_VARIANT)$(REV)

CC := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE := arm-none-eabi-size
OBJDUMP := arm-none-eabi-objdump
RM := rm -rf

CPU_FLAGS := -mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb
DEFS := -DDXL_TX_BUFFER_SIZE=DXL_MAX_STUFFED_STATUS_SIZE \
  -DDXL_ENABLE_PROFILE_MARKS=$(K1_HAT_DETAILED_PROFILING) \
  -DK1_HAT_DETAILED_PROFILING=$(K1_HAT_DETAILED_PROFILING) -DDEBUG -DUSE_FULL_LL_DRIVER -DUSE_HAL_DRIVER -DSTM32H562xx \
  -DUSE_USBD_COMPOSITE -DUSBD_COMPOSITE_USE_IAD=1 \
  -DUSBD_CMPSIT_ACTIVATE_CDC=1 \
  -DDXL_CRC_STM32_HW=1 -DDXL_CRC_STM32_STRICT_HW=1 -DDXL_FAST_SW_CRC_MAX_BYTES=0 \
  -DDXL_CRC_STM32_CONFIG_HEADER='"stm32h5xx_ll_crc.h"'

ifeq ($(H5_FMC_EXPERIMENT),1)
DEFS += -DH5_FMC_EXPERIMENT=1
endif

ifneq ($(strip $(K1_H5_DEFAULT_IP)),)
DEFS += -DK1_H5_DEFAULT_IP=$(K1_H5_DEFAULT_IP)
endif
ifneq ($(strip $(K1_H5_DEFAULT_GATEWAY)),)
DEFS += -DK1_H5_DEFAULT_GATEWAY=$(K1_H5_DEFAULT_GATEWAY)
endif

INCLUDES := \
  -I../../../libs/retained_storage/include \
  -ICore/Inc -I../common/Core/Inc \
  -I../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Inc \
  -I../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Inc/Legacy \
  -I../../../third_party/stm32h5/CMSIS/Device/ST/STM32H5xx/Include \
  -I../../../third_party/stm32h5/CMSIS/Include \
  -I../common/USB/Core/Inc \
  -I../common/USB/Class/CDC/Inc \
  -I../common/USB/Class/CompositeBuilder/Inc \
  -IEthernet \
  -IEthernet/W5300 \
  -IEthernet/Internet/DHCP \
  -I../../../libs/dxl_slave/include \
  -I../../../libs/stm32_eeprom/include \
  -I../../../libs/bootloader/include \
  -I../../../libs/persistent_fault_log/include \
  -I../../../libs/cyclo_startup_wait/include \
  -I../../../libs/cyclo_foreground_watchdog/include \
  -I../../../libs/cyclo_stm32_timebase/include \
  -I../../../libs/wiznet_async_tx/include \
  -I../../../libs/cyclo_firmware_framework/include

CFLAGS := $(CPU_FLAGS) -std=gnu11 -g3 $(DEFS) $(INCLUDES) -O2 -c \
  -ffunction-sections -fdata-sections -Wall -fstack-usage \
  -MMD -MP --specs=nano.specs
ASFLAGS := $(CPU_FLAGS) -g3 -DDEBUG -c -x assembler-with-cpp -MMD -MP --specs=nano.specs
LDFLAGS := $(CPU_FLAGS) -TSTM32H562AGIX_FLASH.ld --specs=nosys.specs \
  -Wl,-Map=$(BUILD_DIR)/$(TARGET).map -Wl,--gc-sections -static \
  --specs=nano.specs -Wl,--start-group -lc -lm -Wl,--end-group

C_SOURCES := \
  ../../../libs/retained_storage/src/retained_storage.c \
  ../../../libs/retained_storage/src/factory_data.c \
  ../../../libs/retained_storage/ports/retained_h562.c \
  Ethernet/w5300_startup.c \
  Core/Src/adc.c \
  Core/Src/cdc_dxl_bridge.c \
  Core/Src/crc.c \
  Core/Src/hub_settings.c \
  Core/Src/dcache.c \
  Core/Src/dxl_ctbl_bridge.c \
  Core/Src/dxl_hal_vcp.c \
  Core/Src/flash.c \
  Core/Src/fmc.c \
  Core/Src/gpdma.c \
  Core/Src/gpio.c \
  Core/Src/h5_fault_log.c \
  Core/Src/h5_watchdog.c \
  Core/Src/icache.c \
  Core/Src/main.c \
  Core/Src/rtc.c \
  Core/Src/stm32_eeprom_port.c \
  Core/Src/stm32h5xx_hal_msp.c \
  Core/Src/stm32h5xx_it.c \
  ../common/Core/Src/syscalls.c \
  ../../../platform/stm32h5/Core/Src/sysmem.c \
  ../../../platform/stm32h5/Core/Src/system_stm32h5xx.c \
  Core/Src/tim.c \
  Core/Src/usart.c \
  ../common/Core/Src/usb.c \
  Core/Src/vcp.c \
  Core/Src/vcp_dxl_app.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_cortex.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_dma.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_dma_ex.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_exti.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_flash.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_flash_ex.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_gpio.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_nand.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_nor.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_pcd.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_pcd_ex.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_pwr.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_pwr_ex.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_rcc.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_rcc_ex.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_sdram.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_sram.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_adc.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_crc.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_dma.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_exti.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_fmc.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_gpio.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_icache.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_pwr.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_rcc.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_rtc.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_tim.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_usart.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_usb.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_utils.c \
  Ethernet/Internet/DHCP/dhcp.c \
  Ethernet/W5300/w5300.c \
  Ethernet/bridge_engine.c \
  Ethernet/net_app.c \
  Ethernet/service_sock.c \
  Ethernet/service_sock_tx.c \
  Ethernet/socket.c \
  Ethernet/wiznet_async_tx_w5300.c \
  Ethernet/wizchip_conf.c \
  ../common/USB/Class/CDC/Src/usbd_cdc.c \
  Core/Src/usbd_cdc_if.c \
  ../common/USB/Class/CompositeBuilder/Src/usbd_composite_builder.c \
  ../common/USB/Core/Src/usbd_conf.c \
  ../common/USB/Core/Src/usbd_core.c \
  ../common/USB/Core/Src/usbd_ctlreq.c \
  ../common/USB/Core/Src/usbd_desc.c \
  ../common/USB/Core/Src/usbd_ioreq.c \
  ../../../libs/dxl_slave/hal/dxl_crc_stm32.c \
  $(addprefix ../../../libs/dxl_slave/src/,$(file <../../../libs/dxl_slave/sources.txt)) \
  ../../../libs/cyclo_startup_wait/src/cyclo_startup_wait.c \
  ../../../libs/cyclo_foreground_watchdog/src/cyclo_foreground_watchdog.c \
  ../../../libs/cyclo_foreground_watchdog/src/cyclo_iwdg.c \
  ../../../libs/cyclo_stm32_timebase/src/cyclo_stm32_timebase.c \
  ../../../libs/cyclo_firmware_framework/src/cyclo_boot_policy.c \
  ../../../libs/cyclo_firmware_framework/src/cyclo_diag.c \
  ../../../libs/cyclo_firmware_framework/src/cyclo_dma_ring.c \
  ../../../libs/cyclo_firmware_framework/src/cyclo_dxl_baud.c \
  ../../../libs/cyclo_firmware_framework/src/cyclo_dxl_device.c \
  ../../../libs/cyclo_firmware_framework/src/cyclo_persist_runtime.c \
  ../../../libs/cyclo_firmware_framework/src/cyclo_project.c \
  ../../../libs/cyclo_firmware_framework/src/cyclo_runtime.c \
  ../../../libs/persistent_fault_log/src/persistent_fault_log_recovery.c \
  ../../../libs/persistent_fault_log/src/persistent_fault_log.c \
  ../../../libs/wiznet_async_tx/src/wiznet_async_tx.c \
  ../../../libs/stm32_eeprom/src/stm32_eeprom.c

ifeq ($(H5_FMC_EXPERIMENT),1)
C_SOURCES += Ethernet/fmc_experiment.c Ethernet/w5300_fmc_test.c
endif

ifeq ($(K1_HAT_DETAILED_PROFILING),1)
C_SOURCES += Ethernet/bridge_timing_trace.c
endif

K1_HAT_DIRECT_FMC ?= 1
ifeq ($(K1_HAT_DIRECT_FMC),1)
CFLAGS += -DK1_HAT_DIRECT_FMC=1
endif

ASM_SOURCES := ../../../platform/stm32h5/Core/Startup/startup_stm32h562agix.s

obj_name = $(BUILD_DIR)/obj/$(subst /,__,$(subst ..,up,$(basename $(1)))).o
C_OBJS := $(foreach src,$(C_SOURCES),$(call obj_name,$(src)))
ASM_OBJS := $(foreach src,$(ASM_SOURCES),$(call obj_name,$(src)))
MEMORY_CPU_FLAGS := $(CPU_FLAGS)
include ../../newlib-memory.mk
OBJS := $(C_OBJS) $(ASM_OBJS) $(SPEED_MEMORY_OBJECTS)
DEPS := $(C_OBJS:.o=.d) $(ASM_OBJS:.o=.d)
NETWORK_CONFIG_STAMP := $(BUILD_DIR)/.network-defaults

.PHONY: all clean FORCE print-app-bin

all: $(BUILD_DIR)/$(TARGET).bin

print-app-bin:
	@printf '%s\n' '$(BUILD_DIR)/$(TARGET).bin'

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJS) STM32H562AGIX_FLASH.ld
	@mkdir -p $(@D)
	$(CC) -o $@ $(OBJS) $(LDFLAGS)
	$(SIZE) $@
	$(OBJDUMP) -h -S $@ > $(BUILD_DIR)/$(TARGET).list

$(NETWORK_CONFIG_STAMP): FORCE
	@mkdir -p $(@D)
	@printf 'ip=%s\ngateway=%s\n' \
	  '$(strip $(K1_H5_DEFAULT_IP))' \
	  '$(strip $(K1_H5_DEFAULT_GATEWAY))' > $@.tmp
	@if ! cmp -s $@.tmp $@; then mv $@.tmp $@; else rm -f $@.tmp; fi

PROFILE_CONFIG_STAMP := $(BUILD_DIR)/.profiling
$(PROFILE_CONFIG_STAMP): FORCE
	@mkdir -p $(@D)
	@echo $(K1_HAT_DETAILED_PROFILING) $(K1_HAT_DIRECT_FMC) $(H5_FMC_EXPERIMENT) > $@.tmp
	@if ! cmp -s $@.tmp $@; then mv $@.tmp $@; else rm -f $@.tmp; fi

$(C_OBJS): $(PROFILE_CONFIG_STAMP)
$(call obj_name,Core/Src/hub_settings.c): $(NETWORK_CONFIG_STAMP)

$(call obj_name,Core/Src/h5_fault_log.c) \
$(call obj_name,Core/Src/stm32h5xx_it.c) \
$(call obj_name,../../../libs/persistent_fault_log/src/persistent_fault_log.c) \
$(call obj_name,../../../libs/persistent_fault_log/src/persistent_fault_log_recovery.c): CFLAGS += -mgeneral-regs-only

FORCE:

define compile_c_template
$(call obj_name,$(1)): $(1) Makefile ../boards/$(REV)/board.mk
	@mkdir -p $$(@D)
	$$(CC) "$$<" $$(CFLAGS) -MF"$$(@:.o=.d)" -MT"$$@" -o "$$@"
endef

define compile_asm_template
$(call obj_name,$(1)): $(1)
	@mkdir -p $$(@D)
	$$(CC) $$(ASFLAGS) -MF"$$(@:.o=.d)" -MT"$$@" -o "$$@" "$$<"
endef

$(foreach src,$(C_SOURCES),$(eval $(call compile_c_template,$(src))))
$(foreach src,$(ASM_SOURCES),$(eval $(call compile_asm_template,$(src))))

clean:
	$(RM) $(BUILD_DIR)

-include $(DEPS)

$(call obj_name,Core/Src/main.c): CFLAGS += -DK1_HAT_H5_BOARD_ID='"$(APP_ID)"'
