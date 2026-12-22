ifneq ($(REV),rev05)
ifneq ($(REV),rev07)
$(error Choose REV=rev05 or REV=rev07)
endif
endif
include ../boards/$(REV)/board.mk
TARGET := $(BOOT_NAME)
DEBUG = 1
OPT = -Os
WARNINGS_AS_ERRORS ?= 0
BOOT_STAY ?= 0
BOOT_ENTRY_TIMEOUT_MS ?= 3000
BOOT_UDP ?= 1
OPT_TAG := $(patsubst -%,%,$(OPT))
BUILD_CONFIG_TAG := stay$(BOOT_STAY)-entrytimeout$(BOOT_ENTRY_TIMEOUT_MS)-debug$(DEBUG)-opt$(OPT_TAG)-wae$(WARNINGS_AS_ERRORS)
BUILD_DIR ?= build/$(REV)/$(BUILD_CONFIG_TAG)
CANONICAL_DIR := build/$(REV)

ifneq ($(WARNINGS_AS_ERRORS),0)
ifneq ($(WARNINGS_AS_ERRORS),1)
$(error WARNINGS_AS_ERRORS must be 0 or 1)
endif
endif

REPO_ROOT = ../../..
HAT_COMMON = ../common
STM32_EEPROM_DIR = $(REPO_ROOT)/libs/stm32_eeprom
BOOTLOADER_DIR = $(REPO_ROOT)/libs/bootloader

C_SOURCES = \
$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_dxl_baud.c \
Core/Src/main.c \
Core/Src/stm32h5xx_it.c \
Core/Src/stm32h5xx_hal_msp.c \
App/bootloader/dynamixel_hub_boot_flash.c \
App/bootloader/usbd_cdc_if.c \
$(HAT_COMMON)/Core/Src/usb.c \
$(HAT_COMMON)/USB/Core/Src/usbd_conf.c \
$(HAT_COMMON)/USB/Core/Src/usbd_core.c \
$(HAT_COMMON)/USB/Core/Src/usbd_ctlreq.c \
$(HAT_COMMON)/USB/Core/Src/usbd_desc.c \
$(HAT_COMMON)/USB/Core/Src/usbd_ioreq.c \
$(HAT_COMMON)/USB/Class/CDC/Src/usbd_cdc.c \
$(HAT_COMMON)/USB/Class/CompositeBuilder/Src/usbd_composite_builder.c \
../../../platform/stm32h5/Core/Src/system_stm32h5xx.c \
../../../platform/stm32h5/Core/Src/sysmem.c \
$(HAT_COMMON)/Core/Src/syscalls.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_cortex.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_dma.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_dma_ex.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_exti.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_flash.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_flash_ex.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_gpio.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_pcd.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_pcd_ex.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_pwr.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_pwr_ex.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_rcc.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_rcc_ex.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_gpio.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_icache.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_utils.c \
../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_usb.c \
$(STM32_EEPROM_DIR)/src/stm32_eeprom.c \
../../../libs/stm32_system/src/stm32_system.c \
$(BOOTLOADER_DIR)/src/bootloader.c \
$(BOOTLOADER_DIR)/src/bootloader_vcp.c

ifeq ($(BOOT_UDP),1)
CANONICAL_DIR := build/$(REV)/udp
BUILD_DIR := $(CANONICAL_DIR)/$(BUILD_CONFIG_TAG)
ETH := ../app/Ethernet
C_SOURCES += App/bootloader/boot_udp.c App/bootloader/boot_udp_session.c ../app/Core/Src/fmc.c \
  $(ETH)/w5300_startup.c $(ETH)/socket.c $(ETH)/W5300/w5300.c $(ETH)/wizchip_conf.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_sram.c \
  ../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Src/stm32h5xx_ll_fmc.c
else ifneq ($(BOOT_UDP),0)
$(error BOOT_UDP must be 0 or 1)
endif

ASM_SOURCES = ../../../platform/stm32h5/Core/Startup/startup_stm32h562agix.s

PREFIX = arm-none-eabi-
ifdef GCC_PATH
CC = $(GCC_PATH)/$(PREFIX)gcc
AS = $(GCC_PATH)/$(PREFIX)gcc -x assembler-with-cpp
CP = $(GCC_PATH)/$(PREFIX)objcopy
SZ = $(GCC_PATH)/$(PREFIX)size
else
CC = $(PREFIX)gcc
AS = $(PREFIX)gcc -x assembler-with-cpp
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size
endif
HEX = $(CP) -O ihex
BIN = $(CP) -O binary -S

CPU = -mcpu=cortex-m33
FPU = -mfpu=fpv5-sp-d16
FLOAT-ABI = -mfloat-abi=hard
MCU = $(CPU) -mthumb $(FPU) $(FLOAT-ABI)

C_DEFS = \
-DUSE_FULL_LL_DRIVER \
-DUSE_HAL_DRIVER \
-DSTM32H5xx \
-DSTM32H562xx \
-DDYNAMIXEL_HUB_BOOTLOADER_BUILD=1 \
-DDYNAMIXEL_HUB_BOOTLOADER_ENTRY_TIMEOUT_MS=$(BOOT_ENTRY_TIMEOUT_MS)u

ifeq ($(BOOT_STAY),1)
C_DEFS += -DDYNAMIXEL_HUB_BOOTLOADER_FORCE_STAY=1
endif

C_INCLUDES = -I../../../libs/stm32_system/include \
-I$(REPO_ROOT)/libs/cyclo_firmware_framework/include \
-ICore/Inc \
-IApp/bootloader \
-I$(HAT_COMMON)/USB/Core/Inc \
-I$(HAT_COMMON)/USB/Class/CDC/Inc \
-I$(HAT_COMMON)/USB/Class/CompositeBuilder/Inc \
-I$(HAT_COMMON)/Core/Inc \
-I../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Inc \
-I../../../third_party/stm32h5/STM32H5xx_HAL_Driver/Inc/Legacy \
-I../../../third_party/stm32h5/CMSIS/Device/ST/STM32H5xx/Include \
-I../../../third_party/stm32h5/CMSIS/Include \
-I$(STM32_EEPROM_DIR)/include \
-I$(BOOTLOADER_DIR)/include

ifeq ($(BOOT_UDP),1)
C_DEFS += -DH5_BOOT_UDP=1
C_INCLUDES += -I../app/Core/Inc -I$(ETH) -I$(ETH)/W5300
endif

ASFLAGS = $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -Wall -fdata-sections -ffunction-sections
CFLAGS += $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -Wall -fdata-sections -ffunction-sections -std=gnu11
ifeq ($(WARNINGS_AS_ERRORS),1)
CFLAGS += -Werror
endif
ifeq ($(DEBUG), 1)
CFLAGS += -g -gdwarf-2
endif
CFLAGS += -MMD -MP -MF"$(@:%.o=%.d)"

LDSCRIPT = STM32H562AGIX_BOOT_FLASH.ld
LIBS = -lc -lm -lnosys
LDFLAGS = $(MCU) -specs=nano.specs -T$(LDSCRIPT) $(LIBS) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

.PHONY: all publish print-boot-bin

all: publish

print-boot-bin:
	@printf '%s\n' '$(CANONICAL_DIR)/$(TARGET).bin'

publish: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin
	@mkdir -p $(CANONICAL_DIR)
	@if [ "$(abspath $(BUILD_DIR))" != "$(abspath $(CANONICAL_DIR))" ]; then \
		cp $(BUILD_DIR)/$(TARGET).elf $(CANONICAL_DIR)/$(TARGET).elf; \
		cp $(BUILD_DIR)/$(TARGET).hex $(CANONICAL_DIR)/$(TARGET).hex; \
		cp $(BUILD_DIR)/$(TARGET).bin $(CANONICAL_DIR)/$(TARGET).bin; \
	fi

OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c Core/Src App/bootloader $(sort $(filter-out Core/Src/ App/bootloader/,$(dir $(C_SOURCES))))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

$(BUILD_DIR)/%.o: %.c Makefile ../boards/$(REV)/board.mk | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) -Wa,-a,-ad,-alms=$(BUILD_DIR)/$(notdir $(<:.c=.lst)) $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile ../boards/$(REV)/board.mk | $(BUILD_DIR)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) Makefile ../boards/$(REV)/board.mk $(LDSCRIPT)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(HEX) $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(BIN) $< $@

$(BUILD_DIR):
	mkdir -p $@

flash: $(BUILD_DIR)/$(TARGET).bin
	dfu-util -a 0 -s 0x08000000:leave -D $<

flash-swd: $(BUILD_DIR)/$(TARGET).bin
	st-flash write $< 0x08000000

clean:
	-rm -fR $(BUILD_DIR)

-include $(wildcard $(BUILD_DIR)/*.d)
