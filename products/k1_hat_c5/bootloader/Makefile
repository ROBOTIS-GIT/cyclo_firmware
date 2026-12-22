ifeq ($(REV),rev05)
TARGET = k1_hat_c5_bootloader
else ifeq ($(REV),rev07)
TARGET = k1_hat_c5_rev07_bootloader
else
$(error Choose REV=rev05 or REV=rev07)
endif
DEBUG ?= 0
OPT ?= -Os
WARNINGS_AS_ERRORS ?= 0
BOOT_STAY ?= 0
BOOT_ENTRY_TIMEOUT_MS ?= 500
UART_BAUD ?= 115200
OPT_TAG := $(patsubst -%,%,$(OPT))
BUILD_CONFIG_TAG := baud$(UART_BAUD)-stay$(BOOT_STAY)-entrytimeout$(BOOT_ENTRY_TIMEOUT_MS)-debug$(DEBUG)-opt$(OPT_TAG)-wae$(WARNINGS_AS_ERRORS)
BUILD_DIR ?= build/$(REV)/$(BUILD_CONFIG_TAG)
CANONICAL_DIR := build/$(REV)
PYOCD ?= pyocd
PYOCD_TARGET ?= stm32c532ccu6
C5_FLASH_ACR_ADDR ?= 0x40022000
C5_FLASH_ACR_BOOT_VALUE ?= 0x00000101

ifneq ($(WARNINGS_AS_ERRORS),0)
ifneq ($(WARNINGS_AS_ERRORS),1)
$(error WARNINGS_AS_ERRORS must be 0 or 1)
endif
endif

REPO_ROOT = ../../..
STM32_EEPROM_DIR = $(REPO_ROOT)/libs/stm32_eeprom
BOOTLOADER_DIR = $(REPO_ROOT)/libs/bootloader

C5_VENDOR = $(REPO_ROOT)/third_party/stm32c5
C5_DFP = $(C5_VENDOR)/stm32c5xx_dfp
C5_DRIVERS = $(C5_VENDOR)/stm32c5xx_drivers
C5_CMSIS = $(C5_VENDOR)/arch/cmsis/CMSIS/Core/Include

C_SOURCES = \
$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_dxl_baud.c \
../common/fet_startup.c \
Core/Src/main.c \
Core/Src/k1_boot_system.c \
Core/Src/stm32c5xx_it.c \
App/bootloader/hat_boot_flash.c \
App/bootloader/hat_boot_uart.c \
Core/Src/sysmem.c \
Core/Src/syscalls.c \
$(STM32_EEPROM_DIR)/src/stm32_eeprom.c \
$(BOOTLOADER_DIR)/src/bootloader.c \
$(C5_DFP)/Source/startup_stm32c532xx.c \
$(C5_DFP)/Source/Templates/system_stm32c5xx.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal_cortex.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal_dma.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal_flash.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal_flash_itf.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal_gpio.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal_icache.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal_pwr.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal_rcc.c \
$(C5_DRIVERS)/hal/stm32c5xx_hal_uart.c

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

C_DEFS = \
-DSTM32C532xx \
-D_RTE_ \
-DUSE_FULL_LL_DRIVER \
-DUSE_HAL_DRIVER \
-DHAT_BOOTLOADER_ENTRY_TIMEOUT_MS=$(BOOT_ENTRY_TIMEOUT_MS)u \
-DHAT_BOOTLOADER_UART_BAUD=$(UART_BAUD)u

ifeq ($(BOOT_STAY),1)
C_DEFS += -DHAT_BOOTLOADER_FORCE_STAY=1
endif

C_INCLUDES = \
-I$(REPO_ROOT)/libs/cyclo_firmware_framework/include \
-ICore/Inc \
-IApp/bootloader \
-I$(C5_DFP)/Include \
-I$(C5_DRIVERS)/hal \
-I$(C5_DRIVERS)/ll \
-I$(C5_DRIVERS)/templates/common \
-I$(C5_CMSIS) \
-I$(STM32_EEPROM_DIR)/include \
-I$(BOOTLOADER_DIR)/include

CFLAGS += $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -Wall -fdata-sections -ffunction-sections -std=gnu11
ifeq ($(WARNINGS_AS_ERRORS),1)
CFLAGS += -Werror
endif
ifeq ($(DEBUG), 1)
CFLAGS += -g -gdwarf-2
endif
CFLAGS += -MMD -MP -MF"$(@:%.o=%.d)"

LDSCRIPT = STM32C532XX_BOOT_FLASH.ld
LIBS = -lc -lm -lnosys
LDFLAGS = $(MCU) -Wl,--wrap=SystemInit -specs=nano.specs -T$(LDSCRIPT) $(LIBS) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

.PHONY: all publish

all: publish

publish: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin
	@mkdir -p $(CANONICAL_DIR)
	@if [ "$(abspath $(BUILD_DIR))" != "$(abspath $(CANONICAL_DIR))" ]; then \
		cp $(BUILD_DIR)/$(TARGET).elf $(CANONICAL_DIR)/$(TARGET).elf; \
		cp $(BUILD_DIR)/$(TARGET).hex $(CANONICAL_DIR)/$(TARGET).hex; \
		cp $(BUILD_DIR)/$(TARGET).bin $(CANONICAL_DIR)/$(TARGET).bin; \
	fi

OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))

$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) -Wa,-a,-ad,-alms=$(BUILD_DIR)/$(notdir $(<:.c=.lst)) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) Makefile $(LDSCRIPT)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(HEX) $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(BIN) $< $@

$(BUILD_DIR):
	mkdir -p $@

flash-swd: all
	$(PYOCD) flash -t "$(PYOCD_TARGET)" "$(BUILD_DIR)/$(TARGET).bin" --base-address 0x08000000 $(PYOCD_ARGS)
	$(PYOCD) commander -t "$(PYOCD_TARGET)" $(PYOCD_ARGS) -c 'write32 $(C5_FLASH_ACR_ADDR) $(C5_FLASH_ACR_BOOT_VALUE)' -c 'reset' -c 'exit'

clean:
	rm -rf $(BUILD_DIR)

-include $(wildcard $(BUILD_DIR)/*.d)
