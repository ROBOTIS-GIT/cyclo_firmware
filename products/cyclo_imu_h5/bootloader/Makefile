TARGET = k1_imu_rev07_bootloader
.DEFAULT_GOAL := all
.PHONY: print-boot-bin
print-boot-bin:
	@printf '%s\n' '$(BUILD_DIR)/$(TARGET).bin'
DEBUG ?= 0
OPT ?= -Os
WARNINGS_AS_ERRORS ?= 1
BOOT_STAY ?= 0
BOOT_ENTRY_TIMEOUT_MS ?= 500
UART_BAUD ?= 115200
ifneq ($(UART_BAUD),115200)
$(error UART_BAUD is fixed at 115200 for invariant bootloader recovery)
endif
ifneq ($(words $(BOOT_ENTRY_TIMEOUT_MS)),1)
$(error BOOT_ENTRY_TIMEOUT_MS must be one positive decimal integer)
endif
BOOT_ENTRY_TIMEOUT_NON_DIGITS := $(strip \
	$(subst 0,,$(subst 1,,$(subst 2,,$(subst 3,,$(subst 4,,$(subst 5,,\
	$(subst 6,,$(subst 7,,$(subst 8,,$(subst 9,,$(BOOT_ENTRY_TIMEOUT_MS))))))))))))
ifneq ($(BOOT_ENTRY_TIMEOUT_NON_DIGITS),)
$(error BOOT_ENTRY_TIMEOUT_MS must be one positive decimal integer)
endif
ifeq ($(BOOT_ENTRY_TIMEOUT_MS),0)
$(error BOOT_ENTRY_TIMEOUT_MS must be one positive decimal integer)
endif
ifneq ($(words $(OPT)),1)
$(error OPT must contain exactly one optimization option)
endif
ifeq ($(filter -O0 -O1 -O2 -O3 -Og -Os -Oz,$(OPT)),)
$(error OPT must be one of: -O0 -O1 -O2 -O3 -Og -Os -Oz)
endif
ifneq ($(WARNINGS_AS_ERRORS),0)
ifneq ($(WARNINGS_AS_ERRORS),1)
$(error WARNINGS_AS_ERRORS must be 0 or 1)
endif
endif
OPT_TAG := $(patsubst -%,%,$(OPT))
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

BOARD_PROFILE_ID := 7

BUILD_DIR ?= build/$(BOARD_PROFILE)-baud$(UART_BAUD)-stay$(BOOT_STAY)-entrytimeout$(BOOT_ENTRY_TIMEOUT_MS)-debug$(DEBUG)-opt$(OPT_TAG)-wae$(WARNINGS_AS_ERRORS)
REPO_ROOT = ../../..
STM32_EEPROM_DIR = $(REPO_ROOT)/libs/stm32_eeprom
BOOTLOADER_DIR = $(REPO_ROOT)/libs/bootloader
CYCLO_STM32_TIMEBASE_DIR = $(REPO_ROOT)/libs/cyclo_stm32_timebase
STM32_SYSTEM_DIR = $(REPO_ROOT)/libs/stm32_system

H5_ROOT = $(REPO_ROOT)/platform/stm32h5
H5_DRIVERS = $(REPO_ROOT)/third_party/stm32h5/STM32H5xx_HAL_Driver
H5_CMSIS = $(REPO_ROOT)/third_party/stm32h5/CMSIS

C_SOURCES = \
$(REPO_ROOT)/libs/cyclo_firmware_framework/src/cyclo_dxl_baud.c \
Core/Src/main.c \
Core/Src/stm32h5xx_it.c \
App/bootloader/icm_boot_flash.c \
App/bootloader/icm_boot_settings.c \
App/bootloader/icm_boot_uart.c \
$(H5_ROOT)/Core/Src/sysmem.c \
../platform/syscalls.c \
$(STM32_EEPROM_DIR)/src/stm32_eeprom.c \
$(BOOTLOADER_DIR)/src/bootloader.c \
$(CYCLO_STM32_TIMEBASE_DIR)/src/cyclo_stm32_timebase.c \
$(STM32_SYSTEM_DIR)/src/stm32_system.c \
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

C_DEFS = \
-DSTM32H562xx \
-DSTM32H5xx \
-DHSE_VALUE=16000000U \
-DVECT_TAB_OFFSET=0x00000000U \
-DICM42688_CLKIN_ALWAYS_ON=0 \
-D_RTE_ \
-DUSE_EXTERNAL_ENV \
-DUSE_FULL_LL_DRIVER \
-DUSE_HAL_DRIVER \
-DICM_BOARD_PROFILE=$(BOARD_PROFILE_ID) \
-DICM_BOOTLOADER_ENTRY_TIMEOUT_MS=$(BOOT_ENTRY_TIMEOUT_MS)u \
-DICM_BOOTLOADER_UART_BAUD=$(UART_BAUD)u

ifeq ($(BOOT_STAY),1)
C_DEFS += -DICM_BOOTLOADER_FORCE_STAY=1
endif

C_INCLUDES = \
-I$(REPO_ROOT)/libs/cyclo_firmware_framework/include \
-ICore/Inc \
-IApp/bootloader \
-I../boards/rev07 \
-I../platform \
-I../platform/vendor \
-I$(H5_ROOT)/Core/Inc \
-I$(H5_DRIVERS)/Inc \
-I$(H5_CMSIS)/Device/ST/STM32H5xx/Include \
-I$(H5_CMSIS)/Include \
-I$(STM32_EEPROM_DIR)/include \
-I$(BOOTLOADER_DIR)/include \
-I$(CYCLO_STM32_TIMEBASE_DIR)/include \
-I$(STM32_SYSTEM_DIR)/include

CFLAGS += $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -Wall -Wextra -fdata-sections -ffunction-sections -std=gnu11
ifeq ($(WARNINGS_AS_ERRORS),1)
CFLAGS += -Werror
endif
ifeq ($(DEBUG), 1)
CFLAGS += -g -gdwarf-2
endif
CFLAGS += -MMD -MP -MF"$(@:%.o=%.d)"

# The pinned ST driver leaves privilege selectors unused on non-secure parts.
$(BUILD_DIR)/stm32h5xx_hal_rcc.o $(BUILD_DIR)/stm32h5xx_hal_pwr.o: CFLAGS += -Wno-unused-parameter

LDSCRIPT = STM32H562XX_BOOT_FLASH.ld
LIBS = -lc -lm -lnosys
LDFLAGS = $(MCU) -specs=nano.specs -T$(LDSCRIPT) $(LIBS) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o))) $(BUILD_DIR)/startup_stm32h562xx.o
vpath %.c Core/Src $(sort $(dir $(C_SOURCES)))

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

.PHONY: test test-sanitize

HOST_CC ?= cc
HOST_BUILD_DIR ?= build/host
HOST_TEST_FLAGS = -std=c99 -Wall -Wextra -Werror -pedantic \
	-IApp/bootloader -I$(STM32_EEPROM_DIR)/include
HOST_SANITIZER_FLAGS = -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer
HOST_SANITIZER_PLATFORM_FLAGS =
HOST_SANITIZER_ENV =
ifeq ($(shell uname -s),Linux)
# The pinned Debian image's shared ASan interceptor is incompatible with newer
# host kernels.  Keep the executable non-PIE as well as statically linking the
# sanitizer runtime so ASan's shadow mapping is not randomized into a conflict.
# Leak scanning is disabled because ptrace-based LSan startup is blocked by the
# production container.
HOST_SANITIZER_PLATFORM_FLAGS += -fno-pie -no-pie
ifneq ($(findstring clang,$(shell $(HOST_CC) --version 2>/dev/null | head -n 1)),)
HOST_SANITIZER_PLATFORM_FLAGS += -static-libsan
else
HOST_SANITIZER_PLATFORM_FLAGS += -static-libasan
endif
HOST_SANITIZER_ENV = ASAN_OPTIONS=detect_leaks=0:abort_on_error=1
endif
HOST_TEST_SOURCES = \
	App/bootloader/icm_boot_settings.c \
	test/test_icm_boot_settings.c
HOST_INTEGRATION_TEST_SOURCES = \
	App/bootloader/icm_boot_settings.c \
	test/test_icm_boot_settings_eeprom.c \
	$(STM32_EEPROM_DIR)/src/stm32_eeprom.c

test: $(HOST_BUILD_DIR)/test_icm_boot_settings \
	$(HOST_BUILD_DIR)/test_icm_boot_settings_eeprom
	./$(HOST_BUILD_DIR)/test_icm_boot_settings
	./$(HOST_BUILD_DIR)/test_icm_boot_settings_eeprom

test-sanitize: $(HOST_BUILD_DIR)/test_icm_boot_settings_sanitize \
	$(HOST_BUILD_DIR)/test_icm_boot_settings_eeprom_sanitize
	$(HOST_SANITIZER_ENV) ./$(HOST_BUILD_DIR)/test_icm_boot_settings_sanitize
	$(HOST_SANITIZER_ENV) ./$(HOST_BUILD_DIR)/test_icm_boot_settings_eeprom_sanitize

$(HOST_BUILD_DIR)/test_icm_boot_settings: $(HOST_TEST_SOURCES) \
	App/bootloader/icm_boot_settings.h $(STM32_EEPROM_DIR)/include/stm32_eeprom.h | $(HOST_BUILD_DIR)
	$(HOST_CC) $(HOST_TEST_FLAGS) $(HOST_TEST_SOURCES) -o $@

$(HOST_BUILD_DIR)/test_icm_boot_settings_eeprom: $(HOST_INTEGRATION_TEST_SOURCES) \
	App/bootloader/icm_boot_settings.h $(STM32_EEPROM_DIR)/include/stm32_eeprom.h \
	$(STM32_EEPROM_DIR)/include/stm32_eeprom_common_keys.h | $(HOST_BUILD_DIR)
	$(HOST_CC) $(HOST_TEST_FLAGS) $(HOST_INTEGRATION_TEST_SOURCES) -o $@

$(HOST_BUILD_DIR)/test_icm_boot_settings_sanitize: $(HOST_TEST_SOURCES) \
	App/bootloader/icm_boot_settings.h $(STM32_EEPROM_DIR)/include/stm32_eeprom.h | $(HOST_BUILD_DIR)
	$(HOST_CC) $(HOST_TEST_FLAGS) $(HOST_SANITIZER_FLAGS) \
		$(HOST_SANITIZER_PLATFORM_FLAGS) \
		$(HOST_TEST_SOURCES) -o $@

$(HOST_BUILD_DIR)/test_icm_boot_settings_eeprom_sanitize: \
	$(HOST_INTEGRATION_TEST_SOURCES) App/bootloader/icm_boot_settings.h \
	$(STM32_EEPROM_DIR)/include/stm32_eeprom.h \
	$(STM32_EEPROM_DIR)/include/stm32_eeprom_common_keys.h | $(HOST_BUILD_DIR)
	$(HOST_CC) $(HOST_TEST_FLAGS) $(HOST_SANITIZER_FLAGS) \
		$(HOST_SANITIZER_PLATFORM_FLAGS) \
		$(HOST_INTEGRATION_TEST_SOURCES) -o $@

$(HOST_BUILD_DIR):
	mkdir -p $@

flash-swd:
	@echo "ERROR: raw bootloader SWD flashing is retired." >&2
	@echo "See docs/updating.md for supported installation paths." >&2
	@false

clean:
	rm -rf $(BUILD_DIR) $(HOST_BUILD_DIR)

-include $(wildcard $(BUILD_DIR)/*.d)

ASM_OBJECT = $(BUILD_DIR)/startup_stm32h562xx.o
$(ASM_OBJECT): $(H5_ROOT)/Core/Startup/startup_stm32h562agix.s | $(BUILD_DIR)
	$(CC) $(MCU) -c -x assembler-with-cpp $< -o $@
