CC ?= gcc
CFLAGS ?= -std=c11 -Wall -Wextra -Werror -O2
LDFLAGS ?=
CPPFLAGS += -Iinclude -I../stm32_eeprom/include -I../cyclo_firmware_framework/include
BUILD_DIR ?= build
TEST_RUNNER ?=

TEST_BIN = $(BUILD_DIR)/test_bootloader

all: test

$(TEST_BIN): test/test_bootloader.c test/sim_flash.h src/bootloader.c src/bootloader_vcp.c \
             ../cyclo_firmware_framework/src/cyclo_dxl_baud.c \
             ../cyclo_firmware_framework/include/cyclo_dxl_baud.h \
             include/bootloader.h include/bootloader_vcp.h include/bootloader_entry.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) $(filter %.c,$^) $(LDFLAGS) -o $@

$(BUILD_DIR):
	mkdir -p $@

test: $(TEST_BIN)
	$(TEST_RUNNER) $(TEST_BIN)

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all test clean
