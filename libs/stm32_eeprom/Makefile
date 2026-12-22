CC ?= cc
CFLAGS ?= -std=c99 -Wall -Wextra -Werror -pedantic -Iinclude
BUILD_DIR ?= build
TEST_BIN := $(BUILD_DIR)/test_stm32_eeprom

.PHONY: all test clean

all: test

test: $(TEST_BIN)
	./$(TEST_BIN)

$(BUILD_DIR):
	mkdir -p $@

$(TEST_BIN): src/stm32_eeprom.c test/test_stm32_eeprom.c \
	include/stm32_eeprom.h include/stm32_eeprom_verified.h include/stm32_eeprom_common_keys.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) src/stm32_eeprom.c test/test_stm32_eeprom.c \
		$(LDFLAGS) $(LDLIBS) -o $@

clean:
	rm -rf $(BUILD_DIR)
