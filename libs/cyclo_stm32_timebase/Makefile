CC ?= cc
BUILD_DIR ?= build

CPPFLAGS += -Itest/fakes -Iinclude
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Werror -pedantic
UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
SANITIZE_PIE_CFLAGS :=
SANITIZE_PIE_LDFLAGS :=
else
SANITIZE_PIE_CFLAGS := -fno-pie
SANITIZE_PIE_LDFLAGS := -no-pie
endif

TEST_C5_BIN := $(BUILD_DIR)/test_cyclo_stm32_timebase_c5
TEST_H562_BIN := $(BUILD_DIR)/test_cyclo_stm32_timebase_h562
TEST_SOURCES := \
	src/cyclo_stm32_timebase.c \
	test/test_cyclo_stm32_timebase.c
TEST_SCENARIOS := basic wrap capture large micros-wrap primask fallback running

.PHONY: all test sanitize clean

all: test

$(BUILD_DIR):
	mkdir -p $@

$(TEST_C5_BIN): $(TEST_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) -DSTM32C5xx $(CFLAGS) $^ $(LDFLAGS) -o $@

$(TEST_H562_BIN): $(TEST_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) -DSTM32H562xx $(CFLAGS) $^ $(LDFLAGS) -o $@

test: $(TEST_C5_BIN) $(TEST_H562_BIN)
	@set -eu; \
	for binary in $(TEST_C5_BIN) $(TEST_H562_BIN); do \
	for scenario in $(TEST_SCENARIOS); do \
		$$binary "$$scenario"; \
	done; \
	done

sanitize:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/sanitize \
		CFLAGS="-O1 -g -std=c11 -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined -fno-omit-frame-pointer $(SANITIZE_PIE_CFLAGS)" \
		LDFLAGS="-fsanitize=address,undefined $(SANITIZE_PIE_LDFLAGS)" \
		test

clean:
	rm -rf "$(BUILD_DIR)"
