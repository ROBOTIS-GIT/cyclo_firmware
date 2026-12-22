CC ?= cc
BUILD_DIR ?= build

CPPFLAGS := \
	-DSTM32C5_CORDIC_MATH_TESTING=1 \
	-Iinclude \
	-Isrc \
	-Itest
CFLAGS := -std=c11 -O2 -g -Wall -Wextra -Werror -Wpedantic -Wshadow \
	-Wconversion -fno-fast-math -ffp-contract=off
LDLIBS := -lm
LDFLAGS ?=
TEST_RUNNER ?=

TEST_BIN := $(BUILD_DIR)/test_stm32_cordic_math
TEST_SOURCES := \
	src/stm32_cordic_math.c \
	test/fake_cordic_port.c \
	test/test_stm32_cordic_math.c

.PHONY: all test sanitize clean

all: test

test: $(TEST_BIN)
	$(TEST_RUNNER) $(TEST_BIN)

$(TEST_BIN): $(TEST_SOURCES) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDFLAGS) $(LDLIBS) -o $@

sanitize: test

$(BUILD_DIR):
	mkdir -p $@

clean:
	rm -rf $(BUILD_DIR)
