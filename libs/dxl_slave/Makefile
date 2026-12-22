# Dynamixel Slave Library - Makefile
# Simple Makefile for building without CMake

.DEFAULT_GOAL := all

CC ?= gcc
AR ?= ar

# Directories
SRC_DIR = src
INC_DIR = include
HAL_DIR = hal
TEST_DIR = test
EXAMPLE_DIR = examples
BUILD_DIR = build
OBJ_DIR = $(BUILD_DIR)/obj

# Compiler flags
CFLAGS = -Wall -Wextra -Wpedantic -std=c99
CFLAGS += -I$(INC_DIR) -I$(HAL_DIR)
CFLAGS += -MMD -MP
DEBUG_FLAGS = -g -O0 -DDEBUG
RELEASE_FLAGS = -O2 -DNDEBUG

# Default to debug build
CFLAGS += $(DEBUG_FLAGS)

# Source files
LIB_SRCS := $(addprefix $(SRC_DIR)/,$(file <sources.txt)) $(SRC_DIR)/dxl_crc_sw.c

HAL_SRCS = $(HAL_DIR)/dxl_hal_linux.c

TEST_COMMON_SRCS = $(TEST_DIR)/unity.c \
                   $(TEST_DIR)/test_utils.c

# Object files
LIB_OBJS = $(patsubst $(SRC_DIR)/%.c,$(OBJ_DIR)/%.o,$(LIB_SRCS))
HAL_OBJS = $(patsubst $(HAL_DIR)/%.c,$(OBJ_DIR)/%.o,$(HAL_SRCS))
TEST_COMMON_OBJS = $(patsubst $(TEST_DIR)/%.c,$(OBJ_DIR)/%.o,$(TEST_COMMON_SRCS))

# Output files
LIB_NAME = libdxl_slave.a
HAL_LIB_NAME = libdxl_hal_linux.a

# Test executables
TESTS = test_indirect_transactions test_crc test_crc_stm32_nonstrict test_crc_stm32_strict \
        test_crc_stm32_strict_failure \
        test_stuffing test_parser test_instructions test_integration \
        test_large_scale test_fast_engine test_opt_dispatch test_opt_dispatch_production test_fast_sync_opt test_fast_sync_opt_disabled \
        test_timed_slot_disabled test_production_fast_engine

# Also cover the build with both optional protocol extensions disabled.
$(BUILD_DIR)/test_production_fast_engine: $(LIB_SRCS) $(TEST_COMMON_SRCS) $(TEST_DIR)/test_fast_engine.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I$(TEST_DIR) -DDXL_ENABLE_FAST_SYNC_OPT=0 -DDXL_ENABLE_TIMED_SLOT=0 \
	  -DDXL_TX_BUFFER_SIZE=DXL_MAX_STUFFED_STATUS_SIZE $^ $(LDFLAGS) -o $@

# Replay the same requests with profiling compiled out, even with a HAL observer.
$(BUILD_DIR)/test_opt_dispatch_production: $(LIB_SRCS) $(HAL_SRCS) $(TEST_COMMON_SRCS) $(TEST_DIR)/test_opt_dispatch.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I$(TEST_DIR) -DDXL_ENABLE_FAST_SYNC_OPT=1 -DDXL_ENABLE_TIMED_SLOT=0 -DDXL_ENABLE_PROFILE_MARKS=0 $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_fast_sync_opt $(BUILD_DIR)/test_opt_dispatch: $(BUILD_DIR)/%: $(LIB_SRCS) $(HAL_SRCS) $(TEST_COMMON_SRCS) $(TEST_DIR)/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I$(TEST_DIR) -DDXL_ENABLE_FAST_SYNC_OPT=1 -DDXL_ENABLE_TIMED_SLOT=0 $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_indirect_transactions: $(TEST_DIR)/test_indirect_transactions.c $(SRC_DIR)/dxl_control_table.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

# Example executables
EXAMPLES = simple_servo

# Phony targets
.PHONY: all clean test check-fast-sync-opt-disabled-symbols \
	check-timed-slot-disabled-symbols \
	lib examples release debug help

# Default target
all: lib examples

# Create directories
$(OBJ_DIR):
	mkdir -p $(OBJ_DIR)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

# Library
lib: $(BUILD_DIR)/$(LIB_NAME) $(BUILD_DIR)/$(HAL_LIB_NAME)

$(BUILD_DIR)/$(LIB_NAME): $(LIB_OBJS) | $(BUILD_DIR)
	$(AR) rcs $@ $^

$(BUILD_DIR)/$(HAL_LIB_NAME): $(HAL_OBJS) | $(BUILD_DIR)
	$(AR) rcs $@ $^

# Object compilation
$(OBJ_DIR)/%.o: $(SRC_DIR)/%.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(OBJ_DIR)/%.o: $(HAL_DIR)/%.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(OBJ_DIR)/%.o: $(TEST_DIR)/%.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -I$(TEST_DIR) -c $< -o $@

# Test executables
test: examples $(addprefix $(BUILD_DIR)/,$(TESTS)) \
	check-fast-sync-opt-disabled-symbols \
	check-timed-slot-disabled-symbols
	@echo "Running all tests..."
	@for t in $(TESTS); do \
		echo ""; \
		echo "=== Running $$t ==="; \
		$(BUILD_DIR)/$$t || exit 1; \
	done
	@echo ""
	python3 test/test_simple_servo.py $(BUILD_DIR)/simple_servo
	@echo "All tests passed!"

$(BUILD_DIR)/test_crc: $(OBJ_DIR)/test_crc.o $(TEST_COMMON_OBJS) $(LIB_OBJS)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_crc_stm32_strict: \
	$(OBJ_DIR)/test_crc_stm32_strict.o \
	$(OBJ_DIR)/dxl_crc_stm32_strict.o \
	$(OBJ_DIR)/unity.o
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_crc_stm32_nonstrict: \
	$(OBJ_DIR)/test_crc_stm32_nonstrict.o \
	$(OBJ_DIR)/dxl_crc_stm32_nonstrict.o \
	$(OBJ_DIR)/dxl_crc_sw.o \
	$(OBJ_DIR)/unity.o
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_crc_stm32_strict_failure: \
	$(OBJ_DIR)/test_crc_stm32_strict_failure.o \
	$(OBJ_DIR)/dxl_crc_stm32_strict.o \
	$(OBJ_DIR)/unity.o
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(OBJ_DIR)/dxl_crc_stm32_strict.o: $(HAL_DIR)/dxl_crc_stm32.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -I$(TEST_DIR) \
		-DDXL_CRC_STM32_HW=1 -DDXL_CRC_STM32_STRICT_HW=1 \
		-c $< -o $@

$(OBJ_DIR)/dxl_crc_stm32_nonstrict.o: $(HAL_DIR)/dxl_crc_stm32.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -I$(TEST_DIR) \
		-DDXL_CRC_STM32_HW=1 -DDXL_CRC_STM32_STRICT_HW=0 \
		-c $< -o $@

$(BUILD_DIR)/test_stuffing: $(OBJ_DIR)/test_stuffing.o $(TEST_COMMON_OBJS) $(LIB_OBJS)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_parser: $(OBJ_DIR)/test_parser.o $(TEST_COMMON_OBJS) $(LIB_OBJS) $(HAL_OBJS)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_instructions: $(OBJ_DIR)/test_instructions.o $(TEST_COMMON_OBJS) $(LIB_OBJS) $(HAL_OBJS)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_integration: $(OBJ_DIR)/test_integration.o $(TEST_COMMON_OBJS) $(LIB_OBJS) $(HAL_OBJS)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_large_scale: $(OBJ_DIR)/test_large_scale.o $(TEST_COMMON_OBJS) $(LIB_OBJS) $(HAL_OBJS)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_fast_engine: $(OBJ_DIR)/test_fast_engine.o $(TEST_COMMON_OBJS) $(LIB_OBJS)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR)/test_fast_sync_opt_disabled: $(LIB_SRCS) $(HAL_SRCS) $(TEST_COMMON_SRCS) $(TEST_DIR)/test_fast_sync_opt_disabled.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I$(TEST_DIR) -DDXL_ENABLE_FAST_SYNC_OPT=0 $^ $(LDFLAGS) -o $@

check-fast-sync-opt-disabled-symbols: $(BUILD_DIR)/test_fast_sync_opt_disabled
	@if nm "$<" | \
		grep -E 'dxl_handle_fast_sync_opt|dxl_(execute|configure)_optimized|dxl_slave_opt_' >/dev/null; then \
		echo "ERROR: FAST_SYNC_OPT implementation remains in disabled binary" >&2; \
		exit 1; \
	fi

$(BUILD_DIR)/test_timed_slot_disabled: $(LIB_SRCS) $(HAL_SRCS) $(TEST_COMMON_SRCS) $(TEST_DIR)/test_timed_slot_disabled.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I$(TEST_DIR) -DDXL_ENABLE_TIMED_SLOT=0 $^ $(LDFLAGS) -o $@

check-timed-slot-disabled-symbols: $(BUILD_DIR)/test_timed_slot_disabled
	@if nm "$<" | \
		grep -E 'dxl_slave_(timed_deferred_due|timed_deferred_waiting|check_timed_deferred)' >/dev/null; then \
		echo "ERROR: timed-slot implementation remains in disabled binary" >&2; \
		exit 1; \
	fi

$(OBJ_DIR)/test_%.o: $(TEST_DIR)/test_%.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -I$(TEST_DIR) -c $< -o $@

# Examples
examples: $(addprefix $(BUILD_DIR)/,$(EXAMPLES))

$(BUILD_DIR)/simple_servo: $(OBJ_DIR)/simple_servo.o $(LIB_OBJS) $(HAL_OBJS)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(OBJ_DIR)/simple_servo.o: $(EXAMPLE_DIR)/simple_servo.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

# Release build
release: CFLAGS = -Wall -Wextra -Wpedantic -std=c99 -I$(INC_DIR) -I$(HAL_DIR) $(RELEASE_FLAGS)
release: clean all

# Debug build
debug: CFLAGS = -Wall -Wextra -Wpedantic -std=c99 -I$(INC_DIR) -I$(HAL_DIR) $(DEBUG_FLAGS)
debug: clean all

# Clean
clean:
	rm -rf $(BUILD_DIR)

# Help
help:
	@echo "Dynamixel Slave Library Build System"
	@echo ""
	@echo "Usage: make [target]"
	@echo ""
	@echo "Targets:"
	@echo "  all       - Build library and examples (default)"
	@echo "  lib       - Build static libraries only"
	@echo "  test      - Build and run all tests"
	@echo "  examples  - Build example programs"
	@echo "  release   - Build with optimizations"
	@echo "  debug     - Build with debug symbols"
	@echo "  clean     - Remove build artifacts"
	@echo "  help      - Show this help message"

# Compiler-generated header dependencies prevent stale ABI layouts after a
# public HAL/slave header changes.
-include $(wildcard $(OBJ_DIR)/*.d)
