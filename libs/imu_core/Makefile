CC ?= cc
AR ?= ar
ARFLAGS = rcs

BUILD_DIR ?= build
OBJ_DIR := $(BUILD_DIR)/obj
LIB := $(BUILD_DIR)/libimu_core.a
TEST_BIN := $(BUILD_DIR)/test_imu_core
FUZZ_CC ?= clang
FUZZ_RUNS ?= 1000000
FUZZ_SECONDS ?= 3600
FUZZ_BIN := $(BUILD_DIR)/fuzz_precision_level

WARN_FLAGS := -Wall -Wextra -Werror -Wpedantic -Wshadow \
	-Wstrict-prototypes -Wmissing-prototypes -Wformat=2
OPT_FLAGS ?= -O2
EXTRA_CFLAGS ?=
EXTRA_CPPFLAGS ?=
EXTRA_LDFLAGS ?=

HOST_OS := $(shell uname -s)
SANITIZE_NO_PIE_CFLAGS :=
SANITIZE_NO_PIE_LDFLAGS :=
ifeq ($(HOST_OS),Linux)
SANITIZE_NO_PIE_CFLAGS := -fno-pie
SANITIZE_NO_PIE_LDFLAGS := -no-pie
endif

CPPFLAGS += -Iinclude -Itest $(EXTRA_CPPFLAGS)
CFLAGS += -std=c99 $(WARN_FLAGS) $(OPT_FLAGS) -MMD -MP $(EXTRA_CFLAGS)
LDLIBS += -lm

LIB_NAMES := imu_core_confidence imu_core_fifo_batch imu_core_filter imu_core_frame imu_core_time \
	imu_core_preintegration imu_core_health imu_core_mount_alignment imu_core_precision_level imu_core_profile \
	imu_core_stationary
TEST_NAMES := test_support test_confidence test_fault_sequence test_fifo_batch test_filter \
	test_frame test_time test_preintegration test_health test_mount_alignment test_precision_level test_profile \
	test_stationary test_main
LIB_OBJECTS := $(addprefix $(OBJ_DIR)/,$(addsuffix .o,$(LIB_NAMES)))
TEST_OBJECTS := $(addprefix $(OBJ_DIR)/,$(addsuffix .o,$(TEST_NAMES)))
DEPENDENCIES := $(LIB_OBJECTS:.o=.d) $(TEST_OBJECTS:.o=.d)

all: lib

lib: $(LIB)

$(LIB): $(LIB_OBJECTS) | $(BUILD_DIR)
	$(AR) $(ARFLAGS) $@ $^

$(TEST_BIN): $(TEST_OBJECTS) $(LIB) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(TEST_OBJECTS) $(LIB) \
		$(LDFLAGS) $(EXTRA_LDFLAGS) $(LDLIBS) -o $@

$(OBJ_DIR)/imu_core_%.o: src/imu_core_%.c | $(OBJ_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(OBJ_DIR)/test_%.o: test/test_%.c | $(OBJ_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

$(BUILD_DIR) $(OBJ_DIR):
	mkdir -p $@

test: $(TEST_BIN)
	$(TEST_BIN)

sanitize:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/sanitize \
		OPT_FLAGS="-O1 -g3 -fno-omit-frame-pointer $(SANITIZE_NO_PIE_CFLAGS)" \
		EXTRA_CFLAGS="-fsanitize=address,undefined" \
		EXTRA_LDFLAGS="-fsanitize=address,undefined $(SANITIZE_NO_PIE_LDFLAGS)" test

coverage:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/coverage clean
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/coverage \
		OPT_FLAGS="-O0 -g3" \
		EXTRA_CFLAGS="--coverage" \
		EXTRA_LDFLAGS="--coverage" test

$(FUZZ_BIN): test/fuzz_precision_level.c \
		$(addprefix src/,$(addsuffix .c,$(LIB_NAMES))) | $(BUILD_DIR)
	$(FUZZ_CC) -std=c11 -O1 -g $(WARN_FLAGS) \
		-fsanitize=fuzzer,address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer \
		$(SANITIZE_NO_PIE_CFLAGS) -Iinclude $^ \
		$(SANITIZE_NO_PIE_LDFLAGS) -lm -o $@

fuzz-smoke: $(FUZZ_BIN)
	$< -runs=$(FUZZ_RUNS) -max_len=128 -artifact_prefix=$(BUILD_DIR)/

fuzz-hour: $(FUZZ_BIN)
	$< -max_total_time=$(FUZZ_SECONDS) -max_len=128 -artifact_prefix=$(BUILD_DIR)/

profile-1000:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/profile-1000 \
		EXTRA_CPPFLAGS="-DIMU_CORE_ACQUISITION_HZ=1000" test

profile-2000:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/profile-2000 \
		EXTRA_CPPFLAGS="-DIMU_CORE_ACQUISITION_HZ=2000" test

profile-4000:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/profile-4000 \
		EXTRA_CPPFLAGS="-DIMU_CORE_ACQUISITION_HZ=4000" test

profile-8000:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/profile-8000 \
		EXTRA_CPPFLAGS="-DIMU_CORE_ACQUISITION_HZ=8000" test

profile-matrix: profile-1000 profile-2000 profile-4000 profile-8000

check: test profile-matrix

clean:
	rm -rf $(BUILD_DIR)

-include $(DEPENDENCIES)

.PHONY: all lib test sanitize coverage fuzz-smoke fuzz-hour profile-1000 profile-2000 \
	profile-4000 profile-8000 profile-matrix check clean
