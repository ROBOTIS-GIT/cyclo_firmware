CC ?= cc
AR ?= ar
BUILD_DIR ?= build
CORE_DIR := ../imu_core
VQF_DIR := ../imu_vqf
CPPFLAGS += -Iinclude -I$(CORE_DIR)/include -I$(VQF_DIR)/include
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion \
	-fno-fast-math -ffp-contract=off
LDLIBS += -lm
UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
SANITIZE_PIE_CFLAGS :=
SANITIZE_PIE_LDLIBS :=
else
SANITIZE_PIE_CFLAGS := -fno-pie
SANITIZE_PIE_LDLIBS := -no-pie
endif

SOURCES := src/imu_pipeline.c \
	$(CORE_DIR)/src/imu_core_confidence.c \
	$(CORE_DIR)/src/imu_core_fifo_batch.c \
	$(CORE_DIR)/src/imu_core_filter.c \
	$(CORE_DIR)/src/imu_core_frame.c \
	$(CORE_DIR)/src/imu_core_health.c \
	$(CORE_DIR)/src/imu_core_preintegration.c \
	$(CORE_DIR)/src/imu_core_profile.c \
	$(CORE_DIR)/src/imu_core_stationary.c \
	$(CORE_DIR)/src/imu_core_time.c \
	$(VQF_DIR)/src/imu_vqf.c
TEST := $(BUILD_DIR)/test_imu_pipeline

.PHONY: all test strict strict-clang strict-gcc sanitize coverage clean

all: test

$(BUILD_DIR):
	mkdir -p $@

$(TEST): $(SOURCES) test/test_imu_pipeline.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@

test: $(TEST)
	$(TEST)

sanitize:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/sanitize \
		CFLAGS="-O1 -g -std=c11 -Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion -fno-fast-math -ffp-contract=off -fsanitize=address,undefined -fno-omit-frame-pointer $(SANITIZE_PIE_CFLAGS)" \
		LDLIBS="-lm -fsanitize=address,undefined $(SANITIZE_PIE_LDLIBS)" test

strict: strict-clang strict-gcc

strict-clang:
	$(MAKE) CC=clang BUILD_DIR=$(BUILD_DIR)/strict-clang test

strict-gcc:
	$(MAKE) CC=gcc BUILD_DIR=$(BUILD_DIR)/strict-gcc test

coverage:
	$(MAKE) CC=gcc BUILD_DIR=$(BUILD_DIR)/coverage \
		CFLAGS="-O0 -g -std=c11 -Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion -fno-fast-math -ffp-contract=off --coverage" \
		LDLIBS="-lm --coverage" test

clean:
	rm -rf $(BUILD_DIR)
