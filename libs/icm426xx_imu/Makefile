CC ?= cc
NM ?= nm
BUILD_DIR ?= build/host
CPPFLAGS += -Iinclude
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Werror -pedantic
LDLIBS += -lm

CODEC_SRC := src/icm42688_fifo_codec.c
CODEC_TEST := $(BUILD_DIR)/test_icm42688_fifo_codec
SELF_TEST_SRC := src/icm42688_self_test_core.c
SELF_TEST_BIN := $(BUILD_DIR)/test_icm42688_self_test_core
SELF_TEST_RUNTIME_SRC := src/icm42688_self_test_core.c \
	src/icm42688_self_test_runtime.c
SELF_TEST_RUNTIME_BIN := $(BUILD_DIR)/test_icm42688_self_test_runtime
DRIVER_SRC := src/icm42670p.c $(CODEC_SRC) $(SELF_TEST_RUNTIME_SRC)
DRIVER_TEST := $(BUILD_DIR)/test_icm42670p_async
DRIVER_POST_RESET_TEST := \
	$(BUILD_DIR)/post-self-test-reset/test_icm42670p_async
DRIVER_GUARD_TEST := \
	$(BUILD_DIR)/gyro-ringdown-guard/test_icm42670p_async
DRIVER_GUARD_POST_RESET_TEST := \
	$(BUILD_DIR)/gyro-ringdown-guard-post-self-test-reset/test_icm42670p_async
DRIVER_RATE_2K_TEST := $(BUILD_DIR)/rate-2k/test_icm42670p_async
DRIVER_RATE_4K_TEST := $(BUILD_DIR)/rate-4k/test_icm42670p_async
DRIVER_RATE_8K_TEST := $(BUILD_DIR)/rate-8k/test_icm42670p_async
DRIVER_CLKIN_TEST := $(BUILD_DIR)/clkin-32k/test_icm42670p_async
DRIVER_ALWAYS_ON_TEST := $(BUILD_DIR)/test_icm42688_always_on_clock
DRIVER_CLKIN_RATE_2K_TEST := \
	$(BUILD_DIR)/clkin-32k-rate-2k/test_icm42670p_async
DRIVER_CLKIN_RATE_4K_TEST := \
	$(BUILD_DIR)/clkin-32k-rate-4k/test_icm42670p_async
DRIVER_CLKIN_RATE_8K_TEST := \
	$(BUILD_DIR)/clkin-32k-rate-8k/test_icm42670p_async
DRIVER_INTERNAL_INT2_TEST := \
	$(BUILD_DIR)/internal-int2/test_icm42670p_async
DRIVER_OBSERVERS_DISABLED_DIR := \
	$(BUILD_DIR)/characterization-observers-disabled
DRIVER_OBSERVERS_DISABLED_OBJECT := \
	$(DRIVER_OBSERVERS_DISABLED_DIR)/icm42670p.o
DRIVER_OBSERVERS_DISABLED_TEST := \
	$(DRIVER_OBSERVERS_DISABLED_DIR)/test_characterization_observers_disabled
DRIVER_HEADERS := include/icm42670p.h include/icm42688_fifo_codec.h \
	include/icm42688_self_test_core.h \
	include/icm42688_self_test_runtime.h \
	test/fakes/main.h ../cyclo_stm32_timebase/include/cyclo_stm32_timebase.h
DRIVER_COMMON_CPPFLAGS := -Itest/fakes -Iinclude \
	-I../cyclo_stm32_timebase/include \
	-DICM42688_ENABLE_SELF_TEST=1
DRIVER_CPPFLAGS := $(DRIVER_COMMON_CPPFLAGS) -DICM42688_ODR_HZ=1000
DRIVER_POST_RESET_CPPFLAGS := $(DRIVER_CPPFLAGS) \
	-DICM42688_POST_SELF_TEST_SOFT_RESET=1
DRIVER_GUARD_CPPFLAGS := $(DRIVER_CPPFLAGS) \
	-DICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD=1 \
	-DICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US=160000
DRIVER_GUARD_POST_RESET_CPPFLAGS := $(DRIVER_GUARD_CPPFLAGS) \
	-DICM42688_POST_SELF_TEST_SOFT_RESET=1
FUZZ_CC ?= clang
FUZZ_RUNS ?= 1000000
FUZZ_SECONDS ?= 3600
FUZZ_BIN := $(BUILD_DIR)/fuzz_icm42688_fifo

.PHONY: all test characterization-observer-gate-test sanitize \
	fuzz-smoke fuzz-hour clean

all: test

test: $(DRIVER_ALWAYS_ON_TEST) $(CODEC_TEST) $(SELF_TEST_BIN) $(SELF_TEST_RUNTIME_BIN) \
		$(DRIVER_TEST) $(DRIVER_POST_RESET_TEST) \
		$(DRIVER_GUARD_TEST) $(DRIVER_GUARD_POST_RESET_TEST) \
		$(DRIVER_RATE_2K_TEST) $(DRIVER_RATE_4K_TEST) \
		$(DRIVER_RATE_8K_TEST) $(DRIVER_CLKIN_TEST) \
		$(DRIVER_CLKIN_RATE_2K_TEST) \
		$(DRIVER_CLKIN_RATE_4K_TEST) \
		$(DRIVER_CLKIN_RATE_8K_TEST) \
		$(DRIVER_INTERNAL_INT2_TEST) \
		characterization-observer-gate-test
	$(DRIVER_ALWAYS_ON_TEST)
	$(CODEC_TEST)
	$(SELF_TEST_BIN)
	$(SELF_TEST_RUNTIME_BIN)
	$(DRIVER_TEST)
	$(DRIVER_POST_RESET_TEST)
	$(DRIVER_GUARD_TEST)
	$(DRIVER_GUARD_POST_RESET_TEST)
	$(DRIVER_RATE_2K_TEST)
	$(DRIVER_RATE_4K_TEST)
	$(DRIVER_RATE_8K_TEST)
	$(DRIVER_CLKIN_TEST)
	$(DRIVER_CLKIN_RATE_2K_TEST)
	$(DRIVER_CLKIN_RATE_4K_TEST)
	$(DRIVER_CLKIN_RATE_8K_TEST)
	$(DRIVER_INTERNAL_INT2_TEST)

$(DRIVER_ALWAYS_ON_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
        test/test_icm42688_always_on_clock.c test/test_icm42670p_async.c | $(BUILD_DIR)
	$(CC) $(DRIVER_CPPFLAGS) -DICM42688_USE_CLKIN_32KHZ=1 \
		-DICM42688_CLKIN_ALWAYS_ON=1 -DICM42688_CLKIN_FREQUENCY_HZ=32768 \
		$(CFLAGS) $(DRIVER_SRC) test/test_icm42688_always_on_clock.c $(LDLIBS) -o $@

characterization-observer-gate-test: \
		$(DRIVER_OBSERVERS_DISABLED_OBJECT) \
		$(DRIVER_OBSERVERS_DISABLED_TEST)
	$(DRIVER_OBSERVERS_DISABLED_TEST)
	@if $(NM) $(DRIVER_OBSERVERS_DISABLED_OBJECT) | \
		grep -E 'icm42670p_set_(raw_batch|config_snapshot|acquisition_startup|self_test)_observer|icm42670p_capture_end_register_snapshot|observe_raw_fifo_42688|emit_config_snapshot|emit_acquisition_startup_event_42688|self_test_emit_once' >/dev/null; then \
		echo "disabled driver still exports characterization observer code" >&2; \
		exit 1; \
	fi
	@if $(CC) $(DRIVER_COMMON_CPPFLAGS) \
		-DICM42688_ODR_HZ=1000 \
		-DICM42688_ENABLE_CHARACTERIZATION_OBSERVERS=0 \
		$(CFLAGS) -c \
		test/compile_fail_characterization_observer_api_disabled.c \
		-o $(DRIVER_OBSERVERS_DISABLED_DIR)/unexpected-observer-api.o \
		>/dev/null 2>&1; then \
		echo "disabled header still exposes characterization observer APIs" >&2; \
		exit 1; \
	fi

$(CODEC_TEST): $(CODEC_SRC) include/icm42688_fifo_codec.h \
		test/test_icm42688_fifo_codec.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(CODEC_SRC) \
		test/test_icm42688_fifo_codec.c $(LDLIBS) -o $@

$(SELF_TEST_BIN): $(SELF_TEST_SRC) include/icm42688_self_test_core.h \
		test/test_icm42688_self_test_core.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SELF_TEST_SRC) \
		test/test_icm42688_self_test_core.c $(LDLIBS) -o $@

$(SELF_TEST_RUNTIME_BIN): $(SELF_TEST_RUNTIME_SRC) \
		include/icm42688_self_test_core.h \
		include/icm42688_self_test_runtime.h \
		test/test_icm42688_self_test_runtime.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SELF_TEST_RUNTIME_SRC) \
		test/test_icm42688_self_test_runtime.c $(LDLIBS) -o $@

$(DRIVER_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)
	$(CC) $(DRIVER_CPPFLAGS) $(CFLAGS) $(DRIVER_SRC) \
		test/test_icm42670p_async.c $(LDLIBS) -o $@

$(DRIVER_POST_RESET_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/post-self-test-reset
	$(CC) $(DRIVER_POST_RESET_CPPFLAGS) $(CFLAGS) $(DRIVER_SRC) \
		test/test_icm42670p_async.c $(LDLIBS) -o $@

$(DRIVER_GUARD_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/gyro-ringdown-guard
	$(CC) $(DRIVER_GUARD_CPPFLAGS) $(CFLAGS) $(DRIVER_SRC) \
		test/test_icm42670p_async.c $(LDLIBS) -o $@

$(DRIVER_GUARD_POST_RESET_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | \
		$(BUILD_DIR)/gyro-ringdown-guard-post-self-test-reset
	$(CC) $(DRIVER_GUARD_POST_RESET_CPPFLAGS) $(CFLAGS) $(DRIVER_SRC) \
		test/test_icm42670p_async.c $(LDLIBS) -o $@

$(DRIVER_RATE_2K_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/rate-2k
	$(CC) $(DRIVER_COMMON_CPPFLAGS) -DICM42688_ODR_HZ=2000 \
		$(CFLAGS) $(DRIVER_SRC) test/test_icm42670p_async.c \
		$(LDLIBS) -o $@

$(DRIVER_RATE_4K_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/rate-4k
	$(CC) $(DRIVER_COMMON_CPPFLAGS) -DICM42688_ODR_HZ=4000 \
		$(CFLAGS) $(DRIVER_SRC) test/test_icm42670p_async.c \
		$(LDLIBS) -o $@

$(DRIVER_RATE_8K_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/rate-8k
	$(CC) $(DRIVER_COMMON_CPPFLAGS) -DICM42688_ODR_HZ=8000 \
		$(CFLAGS) $(DRIVER_SRC) test/test_icm42670p_async.c \
		$(LDLIBS) -o $@

$(DRIVER_CLKIN_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/clkin-32k
	$(CC) $(DRIVER_CPPFLAGS) -DICM42688_USE_CLKIN_32KHZ=1 \
		$(CFLAGS) $(DRIVER_SRC) test/test_icm42670p_async.c \
		$(LDLIBS) -o $@

$(DRIVER_CLKIN_RATE_2K_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/clkin-32k-rate-2k
	$(CC) $(DRIVER_COMMON_CPPFLAGS) -DICM42688_ODR_HZ=2000 \
		-DICM42688_USE_CLKIN_32KHZ=1 $(CFLAGS) $(DRIVER_SRC) \
		test/test_icm42670p_async.c $(LDLIBS) -o $@

$(DRIVER_CLKIN_RATE_4K_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/clkin-32k-rate-4k
	$(CC) $(DRIVER_COMMON_CPPFLAGS) -DICM42688_ODR_HZ=4000 \
		-DICM42688_USE_CLKIN_32KHZ=1 $(CFLAGS) $(DRIVER_SRC) \
		test/test_icm42670p_async.c $(LDLIBS) -o $@

$(DRIVER_CLKIN_RATE_8K_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/clkin-32k-rate-8k
	$(CC) $(DRIVER_COMMON_CPPFLAGS) -DICM42688_ODR_HZ=8000 \
		-DICM42688_USE_CLKIN_32KHZ=1 $(CFLAGS) $(DRIVER_SRC) \
		test/test_icm42670p_async.c $(LDLIBS) -o $@

$(DRIVER_INTERNAL_INT2_TEST): $(DRIVER_SRC) $(DRIVER_HEADERS) \
		test/test_icm42670p_async.c | $(BUILD_DIR)/internal-int2
	$(CC) $(DRIVER_CPPFLAGS) -DICM42688_USE_CLKIN_32KHZ=0 \
		-DICM42688_ENABLE_INT2_FIFO_FULL=1 \
		$(CFLAGS) $(DRIVER_SRC) test/test_icm42670p_async.c \
		$(LDLIBS) -o $@

$(DRIVER_OBSERVERS_DISABLED_OBJECT): src/icm42670p.c $(DRIVER_HEADERS) | \
		$(DRIVER_OBSERVERS_DISABLED_DIR)
	$(CC) $(DRIVER_COMMON_CPPFLAGS) -DICM42688_ODR_HZ=1000 \
		-DICM42688_ENABLE_CHARACTERIZATION_OBSERVERS=0 \
		$(CFLAGS) -c $< -o $@

$(DRIVER_OBSERVERS_DISABLED_TEST): \
		test/test_characterization_observers_disabled.c \
		$(DRIVER_HEADERS) | $(DRIVER_OBSERVERS_DISABLED_DIR)
	$(CC) $(DRIVER_COMMON_CPPFLAGS) -DICM42688_ODR_HZ=1000 \
		-DICM42688_ENABLE_CHARACTERIZATION_OBSERVERS=0 \
		$(CFLAGS) $< $(LDLIBS) -o $@

$(BUILD_DIR):
	mkdir -p $@

$(BUILD_DIR)/post-self-test-reset:
	mkdir -p $@

$(BUILD_DIR)/gyro-ringdown-guard:
	mkdir -p $@

$(BUILD_DIR)/gyro-ringdown-guard-post-self-test-reset:
	mkdir -p $@

$(BUILD_DIR)/rate-2k $(BUILD_DIR)/rate-4k $(BUILD_DIR)/rate-8k \
		$(BUILD_DIR)/clkin-32k \
		$(BUILD_DIR)/clkin-32k-rate-2k \
		$(BUILD_DIR)/clkin-32k-rate-4k \
		$(BUILD_DIR)/clkin-32k-rate-8k \
		$(BUILD_DIR)/internal-int2 \
		$(DRIVER_OBSERVERS_DISABLED_DIR):
	mkdir -p $@

sanitize:
	$(MAKE) clean
	$(MAKE) \
		CFLAGS="-O1 -g -std=c11 -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie" \
		LDLIBS="-lm -fsanitize=address,undefined -no-pie" test

$(FUZZ_BIN): $(CODEC_SRC) test/fuzz_icm42688_fifo.c | $(BUILD_DIR)
	$(FUZZ_CC) -std=c11 -O1 -g -Wall -Wextra -Werror -pedantic \
		-fsanitize=fuzzer,address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer \
		-fno-pie $(CPPFLAGS) $^ -no-pie -o $@

fuzz-smoke: $(FUZZ_BIN)
	$< -runs=$(FUZZ_RUNS) -max_len=640 -artifact_prefix=$(BUILD_DIR)/

fuzz-hour: $(FUZZ_BIN)
	$< -max_total_time=$(FUZZ_SECONDS) -max_len=640 -artifact_prefix=$(BUILD_DIR)/

clean:
	rm -rf $(BUILD_DIR)
