CC ?= cc
CXX ?= c++
AR ?= ar
PYTHON ?= python3
LLVM_PROFDATA ?= $(shell \
	if command -v llvm-profdata >/dev/null 2>&1; then \
		command -v llvm-profdata; \
	else \
		printf '%s' 'xcrun llvm-profdata'; \
	fi)
LLVM_COV ?= $(shell \
	if command -v llvm-cov >/dev/null 2>&1; then \
		command -v llvm-cov; \
	else \
		printf '%s' 'xcrun llvm-cov'; \
	fi)

BUILD_DIR ?= build
CORDIC_DIR := ../stm32_cordic_math
IMU_CORE_DIR := ../imu_core
OBJ_DIR := $(BUILD_DIR)/obj
LIB := $(BUILD_DIR)/libimu_vqf.a
TEST_BIN := $(BUILD_DIR)/test_imu_vqf
CORDIC_TEST_BIN := $(BUILD_DIR)/test_imu_vqf_cordic_integration

STRICT_WARNINGS := \
	-Wall -Wextra -Werror -Wconversion -Wshadow -Wdouble-promotion \
	-Wformat=2 -Wundef -pedantic
FP_SAFETY_FLAGS := -fno-fast-math -ffp-contract=off
UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
SANITIZE_PIE_CFLAGS :=
SANITIZE_PIE_LDFLAGS :=
else
SANITIZE_PIE_CFLAGS := -fno-pie
SANITIZE_PIE_LDFLAGS := -no-pie
endif
CFLAGS ?= -std=c11 -O2 $(STRICT_WARNINGS)
CPPFLAGS += -Iinclude -Itest
LDLIBS += -lm

LIB_OBJECT := $(OBJ_DIR)/imu_vqf.o
TEST_OBJECT := $(OBJ_DIR)/test_imu_vqf.o

VQF_REFERENCE_COMMIT := 86ba56bdd3158b9b05f9f9fe5596866ba326438c
VQF_REF_DIR ?=
COVERAGE_MIN_LINES ?= 90
COVERAGE_MIN_BRANCHES ?= 85

all: lib

lib: $(LIB)

$(LIB): $(LIB_OBJECT) | $(BUILD_DIR)
	$(AR) rcs $@ $^

$(LIB_OBJECT): src/imu_vqf.c include/imu_vqf.h | $(OBJ_DIR)
	$(CC) $(CFLAGS) $(FP_SAFETY_FLAGS) $(CPPFLAGS) -c $< -o $@

$(TEST_OBJECT): test/test_imu_vqf.c test/golden_vectors.h \
		test/official_nominal_trace.h \
		include/imu_vqf.h | $(OBJ_DIR)
	$(CC) $(CFLAGS) $(FP_SAFETY_FLAGS) $(CPPFLAGS) -c $< -o $@

$(TEST_BIN): $(TEST_OBJECT) $(LIB_OBJECT) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) $(LDLIBS) -o $@

$(BUILD_DIR):
	mkdir -p $@

$(OBJ_DIR):
	mkdir -p $@

test: $(TEST_BIN)
	$(TEST_BIN)

MODEL_FLAGS := -DSTM32C5_CORDIC_MATH=1 -DSTM32C5_CORDIC_MATH_TESTING=1 \
	-I$(CORDIC_DIR)/include -I$(CORDIC_DIR)/src -I$(IMU_CORE_DIR)/include
MODEL_SOURCES := $(CORDIC_DIR)/src/stm32_cordic_math.c \
	$(CORDIC_DIR)/host/stm32_cordic_math_port_model.c \
	$(CORDIC_DIR)/host/stm32_cordic_math_fatal_host.c

M33_TEST_BIN := $(BUILD_DIR)/test_m33_cordic
$(M33_TEST_BIN): CPPFLAGS += -DIMU_VQF_FAST_M33=1
$(CORDIC_TEST_BIN) $(M33_TEST_BIN): src/imu_vqf.c test/test_imu_vqf_cordic_integration.c \
		$(MODEL_SOURCES) include/imu_vqf.h $(CORDIC_DIR)/include/stm32_cordic_math.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(FP_SAFETY_FLAGS) $(CPPFLAGS) $(MODEL_FLAGS) \
		$(filter %.c,$^) $(LDLIBS) -o $@

cordic-integration-test: $(CORDIC_TEST_BIN) $(M33_TEST_BIN)
	$(CORDIC_TEST_BIN)
	$(M33_TEST_BIN)

sanitize:
	mkdir -p $(BUILD_DIR)/sanitize
	$(CC) -std=c11 -O1 -g $(STRICT_WARNINGS) \
		$(FP_SAFETY_FLAGS) \
		-fsanitize=address,undefined,float-divide-by-zero,float-cast-overflow \
		-fno-omit-frame-pointer $(SANITIZE_PIE_CFLAGS) $(CPPFLAGS) \
		src/imu_vqf.c test/test_imu_vqf.c \
		-fsanitize=address,undefined,float-divide-by-zero,float-cast-overflow \
		$(SANITIZE_PIE_LDFLAGS) $(LDLIBS) \
		-o $(BUILD_DIR)/sanitize/test_imu_vqf
	$(BUILD_DIR)/sanitize/test_imu_vqf
	$(CC) -std=c11 -O1 -g $(STRICT_WARNINGS) \
		$(FP_SAFETY_FLAGS) \
		$(MODEL_FLAGS) \
		-fsanitize=address,undefined,float-divide-by-zero,float-cast-overflow \
		-fno-omit-frame-pointer $(SANITIZE_PIE_CFLAGS) $(CPPFLAGS) \
		src/imu_vqf.c test/test_imu_vqf_cordic_integration.c $(MODEL_SOURCES) \
		-fsanitize=address,undefined,float-divide-by-zero,float-cast-overflow \
		$(SANITIZE_PIE_LDFLAGS) $(LDLIBS) \
		-o $(BUILD_DIR)/sanitize/test_imu_vqf_cordic_integration
	$(BUILD_DIR)/sanitize/test_imu_vqf_cordic_integration

coverage:
	mkdir -p $(BUILD_DIR)/coverage
	$(CC) -std=c11 -O0 -g $(STRICT_WARNINGS) \
		$(FP_SAFETY_FLAGS) \
		-fprofile-instr-generate -fcoverage-mapping $(CPPFLAGS) \
		src/imu_vqf.c test/test_imu_vqf.c $(LDLIBS) \
		-o $(BUILD_DIR)/coverage/test_imu_vqf
	LLVM_PROFILE_FILE=$(BUILD_DIR)/coverage/imu_vqf.profraw \
		$(BUILD_DIR)/coverage/test_imu_vqf
	$(LLVM_PROFDATA) merge -sparse \
		$(BUILD_DIR)/coverage/imu_vqf.profraw \
		-o $(BUILD_DIR)/coverage/imu_vqf.profdata
	$(LLVM_COV) report $(BUILD_DIR)/coverage/test_imu_vqf \
		-instr-profile=$(BUILD_DIR)/coverage/imu_vqf.profdata \
		-ignore-filename-regex='test/'
	$(LLVM_COV) export $(BUILD_DIR)/coverage/test_imu_vqf \
		-instr-profile=$(BUILD_DIR)/coverage/imu_vqf.profdata \
		-ignore-filename-regex='test/' -summary-only | \
		$(PYTHON) test/check_coverage.py \
			--min-lines $(COVERAGE_MIN_LINES) \
			--min-branches $(COVERAGE_MIN_BRANCHES)

check-official-ref:
	@test -n "$(VQF_REF_DIR)" || \
		(echo "Set VQF_REF_DIR to the pinned official dlaidig/vqf checkout"; \
		 exit 2)
	@test "$$(git -C "$(VQF_REF_DIR)" rev-parse HEAD)" = \
		"$(VQF_REFERENCE_COMMIT)" || \
		(echo "VQF_REF_DIR is not at $(VQF_REFERENCE_COMMIT)"; exit 2)
	@git -C "$(VQF_REF_DIR)" diff --quiet HEAD -- vqf/cpp || \
		(echo "Local changes to pinned reference"; exit 2)

official-golden: check-official-ref
	mkdir -p $(BUILD_DIR)/official
	$(CXX) -std=c++11 -O2 -DVQF_SINGLE_PRECISION \
		$(FP_SAFETY_FLAGS) -Itest -I"$(VQF_REF_DIR)/vqf/cpp" \
		test/generate_official_golden.cpp \
		"$(VQF_REF_DIR)/vqf/cpp/vqf.cpp" \
		-o $(BUILD_DIR)/official/generate_official_golden
	$(BUILD_DIR)/official/generate_official_golden

official-parity: check-official-ref
	mkdir -p $(BUILD_DIR)/official
	$(CC) -std=c11 -O2 $(STRICT_WARNINGS) \
		$(FP_SAFETY_FLAGS) -Iinclude \
		-c src/imu_vqf.c \
		-o $(BUILD_DIR)/official/imu_vqf.o
	$(CXX) -std=c++11 -O2 $(STRICT_WARNINGS) \
		$(FP_SAFETY_FLAGS) -DVQF_SINGLE_PRECISION \
		-Iinclude -Itest -I"$(VQF_REF_DIR)/vqf/cpp" \
		-c test/compare_official.cpp \
		-o $(BUILD_DIR)/official/compare_official.o
	$(CXX) -std=c++11 -O2 $(FP_SAFETY_FLAGS) \
		-DVQF_SINGLE_PRECISION -I"$(VQF_REF_DIR)/vqf/cpp" \
		-c "$(VQF_REF_DIR)/vqf/cpp/vqf.cpp" \
		-o $(BUILD_DIR)/official/vqf_reference.o
	$(CXX) $(FP_SAFETY_FLAGS) \
		$(BUILD_DIR)/official/compare_official.o \
		$(BUILD_DIR)/official/vqf_reference.o \
		$(BUILD_DIR)/official/imu_vqf.o \
		$(LDLIBS) -o $(BUILD_DIR)/official/compare_official
	$(BUILD_DIR)/official/compare_official

# Reuse the same upstream object for both exact and tolerance-based checks.
.PHONY: official-m33
official-m33: official-parity
	@set -e; for file in src/imu_vqf.c $(MODEL_SOURCES); do \
		$(CC) $(CFLAGS) $(FP_SAFETY_FLAGS) $(CPPFLAGS) $(MODEL_FLAGS) \
			-DIMU_VQF_FAST_M33=1 -c $$file -o $(BUILD_DIR)/official/m33-$$(basename $$file).o; \
	done
	$(CXX) -std=c++11 -O2 $(STRICT_WARNINGS) $(FP_SAFETY_FLAGS) \
		-DVQF_SINGLE_PRECISION $(MODEL_FLAGS) $(CPPFLAGS) -I"$(VQF_REF_DIR)/vqf/cpp" \
		test/compare_m33.cpp $(BUILD_DIR)/official/vqf_reference.o \
		$(addprefix $(BUILD_DIR)/official/m33-,$(addsuffix .o,$(notdir src/imu_vqf.c $(MODEL_SOURCES)))) \
		$(LDLIBS) -o $(BUILD_DIR)/official/compare_m33
	$(BUILD_DIR)/official/compare_m33

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all lib test cordic-integration-test sanitize coverage check-official-ref \
	official-golden official-parity clean

.PHONY: fast-m33-test
fast-m33-test: | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(FP_SAFETY_FLAGS) $(CPPFLAGS) -fPIC -shared \
		src/imu_vqf.c test/fast_m33_probe.c $(LDLIBS) -o $(BUILD_DIR)/reference.so
	$(CC) $(CFLAGS) $(FP_SAFETY_FLAGS) $(CPPFLAGS) -DIMU_VQF_FAST_M33=1 -fPIC -shared \
		src/imu_vqf.c test/fast_m33_probe.c $(LDLIBS) -o $(BUILD_DIR)/fast_m33.so
	$(PYTHON) test/test_fast_m33.py $(abspath $(BUILD_DIR))/reference.so $(abspath $(BUILD_DIR))/fast_m33.so
