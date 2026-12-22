CC ?= cc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror
BUILD_DIR ?= build

.PHONY: all test clean

all: test

$(BUILD_DIR)/test_persistent_fault_log: test/test_persistent_fault_log.c src/persistent_fault_log.c include/persistent_fault_log.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude test/test_persistent_fault_log.c src/persistent_fault_log.c -o $@

$(BUILD_DIR)/test_recovery: test/test_recovery.c src/persistent_fault_log.c src/persistent_fault_log_recovery.c include/persistent_fault_log_recovery.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude $(filter %.c,$^) -o $@

test: $(BUILD_DIR)/test_persistent_fault_log $(BUILD_DIR)/test_recovery
	./$(BUILD_DIR)/test_persistent_fault_log
	./$(BUILD_DIR)/test_recovery
	python3 test/test_target_recovery.py

clean:
	rm -rf $(BUILD_DIR)
