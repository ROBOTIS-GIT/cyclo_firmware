CC ?= cc
BUILD_DIR ?= build
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic

SUPERVISOR_TEST := $(BUILD_DIR)/test_cyclo_foreground_watchdog
IWDG_TEST := $(BUILD_DIR)/test_cyclo_iwdg

.PHONY: all test clean

all: test

$(BUILD_DIR):
	mkdir -p $@

$(SUPERVISOR_TEST): test/test_cyclo_foreground_watchdog.c \
		src/cyclo_foreground_watchdog.c \
		include/cyclo_foreground_watchdog.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude $(filter %.c,$^) -o $@

$(IWDG_TEST): test/test_cyclo_iwdg.c src/cyclo_iwdg.c \
		include/cyclo_iwdg.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude $(filter %.c,$^) -o $@

test: $(SUPERVISOR_TEST) $(IWDG_TEST)
	./$(SUPERVISOR_TEST)
	./$(IWDG_TEST)

clean:
	rm -rf $(BUILD_DIR)
