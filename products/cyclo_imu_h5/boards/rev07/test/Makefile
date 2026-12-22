CC ?= cc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror
BUILD_DIR ?= build
.PHONY: test negative-test
test: $(BUILD_DIR)/test-rev07 negative-test
	$(BUILD_DIR)/test-rev07
$(BUILD_DIR)/test-rev07: test_board_profile.c ../icm_board_profile.h
	mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -I.. -DICM_BOARD_PROFILE=7 $< -o $@
negative-test:
	@if $(CC) $(CFLAGS) -I.. -DICM_BOARD_PROFILE=5 -c test_board_profile.c -o /dev/null >/dev/null 2>&1; then exit 1; fi
	@if $(CC) $(CFLAGS) -I.. -c test_board_profile.c -o /dev/null >/dev/null 2>&1; then exit 1; fi
