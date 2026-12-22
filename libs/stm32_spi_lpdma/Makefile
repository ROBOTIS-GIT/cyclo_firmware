CC ?= cc
BUILD_DIR ?= build

CPPFLAGS += -Isrc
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

DEADLINE_POLICY_TEST := $(BUILD_DIR)/test_deadline_policy
DEADLINE_POLICY_SOURCES := test/test_deadline_policy.c

.PHONY: all test sanitize clean

all: test

$(BUILD_DIR):
	mkdir -p $@

$(DEADLINE_POLICY_TEST): $(DEADLINE_POLICY_SOURCES) \
		src/stm32_spi_lpdma_deadline_policy.h | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(DEADLINE_POLICY_SOURCES) $(LDFLAGS) -o $@

test: $(DEADLINE_POLICY_TEST)
	$(DEADLINE_POLICY_TEST)

sanitize:
	$(MAKE) clean
	$(MAKE) CFLAGS="-O1 -g -std=c11 -Wall -Wextra -Werror -pedantic \
		-fsanitize=address,undefined -fno-omit-frame-pointer $(SANITIZE_PIE_CFLAGS)" \
		LDFLAGS="-fsanitize=address,undefined $(SANITIZE_PIE_LDFLAGS)" test

clean:
	rm -rf $(BUILD_DIR)
