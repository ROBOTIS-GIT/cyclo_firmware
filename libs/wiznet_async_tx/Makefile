CC ?= cc
BUILD_DIR ?= build
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic

TARGET := $(BUILD_DIR)/test_wiznet_async_tx
SOURCES := test/test_wiznet_async_tx.c src/wiznet_async_tx.c

.PHONY: all test clean

all: test

$(TARGET): $(SOURCES) include/wiznet_async_tx.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude $(SOURCES) -o $@

test: $(TARGET)
	./$(TARGET)

clean:
	rm -rf $(BUILD_DIR)
