CC ?= cc
BUILD_DIR ?= build
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic

TARGET := $(BUILD_DIR)/test_cyclo_startup_wait
SOURCES := test/test_cyclo_startup_wait.c src/cyclo_startup_wait.c

.PHONY: all test clean

all: test

$(TARGET): $(SOURCES) include/cyclo_startup_wait.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude $(SOURCES) -o $@

test: $(TARGET)
	./$(TARGET)

clean:
	rm -rf $(BUILD_DIR)
