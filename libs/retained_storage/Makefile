CC ?= cc
CFLAGS ?= -O2 -g -std=c11 -Wall -Wextra -Werror -pedantic
BUILD_DIR ?= build
.PHONY: test clean
test: $(BUILD_DIR)/test_retained_storage
	$<
$(BUILD_DIR)/test_retained_storage: src/retained_storage.c src/factory_data.c test/test_retained_storage.c include/retained_storage.h include/factory_data.h
	mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude src/retained_storage.c src/factory_data.c test/test_retained_storage.c -o $@
clean:
	rm -rf $(BUILD_DIR)
