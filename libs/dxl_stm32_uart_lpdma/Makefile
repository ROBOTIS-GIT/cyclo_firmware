CC ?= cc
BUILD_DIR ?= build
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic
RING := ../cyclo_firmware_framework
TARGET := $(BUILD_DIR)/test_rx_ring

.PHONY: test clean
test: $(TARGET)
	$(TARGET)

$(TARGET): test/test_rx_ring.c src/dxl_lpdma_rx_ring.h $(RING)/src/cyclo_dma_ring.c \
           $(RING)/include/cyclo_dma_ring.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -I$(RING)/include -Isrc $(filter %.c,$^) -o $@

clean:
	rm -rf $(BUILD_DIR)
