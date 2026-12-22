CC ?= gcc
AR ?= ar
CFLAGS ?= -std=c99 -Wall -Wextra -Werror -O2
CPPFLAGS += -Iinclude -I../dxl_slave/include -I../stm32_eeprom/include

BUILD_DIR = build
OBJ_DIR = $(BUILD_DIR)/obj
LIB = $(BUILD_DIR)/libcyclo_firmware_framework.a
TEST_BIN = $(BUILD_DIR)/test_cyclo_dxl_device
PERSIST_COMPONENT_TEST_BIN = \
	$(BUILD_DIR)/test_cyclo_persist_runtime_component
DMA_RING_TEST_BIN = $(BUILD_DIR)/test_cyclo_dma_ring
SRC = \
	src/cyclo_dma_ring.c \
	src/cyclo_dxl_baud.c \
	src/cyclo_ct_memory.c \
	src/cyclo_ct_snapshot.c \
	src/cyclo_dxl_device.c \
	src/cyclo_runtime.c \
	src/cyclo_boot_policy.c \
	src/cyclo_persist_runtime.c \
	src/cyclo_diag.c \
	src/cyclo_deferred_notify.c \
	src/cyclo_dxl_indirect.c \
	src/cyclo_profile_ring.c \
	src/cyclo_dynamic_ct.c \
	src/cyclo_project.c \
	src/cyclo_service_event.c \
	src/cyclo_status_led.c
OBJ = $(addprefix $(OBJ_DIR)/,$(notdir $(SRC:.c=.o)))

all: lib

lib: $(LIB)

$(LIB): $(OBJ) | $(BUILD_DIR)
	$(AR) rcs $@ $^

vpath %.c $(sort $(dir $(SRC)))

$(OBJ_DIR)/%.o: %.c include/*.h Makefile | $(OBJ_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -MMD -MP -c $< -o $@

$(OBJ_DIR)/test_cyclo_dxl_device.o: test/test_cyclo_dxl_device.c include/cyclo_dxl_device.h include/cyclo_firmware_framework.h Makefile | $(OBJ_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -MMD -MP -c $< -o $@

$(TEST_BIN): $(OBJ_DIR)/test_cyclo_dxl_device.o $(OBJ) $(addprefix ../dxl_slave/src/,$(file <../dxl_slave/sources.txt)) ../dxl_slave/src/dxl_crc_sw.c ../stm32_eeprom/src/stm32_eeprom.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ $(LDFLAGS) $(LDLIBS) -o $@

$(PERSIST_COMPONENT_TEST_BIN): \
		test/test_cyclo_persist_runtime_component.c \
		src/cyclo_persist_runtime.c \
		../stm32_eeprom/src/stm32_eeprom.c \
		include/cyclo_persist_runtime.h \
		../stm32_eeprom/include/stm32_eeprom.h \
		../stm32_eeprom/include/stm32_eeprom_common_keys.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) \
		test/test_cyclo_persist_runtime_component.c \
		src/cyclo_persist_runtime.c \
		../stm32_eeprom/src/stm32_eeprom.c \
		$(LDFLAGS) $(LDLIBS) -o $@

$(DMA_RING_TEST_BIN): \
		test/test_cyclo_dma_ring.c \
		src/cyclo_dma_ring.c \
		include/cyclo_dma_ring.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) \
		test/test_cyclo_dma_ring.c \
		src/cyclo_dma_ring.c \
		$(LDFLAGS) $(LDLIBS) -o $@

$(BUILD_DIR):
	mkdir -p $@

$(OBJ_DIR):
	mkdir -p $@

test: $(TEST_BIN) $(PERSIST_COMPONENT_TEST_BIN) $(DMA_RING_TEST_BIN)
	./$(TEST_BIN)
	./$(PERSIST_COMPONENT_TEST_BIN)
	./$(DMA_RING_TEST_BIN)

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all lib test clean

-include $(OBJ:.o=.d) $(OBJ_DIR)/test_cyclo_dxl_device.d
