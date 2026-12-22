CC ?= gcc
AR ?= ar
CFLAGS ?= -std=c99 -Wall -Wextra -Werror -O2
CPPFLAGS += -Iinclude
LDFLAGS += -lm

BUILD_DIR ?= build
OBJ_DIR = $(BUILD_DIR)/obj
LIB = $(BUILD_DIR)/libimu_calibration.a
GYRO_TEST_BIN = $(BUILD_DIR)/test_imu_gyro_calibration
ACCEL_TEST_BIN = $(BUILD_DIR)/test_imu_accel_calibration

all: lib

lib: $(LIB)

$(LIB): $(OBJ_DIR)/imu_gyro_calibration.o $(OBJ_DIR)/imu_accel_calibration.o | $(BUILD_DIR)
	$(AR) rcs $@ $^

$(OBJ_DIR)/imu_gyro_calibration.o: src/imu_gyro_calibration.c include/imu_gyro_calibration.h | $(OBJ_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(OBJ_DIR)/imu_accel_calibration.o: src/imu_accel_calibration.c include/imu_accel_calibration.h | $(OBJ_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(OBJ_DIR)/test_imu_gyro_calibration.o: test/test_imu_gyro_calibration.c include/imu_gyro_calibration.h | $(OBJ_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(OBJ_DIR)/test_imu_accel_calibration.o: test/test_imu_accel_calibration.c include/imu_accel_calibration.h | $(OBJ_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(GYRO_TEST_BIN): $(OBJ_DIR)/test_imu_gyro_calibration.o $(OBJ_DIR)/imu_gyro_calibration.o | $(BUILD_DIR)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(ACCEL_TEST_BIN): $(OBJ_DIR)/test_imu_accel_calibration.o $(OBJ_DIR)/imu_accel_calibration.o | $(BUILD_DIR)
	$(CC) $(CFLAGS) $^ $(LDFLAGS) -o $@

$(BUILD_DIR):
	mkdir -p $@

$(OBJ_DIR):
	mkdir -p $@

test: $(GYRO_TEST_BIN) $(ACCEL_TEST_BIN)
	./$(GYRO_TEST_BIN)
	./$(ACCEL_TEST_BIN)

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all lib test clean
