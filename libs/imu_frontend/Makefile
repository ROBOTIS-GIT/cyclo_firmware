CC ?= cc
BUILD_DIR ?= build/host
CPPFLAGS += -Iinclude \
	-I../icm426xx_imu/include \
	-I../imu_calibration/include \
	-I../imu_core/include
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion
LDLIBS += -lm
SOURCES = \
	src/imu_frontend.c \
	../icm426xx_imu/src/icm42688_fifo_codec.c \
	../imu_calibration/src/imu_accel_calibration.c \
	../imu_calibration/src/imu_gyro_calibration.c \
	../imu_core/src/imu_core_frame.c \
	test/test_imu_frontend.c
TEST = $(BUILD_DIR)/test_imu_frontend

.PHONY: all test sanitize clean

all: test

$(TEST): $(SOURCES)
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SOURCES) $(LDFLAGS) $(LDLIBS) -o $@

test: $(TEST)
	$(TEST)

sanitize:
	$(MAKE) clean
	$(MAKE) test \
		CFLAGS="-O1 -g -std=c11 -Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion -fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie" \
		LDFLAGS="-fsanitize=address,undefined -no-pie"

clean:
	rm -rf build
