ifneq ($(REV),rev05)
ifneq ($(REV),rev07)
$(error Choose REV=rev05 or REV=rev07)
endif
endif
K1_HAT_DETAILED_PROFILING ?= 0
APP_PROFILE_FLAGS := K1_HAT_DETAILED_PROFILING
include ../../app-build.mk
BUILD_DIR ?= build/$(APP_VARIANT)$(REV)

.PHONY: all test clean
all:
	cmake -S . -B "$(BUILD_DIR)" -G "Unix Makefiles" -DREV=$(REV) \
	  -DK1_HAT_DETAILED_PROFILING=$(K1_HAT_DETAILED_PROFILING)
	+$(MAKE) -C "$(BUILD_DIR)"

test:
	+$(MAKE) -C test REV=$(REV) test

clean:
	rm -rf "$(BUILD_DIR)"
