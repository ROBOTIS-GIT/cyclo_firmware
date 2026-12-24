# One entry point for every supported product and PCB revision.
BOARDS := k1_hat_h5-rev05 k1_hat_h5-rev07 k1_hat_c5-rev05 k1_hat_c5-rev07 cyclo_imu_h5-rev07
.DEFAULT_GOAL := help
.PHONY: help all firmware app bootloader test check images clean $(BOARDS)
help:
	@echo 'make BOARD=<product-revision> firmware    # or app / bootloader'
	@echo 'make all | test | images | models | check | profiles | clean'
	@echo 'make package                         # local candidate from committed HEAD'
	@echo 'make provision-package               # bench bundle with loaders and ELFs'
	@echo 'make release EVIDENCE=<file>         # local ZIP for hardware-tested boards'
	@echo 'Boards: $(BOARDS)'

ifneq ($(filter firmware app bootloader,$(MAKECMDGOALS)),)
ifneq ($(words $(BOARD)),1)
$(error Set BOARD to one of $(BOARDS))
endif
ifeq ($(filter $(BOARDS),$(BOARD)),)
$(error Unknown board. Choose one of $(BOARDS))
endif
endif

all: $(BOARDS)
$(BOARDS):
	+$(MAKE) BOARD=$@ firmware
firmware: app bootloader
app bootloader:
	+$(MAKE) -C products/$(word 1,$(subst -, ,$(BOARD)))/$@ REV=$(word 2,$(subst -, ,$(BOARD))) all

# The host test suites never open a device.
SUITES := $(patsubst %/Makefile,%,$(wildcard libs/*/Makefile)) products/k1_hat_h5/tests \
          products/cyclo_imu_h5/app/test products/cyclo_imu_h5/boards/rev07/test products/cyclo_imu_h5/bootloader
.PHONY: $(SUITES) test-rev05 test-rev07
test: $(SUITES) test-rev05 test-rev07 check-models
	python3 tests/test_package.py
	python3 tests/test_radio_stage.py
$(SUITES):
	+$(MAKE) -C $@ test
test-rev05 test-rev07:
	+$(MAKE) -C products/k1_hat_c5/app/test REV=$(patsubst test-%,%,$@) test
# Propagate only along the release matrix, not to explicit development builds.
images: export CYCLO_PRODUCT_BUILD := 1
images: all
	MAKEFLAGS= python3 tools/check_images.py
check: test images

.PHONY: models check-models
models:
	python3 tools/generate_models.py
check-models:
	python3 tools/generate_models.py --check

# Use each build's selected output even if an older binary remains.
# Filename queries run serially without the parent make's jobserver.
H5_APP_DIR := products/k1_hat_h5/app
IMU_APP_DIR := products/cyclo_imu_h5/app
app_bin = $(1)/$$(MAKEFLAGS= make -s --no-print-directory -C $(1) $(2) print-app-bin)

# One instrumented build per shared app. Use separate directories so running
# this target cannot change the binaries selected by images or transfer-test.
.PHONY: profiles
IMU_PROFILE_FLAGS := ICM_RUNTIME_DIAGNOSTICS=1 ICM_DXL_PROFILE_MARKS=1 \
    DXL_STM32_UART_LPDMA_DIAGNOSTICS=1 DXL_FAST_PROFILE_DETAIL=1 DXL_NORMAL_PROFILE_DETAIL=1
profiles:
	+$(MAKE) -C $(H5_APP_DIR) REV=rev05 K1_HAT_DETAILED_PROFILING=1 all
	+$(MAKE) -C products/k1_hat_c5/app REV=rev05 K1_HAT_DETAILED_PROFILING=1 all
	+$(MAKE) -C $(IMU_APP_DIR) $(IMU_PROFILE_FLAGS) all
	python3 tools/check_images.py --profiles $(call app_bin,$(H5_APP_DIR),REV=rev05 K1_HAT_DETAILED_PROFILING=1) \
	  products/k1_hat_c5/app/build/profile/rev05/*.bin \
	  $(call app_bin,$(IMU_APP_DIR),$(IMU_PROFILE_FLAGS))

clean:
	rm -rf tests/build $(addsuffix /build,$(SUITES)) products/*/app/build products/*/bootloader/build products/k1_hat_c5/app/test/build

.PHONY: package provision-package release
provision-package:
	python3 tools/package_firmware.py provision
package:
	python3 tools/package_firmware.py candidate
release: export EVIDENCE := $(EVIDENCE)
release:
	python3 tools/package_firmware.py release --evidence "$${EVIDENCE:?Set EVIDENCE to the reviewed hardware record}"

.PHONY: transfer-test
ifeq ($(shell uname -s),Linux)
transfer-test: tests/build/serial_pty
tests/build/serial_pty: tests/serial_pty.c
	@mkdir -p $(@D)
	$(CC) -std=c11 -Wall -Werror -O2 $< -o $@
endif
transfer-test: images tests/build/boot_peer tests/build/test_h5_metadata
	npm --prefix tools/sdk test
	node tests/transfer.mjs products/k1_hat_c5/app/build/rev05/*.bin $(call app_bin,$(H5_APP_DIR),REV=rev05) \
	  products/k1_hat_c5/app/build/rev07/*.bin $(call app_bin,$(H5_APP_DIR),REV=rev07) \
	  $(call app_bin,$(IMU_APP_DIR))
	python3 tests/test_cli.py products/k1_hat_c5/app/build/rev07/*.bin $(call app_bin,$(IMU_APP_DIR)) \
	  $(call app_bin,$(H5_APP_DIR),REV=rev07)
	MAKEFLAGS= python3 tests/test_provision.py

H5_BOOT_PORT := products/k1_hat_h5/bootloader/App/bootloader
tests/build/boot_peer: tests/boot_peer.c $(H5_BOOT_PORT)/boot_udp_session.c $(H5_BOOT_PORT)/boot_udp_session.h \
    libs/bootloader/test/sim_flash.h $(H5_BOOT_PORT)/dynamixel_hub_boot_flash.h \
    libs/bootloader/src/bootloader.c libs/bootloader/include/bootloader.h \
    libs/cyclo_firmware_framework/src/cyclo_dxl_baud.c libs/cyclo_firmware_framework/include/cyclo_dxl_baud.h
	@mkdir -p $(@D)
	$(CC) -std=c11 -Wall -Werror -O2 -I$(H5_BOOT_PORT) -Ilibs/bootloader/test -Ilibs/bootloader/include \
	  -Ilibs/cyclo_firmware_framework/include -Ilibs/stm32_eeprom/include $(filter %.c,$^) -o $@

tests/build/test_h5_metadata: tests/test_h5_metadata.c libs/bootloader/test/sim_flash.h \
    $(H5_BOOT_PORT)/dynamixel_hub_boot_flash.h libs/bootloader/src/bootloader.c libs/bootloader/include/bootloader.h \
    libs/stm32_eeprom/src/stm32_eeprom.c libs/stm32_eeprom/include/stm32_eeprom.h \
    libs/stm32_eeprom/include/stm32_eeprom_common_keys.h
	@mkdir -p $(@D)
	$(CC) -std=c11 -Wall -Werror -O2 -I$(H5_BOOT_PORT) -Ilibs/bootloader/test -Ilibs/bootloader/include \
	  -Ilibs/stm32_eeprom/include $(filter %.c,$^) -o $@
