CC ?= cc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic
ETH := ../app/Ethernet
TX := ../../../libs/wiznet_async_tx
BIN := build/dhcp build/settings build/service_tx build/w5300_send build/w5300_startup
.PHONY: test
test: $(BIN)
	@for bin in $(BIN); do $$bin || exit 1; done
	CC="$(CC)" python3 -m unittest discover
build:
	mkdir -p $@
build/service_tx: test_service_sock_tx.c $(ETH)/service_sock_tx.c $(TX)/src/wiznet_async_tx.c $(ETH)/service_sock_tx.h $(TX)/include/wiznet_async_tx.h | build
	$(CC) $(CFLAGS) -I$(ETH) -I$(TX)/include $(filter %.c,$^) -o $@
build/w5300_send: test_w5300_send_data.c $(ETH)/W5300/w5300.c $(ETH)/W5300/w5300.h $(ETH)/hat_transport_timing.h | build
	$(CC) $(CFLAGS) -I$(ETH) -I$(ETH)/W5300 $(filter %.c,$^) -o $@
build/w5300_startup: test_w5300_startup.c $(ETH)/w5300_startup.c $(ETH)/w5300_startup.h $(ETH)/w5300_fmc_test.h | build
	$(CC) $(CFLAGS) -I$(ETH) $(filter %.c,$^) -o $@
EEP := ../../../libs/stm32_eeprom
FW := ../../../libs/cyclo_firmware_framework
build/settings: test_settings.c ../app/Core/Src/hub_settings.c ../app/Core/Inc/hub_settings.h $(EEP)/src/stm32_eeprom.c $(FW)/src/cyclo_persist_runtime.c | build
	$(CC) $(CFLAGS) -I../app/Core/Inc -I$(EEP)/include -I$(FW)/include $(filter %.c,$^) -o $@
build/dhcp: test_dhcp.c dhcp_stubs/socket.h $(ETH)/Internet/DHCP/dhcp.c $(ETH)/hat_mac.h | build
	$(CC) $(CFLAGS) -Idhcp_stubs -I$(ETH) -I$(TX)/include $< -o $@
