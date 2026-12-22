/* Host process for the SDK test. Only simulated flash is writable. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

#define SIM_FLASH_SIZE (384u * 1024u)
#include "sim_flash.h"
#include "boot_udp_session.h"
#include "cyclo_dxl_baud.h"
#include "dynamixel_hub_boot_flash.h"

static uint32_t host_hz, uart_hz = 115200;

static void change_uart(uint8_t index, void *user)
{
    (void)user;
    uart_hz = cyclo_dxl_baudrate_from_index(index, 0);
}

static bool usb_matches(uint8_t index, void *user)
{
    (void)user;
    return host_hz == cyclo_dxl_baudrate_from_index(index, 0);
}

static unsigned failures;

static bool udp_program(uint32_t address, const void *data, uint32_t length, void *user)
{
    if (failures && address == SIM_APP_BASE + 1024u) {
        --failures;
        assert(length >= 16 && sim_program(address, data, 16, user));
        return false;
    }
    return sim_program(address, data, length, user);
}

int main(int argc, char **argv)
{
    const bool udp = argc == 4 && strcmp(argv[3], "udp") == 0;
    boot_udp_session_t session = {0};
    assert(udp || argc == 3 || (argc == 4 && strcmp(argv[3], "1") == 0));
    const bool usb = strcmp(argv[1], "k1_hat_h5") == 0;
    const bool c5 = strcmp(argv[1], "k1_hat_c5") == 0;
    assert(usb || c5 || strcmp(argv[1], "k1_imu_rev07") == 0);
    bl_config_t cfg = make_config();
    if (usb) {
        /* Use the H5 port's INFO settings independently of the SDK's expected ID. */
        cfg.board_id = K1_HAT_H5_BOOTLOADER_BOARD_ID;
        cfg.app_base = DYNAMIXEL_HUB_APP_BASE;
        cfg.app_max_size = DYNAMIXEL_HUB_APP_MAX_SIZE;
        cfg.app_erase_unit = DYNAMIXEL_HUB_FLASH_ERASE_UNIT;
        cfg.ram_base = DYNAMIXEL_HUB_RAM_BASE;
        cfg.ram_size = DYNAMIXEL_HUB_RAM_SIZE;
        cfg.preferred_chunk_size = BL_MAX_CHUNK_SIZE;
        cfg.flash_program_unit = DYNAMIXEL_HUB_FLASH_PROGRAM_UNIT;
    } else {
        cfg.board_id = argv[1];
        cfg.app_max_size = c5 ? 128 * 1024 : SIM_FLASH_SIZE;
        cfg.ram_size = c5 ? 0xfff0 : 0x3fff0;
        cfg.flash_program_unit = 16;
    }
    for (unsigned i = 0; i < BL_UID_SIZE; ++i) cfg.device_uid[i] = i + 1;
    cfg.baud_mask = CYCLO_DXL_BAUD_MASK_ALL_STANDARD;
    cfg.entry_baud_index = CYCLO_DXL_BAUD_115200_INDEX;
    cfg.set_baud = usb ? NULL : change_uart;
    cfg.baud_matches = usb ? usb_matches : NULL;
    const unsigned injected = udp && getenv("TEST_FLASH_FAILURES") ?
        (unsigned)atoi(getenv("TEST_FLASH_FAILURES")) : 0;
    failures = injected;
    if (udp) cfg.program = udp_program;
    bl_context_t ctx;
    make_ctx_with_config(&ctx, &cfg);
    bl_stream_t stream;
    bl_stream_init(&stream);
    uint8_t packet[BL_MAX_PACKET_SIZE], response[BL_MAX_PACKET_SIZE], speed[4];
    // The pipe prefixes each request with host line coding, in little endian.
    while (fread(speed, 1, 4, stdin) == 4) {
        host_hz = speed[0] | (uint32_t)speed[1] << 8 |
                  (uint32_t)speed[2] << 16 | (uint32_t)speed[3] << 24;
        assert(usb || host_hz == uart_hz);
        uint16_t len, out;
        int ready;
        do {
            int byte = getchar();
            assert(byte != EOF);
            ready = bl_stream_push(&stream, (uint8_t)byte, packet, &len);
        } while (ready == 0);
        assert(ready == 1);
        if (udp) {
            if (packet[7] == BL_INSTR_BEGIN) {
                const uint32_t before = erase_call_count;
                assert(!boot_udp_packet(&session, &ctx, 2, packet, len, 0, response));
                assert(!boot_udp_packet(&session, &ctx, 1, packet, len, 10, response));
                assert(!boot_udp_packet(&session, &ctx, 0, packet, len, 0, response));
                assert(erase_call_count == before);
            }
            const unsigned before = failures;
            out = boot_udp_packet(&session, &ctx, 1, packet, len, 0, response);
            assert(out && response[8] == (before == failures ? BL_RESULT_OK : BL_RESULT_FLASH_ERROR));
            if (before != failures) {
                assert(!ctx.update_started && !session.locked);
                assert(!boot_udp_packet(&session, &ctx, 1, packet, len, 0, response));
            } else if (packet[7] == BL_INSTR_WRITE) {
                assert(!boot_udp_packet(&session, &ctx, 2, packet, len, 0, response));
                packet[len - 1] ^= 1;
                assert(!boot_udp_packet(&session, &ctx, 1, packet, len, 0, response));
            }
        } else {
            uint8_t result = bl_process_packet(&ctx, packet, len, response, &out, sizeof(response));
            assert(result == BL_RESULT_OK && out > 0);
        }
        if (fwrite(response, 1, out, stdout) != out || fflush(stdout)) return 1;
        bl_baud_tx_complete(&ctx, true);
    }
    assert(erase_call_count == 1 + injected && erase_last_length <= cfg.app_max_size);
    assert(bl_app_metadata_valid(&ctx));
    FILE *fp = fopen(argv[2], "rb");
    assert(fp);
    size_t size = 0;
    for (int byte; (byte = getc(fp)) != EOF; ++size) {
        assert(size < cfg.app_max_size && flash_mem[size] == byte);
    }
    assert(!ferror(fp) && size == ctx.expected_size);
    return fclose(fp);
}
