#include <stdbool.h>
#include <stddef.h>

#include "dxl_protocol.h"

#ifndef DXL_CRC_STM32_HW
#define DXL_CRC_STM32_HW 0
#endif

#ifndef DXL_CRC_STM32_STRICT_HW
#define DXL_CRC_STM32_STRICT_HW 0
#endif

#if DXL_CRC_STM32_STRICT_HW != 0 && DXL_CRC_STM32_STRICT_HW != 1
#error "DXL_CRC_STM32_STRICT_HW must be 0 or 1"
#endif

#if DXL_CRC_STM32_STRICT_HW && !DXL_CRC_STM32_HW
#error "strict STM32 CRC policy requires DXL_CRC_STM32_HW=1"
#endif

#if DXL_CRC_STM32_HW

#ifndef DXL_CRC_STM32_CONFIG_HEADER
#define DXL_CRC_STM32_CONFIG_HEADER "mx_crc.h"
#endif

#include DXL_CRC_STM32_CONFIG_HEADER

#ifndef DXL_CRC_STM32_INSTANCE
#define DXL_CRC_STM32_INSTANCE CRC
#endif

typedef enum {
    DXL_CRC_STM32_MODE_UNKNOWN = DXL_CRC_ACCEL_MODE_UNKNOWN,
    DXL_CRC_STM32_MODE_HW = DXL_CRC_ACCEL_MODE_HW,
    DXL_CRC_STM32_MODE_SW = DXL_CRC_ACCEL_MODE_SW,
    DXL_CRC_STM32_MODE_FAILED = DXL_CRC_ACCEL_MODE_FAILED,
} dxl_crc_stm32_mode_t;

static dxl_crc_stm32_mode_t dxl_crc_stm32_mode = DXL_CRC_STM32_MODE_UNKNOWN;

static uint16_t dxl_crc_stm32_hw_calc(uint16_t crc_accum,
                                      const uint8_t *data,
                                      uint16_t data_size)
{
    LL_CRC_SetInitialData(DXL_CRC_STM32_INSTANCE, crc_accum);
    LL_CRC_ResetCRCCalculationUnit(DXL_CRC_STM32_INSTANCE);

    /* The first wire byte occupies the most significant byte of each feed. */
    for (size_t words = data_size / 4u; words != 0u; --words) {
        uint32_t word = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
                        ((uint32_t)data[2] << 8) | data[3];
        LL_CRC_FeedData32(DXL_CRC_STM32_INSTANCE, word);
        data += 4;
    }
    if ((data_size & 2u) != 0u) {
        uint16_t halfword = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
        LL_CRC_FeedData16(DXL_CRC_STM32_INSTANCE, halfword);
        data += 2;
    }
    if ((data_size & 1u) != 0u) {
        LL_CRC_FeedData8(DXL_CRC_STM32_INSTANCE, *data);
    }

    return LL_CRC_ReadData16(DXL_CRC_STM32_INSTANCE);
}

static bool dxl_crc_stm32_self_test(void)
{
    static const uint8_t ping_packet[] = {
        0xffu, 0xffu, 0xfdu, 0x00u, 0x01u, 0x03u, 0x00u, 0x01u,
    };
    static const uint8_t split_a[] = {
        0xffu, 0xffu, 0xfdu, 0x00u,
    };
    static const uint8_t split_b[] = {
        0x01u, 0x03u, 0x00u, 0x01u,
    };
    static const uint8_t sweep[] = {
        0x00u, 0x01u, 0x02u, 0x7fu, 0x80u, 0xfdu, 0xffu,
        0x12u, 0x34u, 0x56u, 0x78u, 0x9au, 0xbcu, 0xdeu,
    };
    const uint16_t expected_ping_crc = 0x4e19u;

    uint16_t split_hw;

#if !DXL_CRC_STM32_STRICT_HW
    uint16_t split_sw;
    uint16_t ping_sw = dxl_crc16_calc_sw(
        0u, ping_packet, (uint16_t)sizeof(ping_packet));

    if (ping_sw != expected_ping_crc) {
        return false;
    }
#endif
    if (dxl_crc_stm32_hw_calc(0u, ping_packet, (uint16_t)sizeof(ping_packet)) !=
        expected_ping_crc) {
        return false;
    }
#if DXL_CRC_STM32_STRICT_HW
    /*
     * Fixed vectors are generated from Dynamixel Protocol 2.0 polynomial
     * 0x8005. They independently prove single-buffer and accumulated CRC
     * operation without retaining a second runtime implementation.
     */
    if (dxl_crc_stm32_hw_calc(
            0u, sweep, (uint16_t)sizeof(sweep)) != 0x4f53u) {
        return false;
    }
#else
    if (dxl_crc_stm32_hw_calc(0u, sweep, (uint16_t)sizeof(sweep)) !=
        dxl_crc16_calc_sw(0u, sweep, (uint16_t)sizeof(sweep))) {
        return false;
    }
#endif

    split_hw = dxl_crc_stm32_hw_calc(0u, split_a, (uint16_t)sizeof(split_a));
    split_hw = dxl_crc_stm32_hw_calc(split_hw, split_b, (uint16_t)sizeof(split_b));
#if DXL_CRC_STM32_STRICT_HW
    return split_hw == expected_ping_crc;
#else
    split_sw = dxl_crc16_calc_sw(0u, split_a, (uint16_t)sizeof(split_a));
    split_sw = dxl_crc16_calc_sw(split_sw, split_b, (uint16_t)sizeof(split_b));
    return split_hw == split_sw;
#endif
}

void dxl_crc16_init(void)
{
    if (dxl_crc_stm32_mode == DXL_CRC_STM32_MODE_UNKNOWN) {
        if (dxl_crc_stm32_self_test()) {
            dxl_crc_stm32_mode = DXL_CRC_STM32_MODE_HW;
        } else {
#if DXL_CRC_STM32_STRICT_HW
            /*
             * Do not label a strict-target self-test failure as software
             * operation: the software implementation is intentionally absent
             * from that binary. Startup turns this explicit FAILED state into
             * a debugger-visible fatal stop.
             */
            dxl_crc_stm32_mode = DXL_CRC_STM32_MODE_FAILED;
#else
            dxl_crc_stm32_mode = DXL_CRC_STM32_MODE_SW;
#endif
        }
    }
}

uint8_t dxl_crc16_accel_mode(void)
{
    dxl_crc16_init();
    return (uint8_t)dxl_crc_stm32_mode;
}

uint16_t dxl_crc16_calc_accel_probe(uint16_t crc_accum,
                                    const uint8_t *data,
                                    uint16_t data_size)
{
    if (data == NULL || data_size == 0u) {
        return crc_accum;
    }
    return dxl_crc_stm32_hw_calc(crc_accum, data, data_size);
}

uint16_t dxl_crc16_calc(uint16_t crc_accum, const uint8_t *data, uint16_t data_size)
{
    if (data == NULL || data_size == 0u) {
        return crc_accum;
    }

    dxl_crc16_init();

    if (dxl_crc_stm32_mode != DXL_CRC_STM32_MODE_HW) {
#if DXL_CRC_STM32_STRICT_HW
        /*
         * A strict target must check dxl_crc16_accel_mode() during startup.
         * Trap as a second containment boundary if a future caller violates
         * that contract instead of emitting packets with an unchecked CRC.
         */
        __builtin_trap();
#else
        return dxl_crc16_calc_sw(crc_accum, data, data_size);
#endif
    }

    return dxl_crc_stm32_hw_calc(crc_accum, data, data_size);
}

#if DXL_CRC_STM32_STRICT_HW
uint16_t dxl_crc16_update(uint16_t crc_accum, uint8_t data)
{
    dxl_crc16_init();

    if (dxl_crc_stm32_mode != DXL_CRC_STM32_MODE_HW) {
        /*
         * The streaming receive parser depends on this one-byte operation.
         * Keep the strict policy fail-closed here as well as in the buffered
         * calculator so no packet path can silently enter the table backend.
         */
        __builtin_trap();
    }

    return dxl_crc_stm32_hw_calc(crc_accum, &data, 1u);
}
#endif

#endif /* DXL_CRC_STM32_HW */
