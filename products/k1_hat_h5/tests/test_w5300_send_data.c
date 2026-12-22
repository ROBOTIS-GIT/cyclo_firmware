#include "wizchip_conf.h"
#include "hat_transport_timing.h"

#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CAPTURE_CAPACITY 8u
#define READ_SCRIPT_CAPACITY 16u

_WIZCHIP WIZCHIP;
uint8_t sock_remained_byte[_WIZCHIP_SOCK_NUM_];
uint8_t sock_pack_info[_WIZCHIP_SOCK_NUM_];

static uint32_t captured_addresses[CAPTURE_CAPACITY];
static uint16_t captured_words[CAPTURE_CAPACITY];
static size_t captured_count;
static uint16_t scripted_reads[READ_SCRIPT_CAPACITY];
static size_t scripted_read_count;
static size_t scripted_read_index;

static void no_op(void)
{
}

static iodata_t fake_bus_read(uint32_t address)
{
    (void)address;
    if (scripted_read_index < scripted_read_count) {
        return scripted_reads[scripted_read_index++];
    }
    return 0u;
}

static void fake_bus_write(uint32_t address, iodata_t word)
{
    assert(captured_count < CAPTURE_CAPACITY);
    captured_addresses[captured_count] = address;
    captured_words[captured_count] = word;
    captured_count++;
}

static void reset_capture(void)
{
    captured_count = 0u;
    memset(captured_addresses, 0, sizeof(captured_addresses));
    memset(captured_words, 0, sizeof(captured_words));
    scripted_read_count = 0u;
    scripted_read_index = 0u;
    memset(scripted_reads, 0, sizeof(scripted_reads));
}

static void set_read_script(const uint16_t *words, size_t count)
{
    assert(words != NULL);
    assert(count <= READ_SCRIPT_CAPACITY);
    memcpy(scripted_reads, words, count * sizeof(words[0]));
    scripted_read_count = count;
    scripted_read_index = 0u;
}

static void init_fake_w5300(void)
{
    memset(&WIZCHIP, 0, sizeof(WIZCHIP));
    WIZCHIP.CRIS._enter = no_op;
    WIZCHIP.CRIS._exit = no_op;
    WIZCHIP.CS._select = no_op;
    WIZCHIP.CS._deselect = no_op;
    WIZCHIP.IF.BUS._read_data = fake_bus_read;
    WIZCHIP.IF.BUS._write_data = fake_bus_write;
}

static void assert_fifo_write(size_t index, uint8_t socket, uint16_t word)
{
    assert(index < captured_count);
    assert(captured_addresses[index] == (uint32_t)Sn_TX_FIFOR(socket));
    assert(captured_words[index] == word);
}

static void test_zero_length_does_not_access_null_data(void)
{
    reset_capture();
    wiz_send_data(0u, NULL, 0u);
    assert(captured_count == 0u);
}

static void test_null_payload_with_nonzero_length_is_ignored(void)
{
    reset_capture();
    wiz_send_data(0u, NULL, 1u);
    assert(captured_count == 0u);
}

static void test_even_length_preserves_byte_order(void)
{
    uint8_t payload[] = {0x12u, 0x34u, 0x56u, 0x78u};

    reset_capture();
    wiz_send_data(2u, payload, sizeof(payload));

    assert(captured_count == 2u);
    assert_fifo_write(0u, 2u, 0x1234u);
    assert_fifo_write(1u, 2u, 0x5678u);
}

static void test_one_byte_is_zero_padded(void)
{
    struct {
        uint8_t payload[1];
        uint8_t following_canary;
    } guarded = {{0xABu}, 0xCDu};

    reset_capture();
    wiz_send_data(3u, guarded.payload, sizeof(guarded.payload));

    assert(captured_count == 1u);
    assert_fifo_write(0u, 3u, 0xAB00u);
    assert(guarded.following_canary == 0xCDu);
}

static void test_three_bytes_do_not_copy_following_canary(void)
{
    struct {
        uint8_t payload[3];
        uint8_t following_canary;
    } guarded = {{0x10u, 0x20u, 0x30u}, 0xEEu};

    reset_capture();
    wiz_send_data(4u, guarded.payload, sizeof(guarded.payload));

    assert(captured_count == 2u);
    assert_fifo_write(0u, 4u, 0x1020u);
    assert_fifo_write(1u, 4u, 0x3000u);
    assert(guarded.following_canary == 0xEEu);
}

static void test_split_counter_accepts_stable_pair(void)
{
    const uint16_t reads[] = {0x0001u, 0x2345u, 0x0001u, 0x2345u};
    uint32_t value = 0u;

    reset_capture();
    set_read_script(reads, sizeof(reads) / sizeof(reads[0]));
    assert(getSn_TX_FSR_bounded(0u, &value) == 1u);
    assert(value == UINT32_C(0x00012345));
    assert(scripted_read_index == 4u);
}

static void test_split_counter_retries_then_accepts(void)
{
    const uint16_t reads[] = {
        0x0000u, 0x0010u,
        0x0000u, 0x0020u,
        0x0000u, 0x0030u,
        0x0000u, 0x0030u,
    };
    uint32_t value = 0u;

    reset_capture();
    set_read_script(reads, sizeof(reads) / sizeof(reads[0]));
    assert(getSn_RX_RSR_bounded(1u, &value) == 1u);
    assert(value == 0x30u);
    assert(scripted_read_index == 8u);
}

static void test_split_counter_failure_is_bounded_and_conservative(void)
{
    const uint16_t reads[] = {
        0x0000u, 0x0010u,
        0x0000u, 0x0020u,
        0x0000u, 0x0030u,
        0x0000u, 0x0040u,
    };
    uint32_t value = UINT32_MAX;

    reset_capture();
    set_read_script(reads, sizeof(reads) / sizeof(reads[0]));
    assert(getSn_RX_RSR_bounded(1u, &value) == 0u);
    assert(value == 0u);
    assert(scripted_read_index == 8u);

    scripted_read_index = 0u;
    assert(getSn_RX_RSR(1u) == 0u);
    assert(scripted_read_index == 8u);
}

static void test_rx_fifo_byte_is_reported(void)
{
    const uint16_t reads[] = {0x0000u, 0x0010u, 0x0000u, 0x0010u};
    uint32_t value = 0u;

    reset_capture();
    sock_pack_info[2u] = 0x02u;
    set_read_script(reads, sizeof(reads) / sizeof(reads[0]));
    assert(getSn_RX_RSR_bounded(2u, &value) == 1u);
    assert(value == 0x11u);
    /* Half-close must drain the prefetched byte even with empty hardware RX. */
    const uint16_t empty_reads[] = {0u, 0u, 0u, 0u};
    set_read_script(empty_reads, sizeof(empty_reads) / sizeof(empty_reads[0]));
    assert(getSn_RX_RSR_bounded(2u, &value) == 1u);
    assert(value == 1u);
    sock_pack_info[2u] = 0u;
}

static void test_idle_rx_poll_and_drain(void)
{
    const uint16_t arrival[] = {0u, 0u, 0u, 8u, 0u, 8u};
    set_read_script(arrival, 6u);
    assert(w5300_poll_rx_size(1u) == 0u && scripted_read_index == 2u);
    assert(w5300_poll_rx_size(1u) == 8u && scripted_read_index == 6u);
    set_read_script(arrival, 6u);
    assert(getSn_RX_RSR(1u) == 8u && scripted_read_index == 6u);
    set_read_script(arrival, 2u);
    sock_pack_info[1u] = 0x2u;
    assert(w5300_poll_rx_size(1u) == 1u);
    sock_pack_info[1u] = 0u;
}

static void test_fifo_word_groups_and_tails(void)
{
    const uint16_t words[] = {
        0x12feu, 0x80ffu, 0x00a5u, 0x3be8u,
        0x7210u, 0x8401u, 0xab09u, 0x21bau,
    };
    const uint8_t bytes[] = {
        0x12u, 0xfeu, 0x80u, 0xffu, 0x00u, 0xa5u, 0x3bu, 0xe8u,
        0x72u, 0x10u, 0x84u, 0x01u, 0xabu, 0x09u, 0x21u, 0xbau,
    };
    _Alignas(4) uint8_t buffer[sizeof(bytes) + 8u];

    for (size_t offset = 1; offset <= 4; ++offset) {
        for (size_t len = 0; len <= sizeof(bytes); ++len) {
            const size_t count = (len + 1u) / 2u;
            uint8_t *data = buffer + offset;
            reset_capture();
            memset(buffer, 0xacu, sizeof(buffer));
            set_read_script(words, count);
            sock_remained_byte[1] = 0x47u;
            wiz_recv_data(1u, data, len);
            assert(scripted_read_index == count);
            assert(memcmp(data, bytes, len) == 0);
            assert(data[-1] == 0xacu && data[len] == 0xacu);
            assert(sock_remained_byte[1] ==
                   (len == 0u ? 0x47u : (uint8_t)words[count - 1u]));

            wiz_send_data(2u, data, len);
            assert(captured_count == count);
            for (size_t i = 0; i < count; ++i) {
                const uint16_t mask = (2u * i + 1u == len) ? 0xff00u : 0xffffu;
                assert_fifo_write(i, 2u, words[i] & mask);
            }
        }
    }
}

static void test_send_timeout_follows_hardware_retries(void)
{
    const uint16_t guards[] = {1000u, 5000u};
    const uint16_t intervals[] = {0u, 1u, 335u, 336u, 2000u, UINT16_MAX};
    for (size_t i = 0; i < sizeof(guards) / sizeof(guards[0]); ++i) {
        for (size_t j = 0; j < sizeof(intervals) / sizeof(intervals[0]); ++j) {
            for (unsigned retries = 0; retries <= UINT8_MAX; ++retries) {
                const uint64_t window = (uint64_t)intervals[j] * 100u *
                    (1u + retries) + guards[i];
                const uint64_t limit = (uint64_t)INT32_MAX * 1000000u / 250000000u;
                assert(hat_send_timeout_cycles(intervals[j], (uint8_t)retries, guards[i]) ==
                       (window < limit ? window : limit) * 250u);
            }
        }
    }
}

int main(void)
{
    init_fake_w5300();
    test_send_timeout_follows_hardware_retries();
    test_zero_length_does_not_access_null_data();
    test_null_payload_with_nonzero_length_is_ignored();
    test_even_length_preserves_byte_order();
    test_one_byte_is_zero_padded();
    test_three_bytes_do_not_copy_following_canary();
    test_split_counter_accepts_stable_pair();
    test_split_counter_retries_then_accepts();
    test_split_counter_failure_is_bounded_and_conservative();
    test_rx_fifo_byte_is_reported();
    test_idle_rx_poll_and_drain();
    test_fifo_word_groups_and_tails();
    puts("W5300 bounded-counter and send-data tests passed");
    return 0;
}
