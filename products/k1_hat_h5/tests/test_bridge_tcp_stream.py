"""Byte-exact raw DXL stream regressions through production bridge functions.

The master owns its 1 ms timeout; it only enqueues another instruction. Firmware
has no generic 1 ms transaction deadline or response-to-request matching. Mock
ticks, DMA flags and socket completions prove ordering, not physical timing.
Late responses remain raw bytes: they cannot be attributed to a timed-out
request, and the bounded reconnect quarantine cannot identify arbitrarily late
old-session responses. This suite does not exercise the separate CRC-gated DXL
service parser or justify speculative service response TX.
"""
from pathlib import Path
import unittest

from test_bridge_rx_lifecycle import functions, run_c


def dxl_packet(device_id, instruction, payload=b""):
    """Small unstuffed Protocol 2 fixtures (no FF FF FD in their bodies)."""
    body = bytes([instruction]) + payload
    assert b"\xff\xff\xfd" not in body
    packet = b"\xff\xff\xfd\x00" + bytes([device_id])
    packet += (len(body) + 2).to_bytes(2, "little") + body
    crc = 0
    for byte in packet:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x8005 if crc & 0x8000 else 0)) & 0xffff
    return packet + crc.to_bytes(2, "little")


def fixture(name, packet):
    return f"const uint8_t {name}[] = {{{','.join(str(x) for x in packet)}}};\n"


PING = dxl_packet(1, 1)
assert PING == bytes.fromhex("ff ff fd 00 01 03 00 01 19 4e")
FIXTURES = (
    fixture("ping", PING)
    + fixture("read_request", dxl_packet(2, 2, bytes([132, 0, 4, 0])))
    + fixture("response_a", dxl_packet(1, 0x55, bytes([0, 0x24, 4, 42])))
    + fixture("response_b", dxl_packet(2, 0x55, bytes([0, 1, 2, 3, 4])))
)

HARNESS = Path(__file__).with_name("bridge_tcp_stream_harness.h").read_text()
PRODUCTION = functions("bridge_engine.c", [
    "tx_dma_poll_done", "rx_ring_consume", "rx_ring_poll",
    "socket_rx_pending", "socket_rx_is_stably_empty", "reset_net_tx_state",
    "abort_net_tx", "poll_net_tx", "on_session_open", "on_session_close",
    "tcp_session_ready", "tcp_half_close_expired", "receive_to_dma", "forward_eth_to_rs485",
    "stage_rs485_rx", "forward_rs485_to_eth", "service_udp_channel",
    "service_tcp_stream", "service_tcp_channel", "channel_run",
])
HELPERS = r'''
void service(void)
{
    check_ownership();
    channel_run(&bridge);
    check_ownership();
}

void reset(void)
{
    memset(&bridge, 0, sizeof(bridge));
    memset(&socket_input, 0, sizeof(socket_input));
    memset(&uart_wire, 0, sizeof(uart_wire));
    memset(peer_output, 0, sizeof(peer_output));
    memset(s_tcp_response_started, 0, sizeof(s_tcp_response_started));
    memset(s_tcp_handoff_pending, 0, sizeof(s_tcp_handoff_pending));
    memset(s_tcp_handoff_started, 0, sizeof(s_tcp_handoff_started));
    memset(s_tcp_response_start_ms, 0, sizeof(s_tcp_response_start_ms));
    memset(s_tcp_handoff_start_ms, 0, sizeof(s_tcp_handoff_start_ms));
    reset_net_tx_state(&bridge);
    observer = (cyclo_dma_ring_observer_t){.initialized = true};
    socket_cursor = produced = now = dropped_rx = 0;
    uart_starts = sends = closes = recoveries = 0;
    peer = pending_peer = 0;
    active_dma_len = 0;
    recv_limit = 0;
    dma_tc = usart_tc = 0;
    poll_result = WIZNET_ASYNC_TX_POLL_PENDING;
    submit_ok = rx_stable = 1;
    bridge.prev_sr = SOCK_LISTEN;
    state = SOCK_ESTABLISHED;
    service();
}

void tcp_arrive(const uint8_t *bytes, uint32_t n)
{
    append(&socket_input, bytes, n);
}

void uart_arrive(const uint8_t *bytes, uint32_t n)
{
    /* Scenarios preserve the ring's capacity; overwrite recovery has its own
     * production-observer tests in test_bridge_rx_lifecycle.py. */
    assert(produced - bridge.rx_consumed_total + n < BRIDGE_RX_RING_SIZE);
    for (uint32_t i = 0; i < n; ++i)
        bridge.rx_ring[(produced + i) & BRIDGE_RX_RING_MASK] = bytes[i];
    produced += n;
}

void complete_uart(void)
{
    assert(active_dma_len);
    dma_tc = usart_tc = 1;
    service();
}

void complete_send(void)
{
    assert(pending_send_len);
    poll_result = WIZNET_ASYNC_TX_POLL_COMPLETE;
    /* Finish only this SEND. A later service visit may submit the next slice. */
    assert(poll_net_tx(&bridge));
    poll_result = WIZNET_ASYNC_TX_POLL_PENDING;
    check_ownership();
}

void expect_bytes(const stream_t *actual, const uint8_t *expected, uint32_t n)
{
    assert(actual->len == n);
    assert(memcmp(actual->bytes, expected, n) == 0);
}

void expect_clean(void)
{
    assert(!recoveries && !bridge.rx_overflow && !bridge.rx_snapshot_recoveries);
    assert(!active_dma_len && !pending_send_len);
    assert(socket_cursor == socket_input.len);
}
'''


def run_scenario(body):
    run_c(HARNESS + PRODUCTION + FIXTURES + HELPERS + "\nint main(void) {\n"
          + body + "\nreturn 0;\n}\n")


class TcpStream(unittest.TestCase):
    def test_udp_datagram_uses_one_uart_dma_submission(self):
        run_scenario(r"""
    const unsigned sizes[] = {255, 256, 257, 512, 1024, 1472};
    uint8_t payload[1472];
    for (unsigned i = 0; i < sizeof(payload); ++i) payload[i] = (uint8_t)(i * 31u);
    for (unsigned i = 0; i < sizeof(sizes)/sizeof(sizes[0]); ++i) {
        reset();
        bridge.proto = BRIDGE_PROTO_UDP;
        state = bridge.prev_sr = SOCK_UDP;
        tcp_arrive(payload, sizes[i]);
        service();
        assert(active_dma_len == sizes[i] && bridge.udp_peer_port == 12345);
        complete_uart();
        assert(uart_starts == 1);
        expect_bytes(&uart_wire, payload, sizes[i]);
        expect_clean();
    }
""")

    def test_udp_peer_changes_only_after_previous_send_and_uart_completion(self):
        run_scenario(r"""
    reset();
    bridge.proto = BRIDGE_PROTO_UDP;
    state = bridge.prev_sr = SOCK_UDP;
    bridge.udp_peer_valid = 1;
    bridge.udp_peer_port = 4567;
    tcp_arrive(ping, sizeof(ping));
    uart_arrive(response_a, sizeof(response_a));
    service();
    assert(pending_send_len == sizeof(response_a));
    assert(bridge.udp_peer_port == 4567 && socket_cursor == 0);
    service();
    assert(!active_dma_len && !socket_cursor);
    complete_send();
    service();
    assert(bridge.udp_peer_conflicts == 0);
    assert(bridge.udp_peer_port == 12345 && bridge.udp_peer_ip[3] == 9);
    assert(active_dma_len == sizeof(ping));
    tcp_arrive(read_request, sizeof(read_request));
    service();
    assert(socket_cursor == sizeof(ping));
    complete_uart();
    assert(active_dma_len == sizeof(read_request));
    complete_uart();
    expect_clean();
""")

    def test_udp_port_change_waits_only_for_uart_idle(self):
        run_scenario(r"""
    reset();
    bridge.proto = BRIDGE_PROTO_UDP;
    state = bridge.prev_sr = SOCK_UDP;
    bridge.udp_peer_valid = 1;
    bridge.udp_peer_port = 4567;
    memcpy(bridge.udp_peer_ip, (uint8_t[]){192, 168, 1, 9}, 4);
    uart_busy = 1;
    tcp_arrive(ping, sizeof(ping));
    service();
    assert(bridge.udp_peer_conflicts == 1 && !active_dma_len);
    assert(bridge.udp_peer_port == 4567);
    uart_busy = 0;
    tcp_arrive(ping, sizeof(ping));
    service();
    assert(bridge.udp_peer_port == 12345 && active_dma_len == sizeof(ping));
    complete_uart();
    expect_bytes(&uart_wire, ping, sizeof(ping));
    expect_clean();
""")

    def test_master_1ms_timeout_keeps_next_instruction_and_dma_ownership(self):
        run_scenario(r'''
    reset();
    tcp_arrive(ping, sizeof(ping));service();
    assert(uart_starts == 1 && active_dma_len == sizeof(ping));
    const uint32_t master_sent_at = now;
    now = master_sent_at + 1u;
    assert((uint32_t)(now - master_sent_at) >= 1u); /* Master-only timeout. */
    assert(peer_output[0].len == 0);
    tcp_arrive(read_request, sizeof(read_request));
    /* A repeated instruction must also survive, with full multiplicity. */
    tcp_arrive(read_request, sizeof(read_request));
    for (; now <= 20u; ++now) {
        service();
        assert(uart_starts == 1 && socket_cursor == sizeof(ping));
        assert(!recoveries && !closes);
    }
    dma_tc = 1;service();
    assert(bridge.tx_dma_busy == BRIDGE_TX_WAIT_TC && uart_starts == 1);
    assert(socket_input.len - socket_cursor == 2 * sizeof(read_request));
    usart_tc = 1;service();
    assert(uart_starts == 2 && active_dma_len == 2 * sizeof(read_request));
    complete_uart();
    expect_bytes(&uart_wire, socket_input.bytes, socket_input.len);
    assert(bridge.eth_to_485 == socket_input.len);
    for (unsigned i = 0; i < 5; ++i) service();
    assert(uart_starts == 2 && sends == 0); /* No command replay or response invented. */
    expect_clean();
''')

    def test_tcp_fragmentation_coalescing_and_short_receives_preserve_bytes(self):
        run_scenario(r'''
    stream_t expected = {0};
    append(&expected, ping, sizeof(ping));
    append(&expected, read_request, sizeof(read_request));
    append(&expected, ping, sizeof(ping));
    /* Split at every byte, including DXL header/length/CRC boundaries. The
     * bridge transports opaque bytes; it does not infer message boundaries. */
    for (uint32_t split = 1; split < expected.len; ++split) {
        reset();
        tcp_arrive(expected.bytes, split);service();
        tcp_arrive(expected.bytes + split, expected.len - split);service();
        assert(socket_cursor == split && uart_starts == 1);
        complete_uart();complete_uart();
        expect_bytes(&uart_wire, expected.bytes, expected.len);
        assert(uart_starts == 2 && !sends);expect_clean();
    }
    /* Coalesced TCP input is not deduplicated, and a short recv advances only
     * the returned bytes rather than the previously advertised RX count. */
    for (uint16_t limit = 1; limit <= expected.len; ++limit) {
        reset();recv_limit = limit;
        tcp_arrive(expected.bytes, expected.len);service();
        for (uint32_t turns = 0; active_dma_len && turns <= expected.len; ++turns)
            complete_uart();
        expect_bytes(&uart_wire, expected.bytes, expected.len);
        assert(uart_starts == (expected.len + limit - 1) / limit);
        expect_clean();
    }
    /* The original 8192-byte DMA chunk and its tail keep their byte order. */
    uint8_t large[BRIDGE_TX_CHUNK + 37];
    for (uint32_t i = 0; i < sizeof(large); ++i) large[i] = (uint8_t)(i * 37u + i / 256u);
    reset();tcp_arrive(large, sizeof(large));service();
    assert(active_dma_len == BRIDGE_TX_CHUNK);
    complete_uart();assert(active_dma_len == 37);complete_uart();
    expect_bytes(&uart_wire, large, sizeof(large));expect_clean();
''')

    def test_delayed_split_responses_and_send_backpressure_keep_exact_stream(self):
        run_scenario(r'''
    for (uint32_t split = 1; split < sizeof(response_a); ++split) {
        reset();tcp_arrive(ping, sizeof(ping));service();complete_uart();
        now = 1; /* Master times out and sends its next instruction. */
        assert(peer_output[0].len == 0);
        tcp_arrive(read_request, sizeof(read_request));service();
        /* A late response cannot steal tx_buf or stage before physical TC. */
        now = 7;uart_arrive(response_a, split);service();
        assert(!sends && active_dma_len == sizeof(read_request));
        dma_tc = 1;service();assert(!sends);
        usart_tc = 1;service();
        assert(sends == 1 && pending_send_len == split);
        assert(bridge.rx_consumed_total == split);
        /* The consumed ring bytes can change without mutating pending SEND. */
        memset(bridge.rx_ring, 0xa5, split);service();
        now = 25;uart_arrive(response_a + split, sizeof(response_a) - split);
        uart_arrive(response_b, sizeof(response_b));
        tcp_arrive(ping, sizeof(ping));
        for (unsigned i = 0; i < 10; ++i) service();
        assert(sends == 1 && uart_starts == 2);
        assert(socket_input.len - socket_cursor == sizeof(ping));
        complete_send();
        assert(bridge.rx_consumed_total == split); /* No terminal double-consume. */
        service();assert(sends == 2 && uart_starts == 2);
        complete_send();service();assert(uart_starts == 3);complete_uart();
        stream_t responses = {0};
        append(&responses, response_a, sizeof(response_a));
        append(&responses, response_b, sizeof(response_b));
        expect_bytes(&peer_output[0], responses.bytes, responses.len);
        expect_bytes(&uart_wire, socket_input.bytes, socket_input.len);
        assert(bridge.rs485_to_eth == responses.len);
        assert(!closes && !dropped_rx);expect_clean();
    }
''')

    def test_disconnect_during_uart_tx_quarantines_old_response_before_reconnect(self):
        run_scenario(r'''
    reset();tcp_arrive(ping, sizeof(ping));service();
    state = SOCK_CLOSED;service();assert(state == SOCK_LISTEN);
    peer = 1;state = SOCK_ESTABLISHED;
    tcp_arrive(read_request, sizeof(read_request));
    tcp_arrive(read_request, sizeof(read_request));
    now = 1;service();
    assert(uart_starts == 1 && !s_tcp_handoff_started[0]);
    now = 100;dma_tc = 1;service();
    assert(uart_starts == 1 && !s_tcp_handoff_started[0]);
    usart_tc = 1;service();
    assert(s_tcp_handoff_start_ms[0] == 100 && uart_starts == 1);
    uart_arrive(response_a, 4);now = 101;service();
    uart_arrive(response_a + 4, sizeof(response_a) - 4);now = 349;service();
    assert(uart_starts == 1 && !sends && dropped_rx == sizeof(response_a));
    now = 350;service();
    assert(uart_starts == 2 && active_dma_len == 2 * sizeof(read_request));
    complete_uart();
    uart_arrive(response_b, sizeof(response_b));service();complete_send();
    expect_bytes(&uart_wire, socket_input.bytes, socket_input.len);
    assert(peer_output[0].len == 0);
    expect_bytes(&peer_output[1], response_b, sizeof(response_b));
    assert(sends == 1);expect_clean();
''')

    def test_ambiguous_send_never_replays_into_reconnected_peer(self):
        run_scenario(r'''
    /* Either delivery outcome is possible after SEND. Neither is retryable. */
    for (unsigned delivered_before_failure = 0; delivered_before_failure < 2; ++delivered_before_failure) {
        reset();uart_arrive(response_a, sizeof(response_a));service();
        assert(pending_send_len == sizeof(response_a));
        if (delivered_before_failure)
            append(&peer_output[0], pending_send, pending_send_len);
        memset(bridge.rx_ring, 0xa5, sizeof(response_a));
        poll_result = WIZNET_ASYNC_TX_POLL_AMBIGUOUS;service();
        assert(state == SOCK_LISTEN && closes == 1 && sends == 1);
        assert(bridge.net_tx_ambiguous == 1 && !pending_send_len);
        poll_result = WIZNET_ASYNC_TX_POLL_PENDING;
        peer = 1;state = SOCK_ESTABLISHED;
        tcp_arrive(ping, sizeof(ping));service();
        uart_arrive(response_a, sizeof(response_a));now = 249;service();
        assert(!uart_starts && sends == 1);
        now = 250;service();complete_uart();
        uart_arrive(response_b, sizeof(response_b));service();complete_send();
        assert(sends == 2 && uart_starts == 1);
        assert(peer_output[0].len == delivered_before_failure * sizeof(response_a));
        if (delivered_before_failure)
            expect_bytes(&peer_output[0], response_a, sizeof(response_a));
        expect_bytes(&peer_output[1], response_b, sizeof(response_b));
        expect_bytes(&uart_wire, ping, sizeof(ping));expect_clean();
    }
''')


if __name__ == "__main__":
    unittest.main()
