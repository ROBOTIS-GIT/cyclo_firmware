#!/usr/bin/env python3
"""H5 RAM timing trace over configuration UDP 5008; no motor-bus requests.

Trace commands require the ABI exposed by a detailed profiling build.
No automatic command retries, clear, rearm, configuration writes or reset.
Run dump only after the trace is frozen and the timing measurement has ended.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import secrets
import socket
import struct
import time

BASE, COMMAND, WINDOW = 4096, 4176, 4192
MAGIC, ABI, ROW_SIZE, CAPACITY = 0x43525448, 1, 24, 2048
HEADER_NAMES = (
    "magic", "abi", "state", "clock_hz", "record_size", "capacity", "count",
    "generation", "cookie", "channel_mask", "armed_cycle", "frozen_cycle",
    "armed_ms", "frozen_ms", "duration_ms", "window_first", "stop_reason",
    "boot_id", "reserved0", "reserved1")
EVENTS = {1: "request_accepted", 2: "uart_dma_enabled", 3: "dma_tc_observed",
          4: "usart_tc_observed", 5: "rx_producer_observed", 6: "net_chunk_submitted",
          7: "net_chunk_completed", 8: "net_chunk_failed", 9: "rx_ready_observed",
          10: "receive_call_begin", 11: "receive_call_end", 12: "rx_stream_reset",
          13: "fault_before_recovery"}


def crc16(data):
    value = 0
    for byte in data:
        value ^= byte << 8
        for _ in range(8):
            value = ((value << 1) ^ (0x8005 if value & 0x8000 else 0)) & 0xffff
    return value


def packet(device_id, instruction, parameters=b""):
    body = (bytes([instruction]) + parameters).replace(b"\xff\xff\xfd", b"\xff\xff\xfd\xfd")
    frame = b"\xff\xff\xfd\x00" + bytes([device_id]) + struct.pack("<H", len(body) + 2) + body
    return frame + struct.pack("<H", crc16(frame))


def parse_status(frame, device_id):
    if len(frame) < 11 or frame[:4] != b"\xff\xff\xfd\x00" or frame[4] != device_id:
        raise ValueError("Invalid status header/device ID")
    if struct.unpack_from("<H", frame, 5)[0] + 7 != len(frame):
        raise ValueError("Invalid status length")
    if crc16(frame[:-2]) != struct.unpack_from("<H", frame, len(frame) - 2)[0]:
        raise ValueError("Invalid status CRC")
    body = frame[7:-2].replace(b"\xff\xff\xfd\xfd", b"\xff\xff\xfd")
    if len(body) < 2 or body[0] != 0x55 or body[1] != 0:
        raise ValueError("H5 status error: " + body.hex())
    return body[2:]


class Service:
    def __init__(self, host, port=5008, device_id=200, timeout=0.5):
        self.device_id = device_id
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout)
        self.sock.connect((host, port))  # accept datagrams only from this service

    def close(self):
        self.sock.close()

    def exchange(self, instruction, parameters=b""):
        self.sock.send(packet(self.device_id, instruction, parameters))
        try:
            raw = self.sock.recv(4096)
        except TimeoutError as exc:
            raise TimeoutError("No reply; command outcome may be unknown. Inspect before retrying.") from exc
        return parse_status(raw, self.device_id)

    def identity(self):
        data = self.exchange(1)
        if len(data) != 3:
            raise ValueError("Unexpected ping identity")
        model, firmware = struct.unpack("<HB", data)
        return {"model": model, "firmware": firmware}

    def read(self, address, length):
        data = self.exchange(2, struct.pack("<HH", address, length))
        if len(data) != length:
            raise ValueError("Short control-table read")
        return data

    def header(self):
        return parse_header(self.read(BASE, 80))

    def command(self, operation, cookie, argument=0, mask=0):
        data = struct.pack("<BBBBIII", 0x74, operation, mask, 0, cookie, argument, 0)
        result = self.exchange(3, struct.pack("<H", COMMAND) + data)
        if result:
            raise ValueError("Unexpected write response data")


def parse_header(raw):
    if len(raw) != 80:
        raise ValueError("Short trace header")
    header = dict(zip(HEADER_NAMES, struct.unpack("<20I", raw)))
    if (header["magic"], header["abi"], header["record_size"], header["capacity"]) != (MAGIC, ABI, ROW_SIZE, CAPACITY):
        raise ValueError("H5 timing trace ABI is unsupported by this firmware")
    if header["count"] > CAPACITY or header["state"] not in (0, 1, 2):
        raise ValueError("Invalid trace state/count")
    return header


def decode_rows(header, raw):
    if header["state"] != 2 or len(raw) != header["count"] * ROW_SIZE or not header["clock_hz"]:
        raise ValueError("Expected a complete frozen trace with a known clock")
    result = []
    previous_delta = -1
    for index, fields in enumerate(struct.iter_unpack("<6I", raw)):
        sequence, cycle, channel_event, value, rx_position, ingress = fields
        channel, event = channel_event & 255, channel_event >> 8
        delta = (cycle - header["armed_cycle"]) & 0xffffffff
        if sequence != index or channel >= 5 or event not in EVENTS or delta < previous_delta:
            raise ValueError("Invalid record order/event/channel")
        if delta * 1000 > (header["duration_ms"] + 1) * header["clock_hz"]:
            raise ValueError("Cycle trace exceeds the configured duration; clock/epoch ambiguous")
        previous_delta = delta
        row = dict(sequence=sequence, cycle=cycle, channel=channel, event=event,
                   event_name=EVENTS[event], value=value, rx_position=rx_position,
                   ingress_attempt=ingress, since_arm_us=delta * 1e6 / header["clock_hz"])
        if event == 11:
            row["receive_result"] = value if value < 0x80000000 else value - 0x100000000
        result.append(row)
    return result


def dump(service, cookie):
    header = service.header()
    if header["state"] != 2 or header["cookie"] != cookie:
        raise ValueError("Dump requires a frozen capture with the supplied cookie")
    raw = bytearray()
    for first in range(0, header["count"], 10):
        service.command(3, cookie, first)
        before = service.header()
        if before["state"] != 2 or before["cookie"] != cookie or before["window_first"] != first:
            raise ValueError("Capture/window changed; another collector may be active")
        # Clock, count, boot and freeze boundaries must also stay identical.
        stable = [k for k in HEADER_NAMES if k not in ("generation", "window_first")]
        if any(before[k] != header[k] for k in stable):
            raise ValueError("Capture identity changed")
        size = min(10, header["count"] - first) * ROW_SIZE
        page = service.read(WINDOW, size)
        if service.header() != before:
            raise ValueError("Interleaved collector/window selection; discard this dump")
        raw.extend(page)
    records = decode_rows(header, raw)
    return dict(header=header, raw_hex=raw.hex(), records=records,
                events=dict(Counter(r["event_name"] for r in records)),
                limits=["Software observation timestamps, not physical wire edges.",
                        "Ingress attempt is not a matched DXL transaction ID.",
                        "Network events describe chunks, not complete DXL responses.",
                        "Full buffer stops capture; records are not overwritten.",
                        "No clock synchronization with Orin. Zero boot_id is unknown."])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=["identity", "inspect", "arm", "freeze", "dump", "clear", "decode"])
    p.add_argument("--host", default="192.168.200.200")
    p.add_argument("--id", type=int, default=200)
    p.add_argument("--cookie", type=lambda s: int(s, 0))
    p.add_argument("--mask", type=lambda s: int(s, 0), default=31)
    p.add_argument("--duration-ms", type=int, default=1000)
    p.add_argument("--output", type=Path)
    p.add_argument("--input", type=Path)
    a = p.parse_args()
    if a.action == "decode":
        if not a.input:
            p.error("decode requires --input")
        data = json.loads(a.input.read_text())
        data["records"] = decode_rows(data["header"], bytes.fromhex(data["raw_hex"]))
    else:
        if a.action in ("freeze", "dump", "clear") and not a.cookie:
            p.error("this action requires the cookie printed by arm")
        if not 0 <= a.id <= 252 or not 1 <= a.mask <= 31 or not 1 <= a.duration_ms <= 4000:
            p.error("invalid ID, channel mask or duration")
        service = Service(a.host, device_id=a.id)
        try:
            identity = service.identity()
            if identity["model"] != 210:
                raise ValueError("Expected K1 HAT H5 model 210")
            if a.action == "identity":
                data = {"identity": identity, "host": a.host,
                        "collected_unix_ns": time.time_ns()}
                text = json.dumps(data, indent=2) + "\n"
                if a.output:
                    a.output.write_text(text)
                    print(json.dumps({"output": str(a.output), "records": 0}))
                else:
                    print(text, end="")
                return
            # Only the profiling build exposes this ABI. Check it before any trace write.
            initial = service.header()
            if a.action == "arm":
                if initial["state"] != 0:
                    raise ValueError("Trace is not idle; preserve the existing capture")
                a.cookie = a.cookie or secrets.randbelow(0xffffffff) + 1
                service.command(1, a.cookie, a.duration_ms, a.mask)
            elif a.action == "freeze":
                h = service.header()
                if h["cookie"] != a.cookie:
                    raise ValueError("Cookie mismatch")
                if h["state"] == 1:
                    try:
                        service.command(2, a.cookie)
                    except ValueError:
                        # The bounded buffer/deadline may have frozen just before the command.
                        h = service.header()
                        if h["cookie"] != a.cookie or h["state"] != 2:
                            raise
            elif a.action == "clear":
                service.command(4, a.cookie)
            data = dump(service, a.cookie) if a.action == "dump" else {"header": service.header()}
            data.update(identity=identity, host=a.host, collected_unix_ns=time.time_ns())
        finally:
            service.close()
    text = json.dumps(data, indent=2) + "\n"
    if a.output:
        a.output.write_text(text)
        print(json.dumps({"output": str(a.output), "records": len(data.get("records", []))}))
    else:
        print(text, end="")


if __name__ == "__main__":
    main()
