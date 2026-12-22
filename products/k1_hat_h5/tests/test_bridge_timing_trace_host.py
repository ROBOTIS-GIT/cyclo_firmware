"""Host protocol/ownership regressions; no network or physical timing claims."""
import contextlib
import importlib.util
import io
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import patch

PATH = Path(__file__).with_name("bridge_timing_trace.py")
spec = importlib.util.spec_from_file_location("timing_client", PATH)
trace = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trace)


class HostTrace(unittest.TestCase):
    def run_main(self, action, *, header_error=False, state=0, timeout=False, model=210):
        calls = []
        class Service:
            def __init__(self, *args, **kwargs):
                calls.append("open")
            def identity(self):
                calls.append("identity")
                return {"model": model, "firmware": 1}
            def header(self):
                calls.append("header")
                if header_error:
                    raise ValueError("unsupported ABI")
                return {"state": state, "cookie": 123}
            def command(self, *args):
                calls.append(("command", args))
                if timeout:
                    raise TimeoutError("outcome unknown")
            def close(self):
                calls.append("close")
        with patch.object(trace, "Service", Service), patch.object(sys, "argv", [str(PATH), action, "--cookie", "123"]), contextlib.redirect_stdout(io.StringIO()):
            try:
                trace.main()
            except (ValueError, TimeoutError) as error:
                return calls, error
        return calls, None

    def test_identity_works_without_additive_abi_or_writes(self):
        calls, error = self.run_main("identity", header_error=True)
        self.assertIsNone(error)
        self.assertEqual(calls, ["open", "identity", "close"])

    def test_unknown_abi_prevents_every_command(self):
        for action in ["arm", "freeze", "clear", "dump"]:
            calls, error = self.run_main(action, header_error=True)
            self.assertIsInstance(error, ValueError)
            self.assertFalse(any(isinstance(c, tuple) for c in calls))
            self.assertEqual(calls[-1], "close")

    def test_busy_capture_preserved(self):
        for state in [1, 2]:
            calls, error = self.run_main("arm", state=state)
            self.assertIsInstance(error, ValueError)
            self.assertFalse(any(isinstance(c, tuple) for c in calls))

    def test_arm_has_preflight_and_no_automatic_retry(self):
        calls, error = self.run_main("arm", timeout=True)
        self.assertIsInstance(error, TimeoutError)
        self.assertEqual(calls[:3], ["open", "identity", "header"])
        self.assertEqual(sum(isinstance(c, tuple) for c in calls), 1)
        self.assertEqual(calls[-1], "close")

    def test_wrong_hardware_is_rejected_before_header(self):
        for model in (213, 6040):
            with self.subTest(model=model):
                calls, error = self.run_main("arm", model=model)
                self.assertIsInstance(error, ValueError)
                self.assertEqual(calls, ["open", "identity", "close"])

    def test_wire_crc_length_stuffing_and_error_validation(self):
        data = b"\xff\xff\xfd\x01"
        raw = trace.packet(200, 0x55, b"\x00" + data)
        self.assertEqual(trace.parse_status(raw, 200), data)
        for invalid in [raw[:-1], raw[:-1] + bytes([raw[-1] ^ 1]), trace.packet(201, 0x55, b"\x00"), trace.packet(200, 0x55, b"\x04")]:
            with self.assertRaises(ValueError):
                trace.parse_status(invalid, 200)

    def test_decode_wrap_order_and_negative_receive(self):
        h = {"state": 2, "count": 2, "clock_hz": 250_000_000,
             "armed_cycle": 0xfffffff0, "duration_ms": 100}
        raw = struct.pack("<6I", 0, 0xfffffff8, 10 << 8, 63, 0, 1)
        raw += struct.pack("<6I", 1, 16, 11 << 8, 0xffffffff, 0, 1)
        rows = trace.decode_rows(h, raw)
        self.assertEqual(rows[1]["receive_result"], -1)
        self.assertLess(rows[0]["since_arm_us"], rows[1]["since_arm_us"])
        with self.assertRaises(ValueError):
            trace.decode_rows(h, raw[24:] + raw[:24])


if __name__ == "__main__":
    unittest.main()
