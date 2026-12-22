# SPDX-License-Identifier: Apache-2.0
"""Pocket SD tests use synthetic data and a private temporary directory only."""
import json
from pathlib import Path
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/host"))
import stage_radio as radio

SCRIPT = ROOT / "scripts/robots/k1/flash_radiomaster.sh"
SERIAL = "SNPR50A0000"
NAME = SERIAL + "-2.10.0-POCKET.bin"


class Pocket(unittest.TestCase):
    def setUp(self):
        d = TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root = Path(d.name)
        self.card = self.root / "card"
        for folder in ("FIRMWARE", "MODELS", "RADIO", "SCRIPTS", "SOUNDS"):
            (self.card / folder).mkdir(parents=True)
        self.data = struct.pack("<II", 0x10010000, 0x8000101) + bytes(32768) + \
            b"edgetx-pocket-2.10.0\0K1BOOT: SNPR50A0000\0"
        self.src = self.root / "sdcard/FIRMWARE" / NAME
        self.src.parent.mkdir(parents=True)
        self.src.write_bytes(self.data)
        self.dst = self.card / "FIRMWARE" / NAME
        self.settings = ["MODELS/model00.yml", "RADIO/radio.yml", "RADIO/k1-radio-name.txt"]
        for path in self.settings:
            (self.card / path).write_text(SERIAL)
        m = patch.object(radio, "mount_id", return_value="test")
        m.start()
        self.addCleanup(m.stop)

    def test_script_plan_and_guards(self):
        command = [SCRIPT, SERIAL.lower(), "--package", self.root, "--sha256", radio.digest(self.data),
                   "--sd-root", self.card, "--json"]
        result = json.loads(subprocess.check_output(command))
        self.assertTrue(result["ok"])
        self.assertFalse(result["internalFlash"])
        for extra in (["--execute"], ["--execute", "--robot-off", "--confirm-serial", "SNPR50A0001"]):
            self.assertNotEqual(subprocess.run([*command, *extra], capture_output=True).returncode, 0)
        self.assertFalse(self.dst.exists())

    def test_pinned_pocket_package(self):
        image = self.src.with_name(SERIAL + "-2.12.6-POCKET.bin")
        data = self.data.replace(b"2.10.0", b"2.12.6 (3a446bf1)")
        image.write_bytes(data)
        command = [SCRIPT, SERIAL, "--package", self.root, "--json", "--sha256"]
        result = json.loads(subprocess.check_output([*command, radio.digest(data)]))
        self.assertEqual(result["target"], "FIRMWARE/" + image.name)
        # A bad digest must not trigger a fallback to the older file.
        self.assertNotEqual(subprocess.run([*command, radio.digest(self.data)],
                                           capture_output=True).returncode, 0)
        for invalid in (self.data, data.replace(b"2.12.6", b"2.12.60")):
            image.write_bytes(invalid)
            with self.assertRaisesRegex(ValueError, "version mismatch"):
                radio.check_image(image, SERIAL, radio.digest(invalid))

    def test_wrong_serial_hash_and_binary(self):
        for data in (self.data.replace(b"0000", b"0001"), self.data + b"K1BOOT: SNPR50A0001",
                     self.data.replace(b"pocket", b"other"), self.data[:40], bytes(40000)):
            self.src.write_bytes(data)
            with self.assertRaises(ValueError):
                radio.check_image(self.src, SERIAL, radio.digest(data))
        with self.assertRaisesRegex(ValueError, "SHA-256"):
            radio.check_image(self.src, SERIAL, "0" * 64)

    def test_backup_identity_and_idempotence(self):
        report = {}
        self.dst.write_bytes(b"old")
        self.assertEqual(radio.stage(self.card, NAME, SERIAL, self.data, report), "staged")
        self.assertEqual(self.dst.read_bytes(), self.data)
        self.assertEqual(Path(report["backup"]["file"]).read_bytes(), b"old")
        self.assertEqual(radio.stage(self.card, NAME, SERIAL, self.data, {}), "unchanged")
        for path in self.settings:
            self.assertEqual((self.card / path).read_text(), SERIAL)

    def test_wrong_card_or_symlink(self):
        with self.assertRaisesRegex(ValueError, "identity"):
            radio.stage(self.card, NAME, "SNPR50A9999", self.data, {})
        self.dst.symlink_to(self.card / "RADIO/radio.yml")
        with self.assertRaisesRegex(ValueError, "symlink"):
            radio.stage(self.card, NAME, SERIAL, self.data, {})

    def test_restore_after_readback_failure(self):
        self.dst.write_bytes(b"old")
        real = radio.replace

        def fault(path, data):
            real(path, data)
            if data == self.data:
                raise OSError("readback failure")

        with patch.object(radio, "replace", side_effect=fault), self.assertRaises(OSError):
            radio.stage(self.card, NAME, SERIAL, self.data, {})
        self.assertEqual(self.dst.read_bytes(), b"old")


if __name__ == "__main__":
    unittest.main()
