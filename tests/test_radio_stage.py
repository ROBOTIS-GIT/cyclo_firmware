# SPDX-License-Identifier: Apache-2.0
"""Pocket SD tests use synthetic data and a private temporary directory only."""
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/host"))
import stage_radio as radio

MOUNT_ID = radio.mount_id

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
        data = self.data.replace(b"2.10.0", b"2.12.6 (66e8c14f)")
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

    def sd_package(self):
        """Package with a generic K1 image and one file of each kind."""
        root = self.root / "package"
        files = {"FIRMWARE/K1-2.12.6-POCKET.bin": self.data.replace(b"2.10.0", b"2.12.6"),
                 "MODELS/model00.yml": b"package model", "RADIO/k1-modes.txt": b"package modes",
                 "SCRIPTS/TELEMETRY/ROBOT.lua": b"package lua", "SOUNDS/en/k1activ_woman.wav": b"voice"}
        entries = []
        for target, data in files.items():
            path = root / "sdcard" / target
            path.parent.mkdir(parents=True)
            path.write_bytes(data)
            entries.append({"source": "sdcard/" + target, "target": target, "sha256": radio.digest(data),
                            "category": "firmware" if target.startswith("FIRMWARE") else "other"})
        # The tool never replaces the calibration and other radio settings.
        entries.append({"source": "missing", "target": "RADIO/radio.yml", "sha256": "", "category": "radio"})
        self.manifest = {"firmware": {"version": "2.12.6-selfbuild"}, "files": entries}
        (root / "manifest.json").write_text(json.dumps(self.manifest))
        return root, files

    def test_generic_package_image_name(self):
        root, files = self.sd_package()
        data = files["FIRMWARE/K1-2.12.6-POCKET.bin"]
        command = [SCRIPT, "--package", root, "--sha256", radio.digest(data), "--json"]
        result = json.loads(subprocess.check_output([*command, SERIAL]))
        self.assertEqual(result["target"], "FIRMWARE/K1-2.12.6-POCKET.bin")
        # The generic name never bypasses the serial check.
        self.assertNotEqual(subprocess.run([*command, "SNPR50A0001"], capture_output=True).returncode, 0)

    def test_all_copies_package_with_backup(self):
        root, files = self.sd_package()
        lua = self.card / "SCRIPTS/TELEMETRY/ROBOT.lua"
        lua.parent.mkdir()
        lua.write_bytes(b"old lua")
        lua.with_suffix(".luac").write_bytes(b"stale")
        extra = radio.package_files(root, "2.12.6")
        self.assertEqual(extra, {k: v for k, v in files.items() if not k.startswith("FIRMWARE")})
        report = {}
        self.assertEqual(radio.stage(self.card, NAME, SERIAL, self.data, report, extra, True), "staged")
        self.assertEqual(report["files"]["MODELS/model00.yml"], "replace")
        self.assertEqual(report["files"]["RADIO/k1-modes.txt"], "add")
        for target, data in extra.items():
            self.assertEqual((self.card / target).read_bytes(), data)
        self.assertEqual(self.dst.read_bytes(), self.data)
        self.assertFalse(lua.with_suffix(".luac").exists())
        backup = Path(report["backupFolder"])
        self.assertEqual((backup / "MODELS/model00.yml").read_text(), SERIAL)
        self.assertEqual((backup / "SCRIPTS/TELEMETRY/ROBOT.lua").read_bytes(), b"old lua")
        self.assertEqual((self.card / "RADIO/radio.yml").read_text(), SERIAL)
        self.assertEqual(radio.stage(self.card, NAME, SERIAL, self.data, {}, extra, True), "unchanged")
        self.assertEqual(len(list(self.card.glob("K1-backup-*"))), 1)

    def test_all_keeps_model_and_motion_list_by_default(self):
        extra = radio.package_files(self.sd_package()[0], "2.12.6")
        (self.card / "RADIO/k1-modes.txt").write_text("my motions")
        report = {}
        radio.stage(self.card, NAME, SERIAL, self.data, report, extra)
        self.assertEqual([report["files"][path] for path in radio.SETTINGS], ["keep", "keep"])
        self.assertEqual((self.card / "MODELS/model00.yml").read_text(), SERIAL)
        self.assertEqual((self.card / "RADIO/k1-modes.txt").read_text(), "my motions")
        self.assertEqual((self.card / "SCRIPTS/TELEMETRY/ROBOT.lua").read_bytes(), b"package lua")

    def test_all_prepares_a_stock_card(self):
        extra = radio.package_files(self.sd_package()[0], "2.12.6")
        (self.card / "RADIO/k1-radio-name.txt").unlink()
        with self.assertRaises(ValueError):
            radio.stage(self.card, NAME, SERIAL, self.data, {})
        # K1 firmware with a stock model would send the wrong channels.
        with self.assertRaisesRegex(ValueError, "--replace-settings"):
            radio.stage(self.card, NAME, SERIAL, self.data, {}, extra)
        self.assertFalse(self.dst.exists())
        radio.stage(self.card, NAME, SERIAL, self.data, {}, extra, True)
        self.assertEqual((self.card / "RADIO/k1-radio-name.txt").read_text().strip(), SERIAL)
        self.assertEqual((self.card / "MODELS/model00.yml").read_bytes(), b"package model")
        with self.assertRaisesRegex(ValueError, "identity"):
            radio.stage(self.card, NAME, "SNPR50A9999", self.data, {}, extra)

    def test_all_rejects_bad_packages(self):
        root, _ = self.sd_package()
        with self.assertRaisesRegex(ValueError, "version"):
            radio.package_files(root, "2.10.0")
        model = self.manifest["files"][1]
        for change in ({"sha256": "0" * 64}, {"target": "../model00.yml"}, {"target": "SCRIPTS/../RADIO/radio.yml"},
                       {"source": "../../card/RADIO/radio.yml", "sha256": radio.digest(SERIAL.encode())}):
            self.manifest["files"][1] = {**model, **change}
            (root / "manifest.json").write_text(json.dumps(self.manifest))
            with self.subTest(change), self.assertRaises(ValueError):
                radio.package_files(root, "2.12.6")

    def test_all_restores_every_file_after_a_failure(self):
        extra = radio.package_files(self.sd_package()[0], "2.12.6")
        real = radio.replace
        for error in (OSError, KeyboardInterrupt):
            def fault(path, data):
                real(path, data)
                if data == b"voice":
                    raise error

            report = {}
            with self.subTest(error), patch.object(radio, "replace", side_effect=fault):
                with self.assertRaises(error):
                    radio.stage(self.card, NAME, SERIAL, self.data, report, extra, True)
                self.assertTrue(report["restored"])
                self.assertEqual((self.card / "MODELS/model00.yml").read_text(), SERIAL)
                for path in ("SOUNDS/en/k1activ_woman.wav", "SCRIPTS/TELEMETRY/ROBOT.lua", "FIRMWARE/" + NAME):
                    self.assertFalse((self.card / path).exists(), path)

    def test_all_preview_does_not_write(self):
        extra = radio.package_files(self.sd_package()[0], "2.12.6")
        before = sorted(self.card.rglob("*"))
        for replace, action in ((False, "keep"), (True, "replace")):
            files = radio.compare(self.card, NAME, SERIAL, self.data, extra, replace)[1]
            self.assertEqual(files["MODELS/model00.yml"], action)
            self.assertEqual(files["FIRMWARE/" + NAME], "add")
        self.assertEqual(sorted(self.card.rglob("*")), before)

    def mounts(self, *roots):
        text = json.dumps({"filesystems": [{"target": str(root)} for root in roots]}) if roots else ""
        return patch.object(radio.subprocess, "run",
                            return_value=subprocess.CompletedProcess([], 0 if roots else 1, text, ""))

    def test_find_card_by_name(self):
        other = self.root / "other"
        (other / "RADIO").mkdir(parents=True)
        (other / "RADIO/k1-radio-name.txt").write_text("SNPR50A9999")
        with self.mounts(self.root / "missing", self.root, other, self.card):
            self.assertEqual(radio.find_card(SERIAL), self.card)
            with self.assertRaisesRegex(ValueError, "no mounted SD card is named SNPR50A0001.*findmnt"):
                radio.find_card("SNPR50A0001")
        with self.mounts(), self.assertRaisesRegex(ValueError, "no mounted SD card"):
            radio.find_card(SERIAL)
        (other / "RADIO/k1-radio-name.txt").write_text(SERIAL)
        with self.mounts(other, self.card), self.assertRaisesRegex(ValueError, "more than one.*--sd-root"):
            radio.find_card(SERIAL)

    def test_missing_card_is_explained(self):
        command = [SCRIPT, "SNPR50A0000", "--firmware", self.src, "--sha256", radio.digest(self.data),
                   "--robot-off", "--confirm-serial", SERIAL, "--execute", "--json"]
        result = subprocess.run(command, capture_output=True, text=True)
        self.assertEqual(result.returncode, 1)
        self.assertIn("no mounted SD card is named " + SERIAL, json.loads(result.stdout)["error"])

    def test_wrong_mount_is_explained(self):
        for root, reason in ((self.card, "no SD card is mounted at"), (self.root / "missing", "does not exist"),
                             (self.src, "is not a folder"), (Path("card"), "absolute")):
            with self.subTest(root), self.assertRaisesRegex(ValueError, reason):
                MOUNT_ID(root)
        mount = {"source": "/dev/null", "fstype": "vfat", "options": "rw", "maj:min": "8:1"}
        for change, reason in (({"fstype": "ext4"}, "not a FAT"), ({"options": "ro"}, "read-only")):
            text = json.dumps({"filesystems": [{**mount, **change}]})
            with self.subTest(change), patch.object(radio.subprocess, "run", return_value=
                                                    subprocess.CompletedProcess([], 0, text, "")):
                with self.assertRaisesRegex(ValueError, reason):
                    MOUNT_ID(self.card)

    def test_wrong_card_names_both_radios(self):
        with self.assertRaisesRegex(ValueError, SERIAL + ".*SNPR50A9999"):
            radio.card(self.card, "SNPR50A9999")
        (self.card / "RADIO/k1-radio-name.txt").unlink()
        with self.assertRaisesRegex(ValueError, "--all --replace-settings"):
            radio.card(self.card, SERIAL)

    def test_all_command_line(self):
        root, files = self.sd_package()
        image = self.src.with_name(SERIAL + "-2.12.6-POCKET.bin")
        image.write_bytes(files["FIRMWARE/K1-2.12.6-POCKET.bin"])
        command = [SCRIPT, SERIAL, "--firmware", image, "--package", root, "--json",
                   "--sha256", radio.digest(image.read_bytes())]
        self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
        result = json.loads(subprocess.check_output([*command, "--all"]))
        self.assertEqual(result["result"], "plan")
        self.assertEqual(result["files"]["SCRIPTS/TELEMETRY/ROBOT.lua"], "copy")
        self.assertEqual(result["files"]["MODELS/model00.yml"], "keep, or add if missing")
        self.assertIn("no mounted SD card", result["note"])
        result = json.loads(subprocess.check_output([*command, "--all", "--replace-settings"]))
        self.assertEqual(result["files"]["MODELS/model00.yml"], "copy")
        self.assertNotEqual(subprocess.run([*command[:4], *command[6:], "--replace-settings"],
                                           capture_output=True).returncode, 0)
        self.assertEqual(result["target"], "FIRMWARE/" + image.name)


class Build(unittest.TestCase):
    """Run the build script in a small Git tree with a stand-in for Docker."""

    def setUp(self):
        d = TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root = Path(d.name)
        self.script = self.root / "scripts/robots/k1/build_radiomaster.sh"
        self.script.parent.mkdir(parents=True)
        shutil.copy(ROOT / "scripts/robots/k1/build_radiomaster.sh", self.script)
        self.source = self.root / "external/edgetx-k1-custom"
        self.source.mkdir(parents=True)
        self.env = {**os.environ, "PATH": f"{self.root}:{os.environ['PATH']}"}
        self.output = self.root / "out/SNPR50A0001-2.12.6-POCKET.bin"

    def git(self, *args):
        return subprocess.check_output(["git", "-C", self.source, "-c", "user.name=test", "-c",
                                        "user.email=test@example.invalid", *args], text=True).strip()

    def commit(self):
        self.git("init", "-q")
        (self.source / "CMakeLists.txt").write_text("test")
        self.git("add", ".")
        self.git("commit", "-q", "-m", "test")
        return self.git("rev-parse", "--short=8", "HEAD")

    def docker(self, stamp, serial="SNPR50A0001", status=0):
        tool = self.root / "docker"
        tool.write_text("#!/bin/sh\n[ \"$1\" = run ] || exit 0\necho compiler output\n"
                        f"printf 'edgetx-pocket-2.12.6 ({stamp})\\0K1BOOT: {serial}\\0' > \"$OUT/firmware.bin\"\n"
                        f"exit {status}\n")
        tool.chmod(0o755)

    def run_script(self, *args):
        return subprocess.run([self.script, *args], env=self.env, capture_output=True, text=True)

    def test_builds_named_image(self):
        self.docker(self.commit())
        result = self.run_script("snpr50a0001")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(radio.digest(self.output.read_bytes()), result.stdout)
        self.assertIn("flash_radiomaster.sh SNPR50A0001", result.stdout)
        self.assertEqual([path.name for path in self.output.parent.iterdir()], [self.output.name])

    def test_rejects_wrong_input_and_output(self):
        for args in ((), ("SNPR50A1",), ("SNPR50A0001", "extra")):
            self.assertEqual(self.run_script(*args).returncode, 2)
        self.docker("0")
        self.assertIn("git submodule update --init", self.run_script("SNPR50A0001").stderr)
        stamp = self.commit()
        for values, reason in ((("0",), "Git stamp"), ((stamp, "SNPR50A0002"), "serial"),
                               ((stamp, "SNPR50A0001", 1), "compiler output")):
            self.docker(*values)
            result = self.run_script("SNPR50A0001")
            self.assertEqual(result.returncode, 1)
            self.assertIn(reason, result.stderr)
            self.assertFalse(self.output.exists())
        (self.source / "CMakeLists.txt").write_text("changed")
        self.assertIn("local changes", self.run_script("SNPR50A0001").stderr)


if __name__ == "__main__":
    unittest.main()
