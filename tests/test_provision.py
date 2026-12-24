# SPDX-License-Identifier: Apache-2.0
"""Use packed SWD data in RAM, loopback, a pseudo-terminal and the actual C loader."""
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from unittest import TestCase, main
from unittest.mock import patch


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from check_images import firmware_version, ROOT, image_path
from test_cli import CLI, HOST, Rig, UID

sys.path.insert(0, str(ROOT / "tools/host"))
from bundle import APP, BOOT, H5_EEPROM, TARGETS, h5_metadata
from commands import digest
import provision as job
import swd


class Memory:
    Operation = SimpleNamespace(ERASE="erase", PROGRAM="program")
    is_erase_all_supported = True
    is_flash = True
    start = BOOT

    def __init__(self, role):
        _, _, _, _, self.chip, self.kib = TARGETS[role]
        self.uid = UID if role != "c5" else UID[::-1]
        self.size = 8192 if role == "c5" else 1024
        self.length = self.kib * 1024
        self.data = bytearray(self.length)
        self.acr = 1 << 16
        self.events = []
        self.flash = self.memory_map = self
        self.failure = None

    def get_page_info(self, addr):
        return SimpleNamespace(base_addr=BOOT, size=self.size)

    def get_region_for_address(self, addr):
        return self

    def read32(self, addr):
        if addr == 0x44024000:
            return self.chip
        if addr == 0x40022000:
            return self.acr
        return struct.unpack_from("<I", self.uid, addr - 0x08fff800)[0]

    def read16(self, addr):
        assert addr == 0x08fff80c
        return self.kib

    def write32(self, addr, value):
        assert addr == 0x40022000
        self.events.append("acr")
        self.acr = value

    def read_memory_block8(self, addr, n):
        return self.data[addr-BOOT:addr-BOOT+n]

    def reset_and_halt(self):
        self.events.append("halt")

    def reset(self):
        self.events.append("reset")

    def init(self, operation):
        self.mode = operation

    def uninit(self):
        self.mode = None

    def cleanup(self):
        self.uninit()

    def program_page(self, addr, data):
        assert self.mode == "program" and len(data) % 16 == 0 and len(data) <= self.size
        self.events.append("program")
        self.data[addr-BOOT:addr-BOOT+len(data)] = bytes(data)
        if self.failure == "compare":
            self.data[0] ^= 1
            self.failure = None

    def erase_all(self):
        assert self.mode == "erase"
        self.events.append("erase")
        if self.failure == "erase":
            raise TimeoutError("uncertain erase")
        self.data[:] = b"\xff" * self.length
        if self.failure == "blank":
            self.data[-1] = 0


class Tests(TestCase):
    def test_conflicting_fixture_or_target(self):
        probes = [SimpleNamespace(unique_id=name) for name in ("AA", "BB")]
        for pins in ({"c5": "a", "h5": "BB"}, {"c5": "AA", "h5": "aa"}):
            with self.assertRaises(ValueError):
                swd.find_probes(probes, pins)
        with self.assertRaises(ValueError):
            swd.find_probes(probes * 2, {"imu": "AA"})
        for role, actual in (("h5", "c5"), ("c5", "h5")):
            with self.assertRaisesRegex(ValueError, "wrong MCU"):
                swd.inspect_target(role, Memory(actual))
        for role, wrong in [("h5", b"k1_imu_rev07"), ("imu", b"k1_hat_h5")]:
            target = Memory(role)
            target.data[40:40+len(wrong)] = wrong
            with self.assertRaisesRegex(ValueError, "opposite"):
                swd.inspect_target(role, target)
            self.assertFalse(target.events)
        target = Memory("imu")
        target.is_erase_all_supported = False
        with self.assertRaisesRegex(ValueError, "erase unavailable"):
            swd.inspect_target("imu", target)
        self.assertFalse(target.events)

    def test_stop_on_erase_or_readback_error(self):
        for failure in ("erase", "blank", "compare"):
            target = Memory("imu")
            target.failure = failure
            identity = swd.inspect_target("imu", target)
            with self.assertRaises((TimeoutError, ValueError)):
                swd.install("imu", target, identity, b"abc", b"abc", 1, lambda *args: None)
            self.assertEqual(target.events.count("erase"), 1)
            self.assertNotIn("reset", target.events)
            if failure != "compare":
                self.assertNotIn("program", target.events)

    def test_stale_or_pending_calibration(self):
        plan = {"devices": {"imu": {"board": "cyclo_imu_h5-rev07"}},
                "endpoint": {"port": "/dev/fake", "serial": "test"},
                "targets": {"imu": {"uid": UID.hex()}}}
        sample = bytearray(600)
        sample[28:40] = UID
        sample[12] = sample[192] = sample[316] = sample[576] = 1

        def read(op, *args):
            start, size = args[-3], args[-1]
            return {"result": {"bytes": sample[start:start+size]}}

        with patch.object(job, "cli", read):
            self.assertEqual(job.empty_imu(plan, 202)["level"], "empty")
            for addr in (13, 15, 26, 27, 28, 44, 130, 188, 189, 192, 193, 233, 234, 237, 317, 319, 577, 580):
                sample[addr] ^= 1
                with self.assertRaises(ValueError, msg=str(addr)):
                    job.empty_imu(plan, 202)
                sample[addr] ^= 1

    def test_h5_metadata_tracks_application_version(self):
        data = h5_metadata(b"image", 7)
        # Record headers are 28 bytes, with the key at byte 14.
        records = {struct.unpack_from("<H", data, pos + 14)[0]: data[pos+28:pos+32]
                   for pos in range(16, len(data), 32)}
        self.assertEqual(records[5], struct.pack("<I", 7))

    def exercise(self, tmp, kind, rev):
        hat = kind == "hat"
        role = "c5" if hat else "imu"
        argv = (["--board-revision", rev, "--c5-stlink", "AA", "--h5-stlink", "BB"] if hat else
                ["--stlink", "AA", "--port", "/dev/fake", "--usb-serial", "fake"])
        a = job.arguments(kind, ["--bundle", "unused", "--sha256", "a"*64, "--fixture", kind+"-"+rev,
                                 "--preflight", *argv])
        targets = {key: Memory(key) for key in a.serials}
        doc = {"boards": {}, "commit": "c"*40, "hardware": "unverified", "runtime": {}}
        for key in a.serials:
            product = TARGETS[key][0]
            pcb = f"{product}-{rev}"
            images = {}
            for section in ("app", "bootloader"):
                raw = image_path(ROOT, product, rev, section).read_bytes()
                name = pcb + "-" + section + ".bin"
                (tmp / name).write_bytes(raw)
                images[section] = {"bin": {"sha256": digest(raw), "file": name}}
            fw = firmware_version(product)
            doc["boards"][pcb] = {"images": images, "fw": fw}
            if key == "h5":
                app = tmp / images["app"]["bin"]["file"]
                subprocess.run(["tests/build/test_h5_metadata", app],
                               input=h5_metadata(app.read_bytes(), fw), check=True)
        plan = job.make_plan(a, doc)
        image = tmp / plan["devices"][role]["firmware"]["images"]["app"]["bin"]["file"]
        with Rig(image, hat) as rig:
            rig.hub[7] = rig.app[7] = 1
            rig.loader = True
            rig.app[12] = rig.app[192] = rig.app[316] = rig.app[576] = 1
            endpoint = {"host": HOST} if hat else {"port": rig.port, "serial": "fake"}

            def cli(name, *args, **options):
                args = list(map(str, args))
                # PTYs have no USB topology. Discovery and renumbering are tested separately.
                if "--usb-serial" in args:
                    index = args.index("--usb-serial")
                    del args[index:index+2]
                out = rig.run(*CLI, name, *args)
                if name == "flash":
                    assert rig.peer.returncode == 0  # C checked every byte against the same file.
                    targets[role].data[APP-BOOT:APP-BOOT+image.stat().st_size] = image.read_bytes()
                return out

            with (patch.object(swd, "attach", return_value=nullcontext(targets)),
                  patch.object(job, "endpoint", return_value=endpoint), patch.object(job, "HAT", HOST),
                  patch.object(job, "cli", cli)):
                checked = {}
                job.program(a, tmp, plan, checked)
                self.assertFalse(rig.packets)
                a.execute = True
                a.confirm_erase = checked["confirmErase"]
                target = targets[role]
                old = target.uid
                target.uid = b"x" * 12
                with self.assertRaisesRegex(ValueError, "preflight digest mismatch"):
                    job.program(a, tmp, plan, {})
                target.uid = old
                self.assertTrue(all(not t.events for t in targets.values()))
                result = {}
                job.program(a, tmp, plan, result)
                self.assertEqual(result["stage"], "verified")
                for key, target in targets.items():
                    self.assertEqual(target.events.count("erase"), 1)
                    self.assertEqual(target.events.count("reset"), 2)
                    self.assertEqual(result["readback"][key]["identity"]["id"], job.K1_IDS[key])
                if hat:
                    self.assertEqual(targets["c5"].acr, 0)
                    self.assertEqual(targets["h5"].data[H5_EEPROM-BOOT+208:H5_EEPROM-BOOT+224], b"\xff"*16)
                else:
                    self.assertEqual(result["calibration"]["backup"], "empty")

    def test_imu(self):
        with TemporaryDirectory() as tmp:
            self.exercise(Path(tmp), "imu", "rev07")

    def test_hat(self):
        for rev in ("rev05", "rev07"):
            with TemporaryDirectory() as tmp:
                self.exercise(Path(tmp), "hat", rev)


if __name__ == "__main__":
    main()
