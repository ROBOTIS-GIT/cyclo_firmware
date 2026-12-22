# SPDX-License-Identifier: Apache-2.0
"""Exercise the production ZIP reader on a real offline provisioning candidate."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/host"))
from bundle import read_zip, verify_bundle
from commands import digest

BOARD = "k1_hat_h5-rev07"
OTHER = "k1_hat_h5-rev05"


class Bundle(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sha = digest(path.read_bytes())
        cls.source = read_zip(path, cls.sha)

    def setUp(self):
        d = TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.tmp = Path(d.name)
        self.files = self.source.copy()
        self.manifest = json.loads(self.files["manifest.json"])
        boards = self.manifest["boards"]
        self.images = boards[BOARD]["images"]
        self.manifest["boards"] = {BOARD: boards.pop(BOARD), **boards}

    def reject(self, message):
        self.files["manifest.json"] = json.dumps(self.manifest).encode()
        bad = self.tmp / "candidate.zip"
        with ZipFile(bad, "w") as z:
            for name, data in self.files.items():
                z.writestr(name, data)
        # Check inner consistency even if the caller supplies the modified ZIP's own hash.
        with self.assertRaisesRegex(ValueError, message):
            verify_bundle(bad, digest(bad.read_bytes()), self.tmp)

    def test_original(self):
        result = verify_bundle(path, self.sha, self.tmp)
        self.assertEqual(result, self.manifest)

    def test_transport_digest(self):
        with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
            verify_bundle(path, "0" * 64, self.tmp)

    def test_notice(self):
        self.files["LICENSE"] += b"?"
        self.reject("notice hash")

    def test_missing(self):
        del self.files[BOARD + "-app.elf"]
        self.reject("missing")

    def test_extra(self):
        self.files["../escape"] = b""
        self.reject("unexpected provisioning files")

    def test_runtime(self):
        self.manifest["runtime"]["packs"] = {}
        self.reject("runtime mismatch")

    def test_wrong_role(self):
        self.images["bootloader"]["role"] = "app"
        self.reject("unexpected role")

    def test_mixed_commits(self):
        self.images["app"]["commit"] = "f" * 40
        self.reject("unexpected role")

    def test_bad_loader_digest(self):
        self.files[BOARD + "-bootloader.bin"] += b"!"
        self.reject("hash mismatch")

    def test_other_revision_with_its_own_hashes(self):
        for ext in ("bin", "elf"):
            name = BOARD + "-app." + ext
            data = self.files[name] = self.files[OTHER + "-app." + ext]
            self.images["app"][ext].update(bytes=len(data), sha256=digest(data))
        self.reject("selected PCB")

    def test_wrong_elf(self):
        name = BOARD + "-app.elf"
        data = self.files[name] = self.files[OTHER + "-app.elf"]
        self.images["app"]["elf"].update(bytes=len(data), sha256=digest(data))
        self.reject("ELF load range|BIN differs from ELF")


if __name__ == "__main__":
    path = Path(sys.argv.pop(1))
    unittest.main()
