# SPDX-License-Identifier: Apache-2.0
"""Exercise distribution rules using synthetic bytes, without a board or compiler."""

from hashlib import sha256
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import check_images
import package_firmware as package
from verify_firmware import verify

COMMIT = "a" * 40
C5 = "k1_hat_c5-rev05"
IMU = "cyclo_imu_h5-rev07"


class PackageTest(unittest.TestCase):
    def setUp(self):
        self.apps = {C5: b"one", "k1_hat_c5-rev07": b"two"}
        self.notices = {"LICENSE": b"license", "THIRD_PARTY_NOTICES.txt": b"notices"}

    def files(self, *, release=False):
        return package.bundle(COMMIT, "test compiler", self.apps, self.notices, release=release)

    def test_candidate(self):
        files = self.files()
        manifest = json.loads(files["manifest.json"])
        self.assertEqual(manifest["kind"], "candidate")
        self.assertNotIn("hardware-checks.json", files)
        for board, image in self.apps.items():
            info = verify(manifest, board, image)
            self.assertEqual(files[info["file"]], image)
            with self.assertRaises(ValueError):
                verify(manifest, board, image, require_release=True)
        for board, data in ((C5, b"two"), (C5, b"onE"), (C5, b"on"), (IMU, b"one")):
            with self.subTest(board=board, data=data), self.assertRaises(ValueError):
                verify(manifest, board, data)

    def test_archive(self):
        files = self.files()
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "candidate.zip"
            package.write_zip(path, files)
            first = path.read_bytes()
            package.write_zip(path, dict(reversed(list(files.items()))))
            self.assertEqual(first, path.read_bytes())
            with ZipFile(path) as archive:
                self.assertCountEqual(archive.namelist(), files.keys())
                sums = archive.read("SHA256SUMS").decode().splitlines()
                self.assertEqual(sums, [f"{sha256(archive.read(k)).hexdigest()}  {k}"
                                        for k in sorted(files) if k != "SHA256SUMS"])

    def test_release_includes_all_apps(self):
        files = self.files(release=True)
        manifest = json.loads(files["manifest.json"])
        self.assertEqual(set(manifest["boards"]), set(self.apps))
        self.assertNotIn("hardware-checks.json", files)
        for board, image in self.apps.items():
            info = verify(manifest, board, image, require_release=True)
            self.assertEqual(files[info["file"]], image)
            self.assertNotIn("hardware", info)
        info = manifest["boards"][C5]
        notes = files["RELEASE_NOTES.md"].decode()
        self.assertTrue(notes.startswith("## " + manifest["tag"] + "\n"))
        self.assertIn(f"| K1 HAT C5 | 213 | REV05 | {info['fw']} |", notes)
        self.assertIn(f"/releases/download/{manifest['tag']}/{info['file']})", notes)
        self.assertIn(f"/blob/{manifest['tag']}/docs/flashing.md#update-only-the-app", notes)
        self.assertIn("REV07", notes)
        self.assertIn("k1_hat_c5-rev07", notes)
        self.assertNotIn("CYCLO IMU H5", notes)

    def test_product_versions_are_independent_of_release_tag(self):
        entry = """## v1.2.0
### K1 HAT H5 (FW2)
- Updated bridge.
### K1 HAT C5 (FW1)
- No changes.
### CYCLO IMU H5 (FW1)
- No changes.
"""
        versions = {"k1_hat_h5": 2, "k1_hat_c5": 1, "cyclo_imu_h5": 1}
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for product, version in versions.items():
                header, macro = check_images.VERSION_HEADERS[product]
                path = root / "products" / product / "app" / header
                path.parent.mkdir(parents=True)
                path.write_text(f"#define {macro} {version}u\n")
            (root / "CHANGELOG.md").write_text(entry)
            files = package.bundle(COMMIT, "compiler", {"k1_hat_h5-rev05": b"hub"}, self.notices, root=root)
            info = json.loads(files["manifest.json"])["boards"]["k1_hat_h5-rev05"]
            self.assertEqual(info["fw"], 2)
            self.assertIn("-fw2-", info["file"])
            boards = {"k1_hat_h5-rev05": {"model": 210, "fw": 2, "file": "hub.bin"},
                      C5: {"model": 213, "fw": 1, "file": "power.bin"}}
            tag, notes = package.release_notes(entry, boards, "v1.2.0", root=root)
            self.assertEqual(tag, "v1.2.0")
            self.assertIn("H5 | 210 | REV05 | 2 |", notes)
            self.assertIn("C5 | 213 | REV05 | 1 |", notes)
            self.assertNotIn("IMU", notes)
            for bad in (entry.replace("FW2", "FW1"), entry + entry,
                        entry.replace("v1.2.0", "v1.02.0"), entry + "## v2.0.0\n",
                        entry.replace("- Updated bridge.", ""), entry.split("### CYCLO")[0]):
                with self.subTest(bad=bad), self.assertRaises(SystemExit):
                    package.release_notes(bad, boards, root=root)
            with self.assertRaises(SystemExit):
                package.release_notes(entry, boards, "v1.1.0", root=root)

    def test_invalid_version_header(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = root / "products/k1_hat_h5/app/Core/Inc/hub_settings.h"
            path.parent.mkdir(parents=True)
            for value in ("", "0", "256", "01", "1+1", "1\n#define FW_VER 2"):
                path.write_text(f"#define FW_VER {value}\n")
                with self.subTest(value=value), self.assertRaises(SystemExit):
                    check_images.firmware_version("k1_hat_h5", root)

    def test_imu_release_requires_production_metadata(self):
        self.apps[IMU] = b"imu"
        meta = {"git_revision": COMMIT[:12], "flags": 3,
                "sensor_to_body_qualification": "DEFERRED_HW_SIX_FACE",
                "qualification_marking": "CHARACTERIZATION_ONLY;ATTITUDE_UNQUALIFIED"}
        with patch.object(package, "imu_manifest", return_value=meta):
            candidate = json.loads(self.files()["manifest.json"])
            self.assertEqual(candidate["boards"][IMU]["imu_manifest"], meta)
            with self.assertRaises(SystemExit):
                self.files(release=True)
            meta.update(flags=0, sensor_to_body_qualification="PRODUCTION", qualification_marking="PRODUCTION")
            self.files(release=True)
            for bit in (0, 1, 6):
                meta["flags"] = 1 << bit
                with self.subTest(bit=bit), self.assertRaises(SystemExit):
                    self.files(release=True)
            for bit in (2, 3, 5, 14):
                meta["flags"] = 1 << bit
                with self.subTest(bit=bit), self.assertRaises(SystemExit):
                    self.files()
            meta.update(flags=0, git_revision="unknown")
            with self.assertRaises(SystemExit):
                self.files()


if __name__ == "__main__":
    unittest.main()
