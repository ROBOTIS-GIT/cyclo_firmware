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

BASE = """## v1.0.0
### K1 HAT H5 (FW1)
- First bridge.
### K1 HAT C5 (FW1)
- First power controller.
### CYCLO IMU H5 (FW1)
- First IMU.
"""
POWER_CHANGE = """## v1.0.1
### K1 HAT C5 (FW2)
- Improve battery reporting.
"""
GENERAL = """### General

- Update the installation guide.
"""
GENERAL_RELEASE = "## v1.0.1\n" + GENERAL


def write_versions(root, **versions):
    for product, version in versions.items():
        header, macro = check_images.VERSION_HEADERS[product]
        path = root / "products" / product / "app" / header
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(f"#define {macro} {version}u\n")


class ChangelogTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        write_versions(self.root, k1_hat_h5=1, k1_hat_c5=2, cyclo_imu_h5=1)
        self.changelog = POWER_CHANGE + BASE
        self.published = {
            "schema": 1, "kind": "release", "role": "product-application", "tag": "v1.0.0",
            "commit": COMMIT,
            "boards": {board: {"fw": 1} for board in
                       ("k1_hat_h5-rev05", "k1_hat_h5-rev07", C5, "k1_hat_c5-rev07", IMU)},
        }

    def check(self, text, **options):
        return package.check_changelog(text, root=self.root, **options)

    def packaged_changes(self, changelog, c5_fw):
        (self.root / "CHANGELOG.md").write_text(changelog)
        apps = {board: board.encode() for board in self.published["boards"]}
        meta = {"git_revision": COMMIT[:12], "flags": 0,
                "sensor_to_body_qualification": "PRODUCTION", "qualification_marking": "PRODUCTION"}
        with patch.object(package, "imu_manifest", return_value=meta):
            for release in (False, True):
                files = package.bundle(COMMIT, "compiler", apps, {}, release=release, root=self.root)
                manifest = json.loads(files["manifest.json"])
                self.assertEqual(set(manifest["boards"]), set(apps))
                for board, image in apps.items():
                    info = verify(manifest, board, image, require_release=release)
                    self.assertEqual(info["fw"], c5_fw if board.startswith("k1_hat_c5-") else 1)
                    self.assertEqual(files[info["file"]], image)
        notes = files["RELEASE_NOTES.md"].decode()
        for info in manifest["boards"].values():
            self.assertIn(f"/releases/download/v1.0.1/{info['file']})", notes)
        return notes.split("## Changes\n\n")[1].strip()

    def test_one_change_still_packages_every_board(self):
        self.assertEqual(self.packaged_changes(self.changelog, 2),
                         "### K1 HAT C5\n\n- Improve battery reporting.")

    def test_general_only_keeps_all_firmware_versions(self):
        write_versions(self.root, k1_hat_c5=1)
        text = GENERAL_RELEASE + BASE
        self.check(text, tag="v1.0.1", published=self.published)
        self.assertEqual(self.packaged_changes(text, 1), GENERAL.strip())
        # The next product release can use a General-only release as its baseline.
        write_versions(self.root, k1_hat_c5=2)
        next_release = POWER_CHANGE.replace("v1.0.1", "v1.0.2") + text
        published = {**self.published, "tag": "v1.0.1"}
        self.assertEqual(set(self.check(next_release, published=published)[1]), {"k1_hat_c5"})

    def test_general_and_product_notes_appear_once_in_release_order(self):
        text = POWER_CHANGE + GENERAL + "### K1 HAT H5 (FW1)\nNo changes.\n" + BASE
        self.check(text, published=self.published)
        self.assertEqual(self.packaged_changes(text, 2),
                         GENERAL + "\n### K1 HAT C5\n\n- Improve battery reporting.")

    def test_general_cannot_replace_a_product_change(self):
        with self.assertRaisesRegex(SystemExit, "K1 HAT C5"):
            self.check(GENERAL_RELEASE + BASE)
        latest = GENERAL_RELEASE.replace("v1.0.1", "v1.0.2")
        with self.assertRaisesRegex(SystemExit, "missing changes for K1 HAT C5"):
            self.check(latest + self.changelog, published=self.published)
        with self.assertRaisesRegex(SystemExit, "CYCLO IMU H5"):
            self.check(POWER_CHANGE + GENERAL + BASE.split("### CYCLO")[0])

    def test_general_requires_one_nonempty_unversioned_section(self):
        write_versions(self.root, k1_hat_c5=1)
        for bad in ("### General\n", "### General\n- No changes.\n", GENERAL + GENERAL,
                    "### General (FW1)\n- Build changes.\n", "### General\n   \n",
                    "### K1 HAT C5 (FW1)\nNo changes.\n"):
            with self.subTest(bad=bad), self.assertRaises(SystemExit):
                self.check("## v1.0.1\n" + bad + BASE)

    def test_skipped_products_inherit_their_own_last_version(self):
        write_versions(self.root, k1_hat_h5=2, k1_hat_c5=3)
        changes = ("## v1.1.1\n### K1 HAT C5 (FW3)\n- Improve polling.\n"
                   "## v1.1.0\n### K1 HAT H5 (FW2)\n- Update bridge.\n" + self.changelog)
        self.assertEqual(self.check(changes), ("v1.1.1", {"k1_hat_c5": "- Improve polling."}))
        with self.assertRaisesRegex(SystemExit, "decreased"):
            self.check(changes.replace("FW3", "FW1"))

    def test_missing_and_invalid_product_entries(self):
        for bad in (BASE, POWER_CHANGE, "## v1.0.1\n" + BASE,
                    POWER_CHANGE.replace("FW2", "FW1") + BASE,
                    POWER_CHANGE.replace("FW2", "FW256") + BASE,
                    POWER_CHANGE.replace("C5", "Unknown") + BASE,
                    POWER_CHANGE.replace("- Improve battery reporting.", "") + BASE,
                    POWER_CHANGE.replace("- Improve battery reporting.", "No changes.") + BASE,
                    POWER_CHANGE + "### K1 HAT C5 (FW2)\n- Duplicate.\n" + BASE):
            with self.subTest(bad=bad), self.assertRaises(SystemExit):
                self.check(bad)
        write_versions(self.root, k1_hat_h5=2)
        with self.assertRaisesRegex(SystemExit, "K1 HAT H5"):
            self.check(self.changelog)

    def test_new_product_requires_an_entry(self):
        old = BASE.split("### CYCLO")[0]
        with self.assertRaisesRegex(SystemExit, "CYCLO IMU H5"):
            self.check(POWER_CHANGE + old)
        text = POWER_CHANGE + "### CYCLO IMU H5 (FW1)\n- Add IMU.\n" + old
        published = {**self.published, "boards": self.published["boards"].copy()}
        del published["boards"][IMU]
        self.assertIn("cyclo_imu_h5", self.check(text, published=published)[1])

    def test_ci_requires_all_changes_since_the_published_release(self):
        write_versions(self.root, k1_hat_h5=2)
        latest = "## v1.0.2\n### K1 HAT H5 (FW2)\n- Update bridge.\n"
        # The C5 change was recorded, but its release was never published.
        with self.assertRaisesRegex(SystemExit, "missing changes for K1 HAT C5"):
            self.check(latest + self.changelog, published=self.published)
        combined = latest + POWER_CHANGE.split("\n", 1)[1] + BASE
        self.assertEqual(set(self.check(combined, published=self.published)[1]),
                         {"k1_hat_h5", "k1_hat_c5"})

    def test_published_baseline_and_rebuilding_the_current_candidate(self):
        self.check(self.changelog, tag="v1.0.1", published=self.published)
        write_versions(self.root, k1_hat_c5=1)
        self.check(BASE, published=self.published)
        with self.assertRaisesRegex(SystemExit, "already been published"):
            self.check(BASE, tag="v1.0.0", published=self.published)

    def test_published_commit_and_pcb_identity(self):
        for commit in (None, "0" * 40, "x" * 40, COMMIT[:12]):
            with self.subTest(commit=commit), self.assertRaisesRegex(SystemExit, "invalid published commit"):
                self.check(self.changelog, published={**self.published, "commit": commit})
        boards = self.published["boards"].copy()
        del boards["k1_hat_h5-rev07"]
        self.check(self.changelog, published={**self.published, "boards": boards})
        for board in ("k1_hat_h5-bogus", "cyclo_imu_h5-rev05"):
            with self.subTest(board=board), self.assertRaisesRegex(SystemExit, "invalid published board"):
                self.check(self.changelog, published={**self.published, "boards": {**boards, board: {"fw": 1}}})

    def test_ci_rejects_a_modified_baseline_or_broken_manifest(self):
        # Editing a historical entry cannot disguise a missing version bump in the latest entry.
        write_versions(self.root, k1_hat_h5=2)
        edited = self.changelog.replace("H5 (FW1)\n- First bridge", "H5 (FW2)\n- First bridge")
        with self.assertRaisesRegex(SystemExit, "published manifest"):
            self.check(edited, published=self.published)
        write_versions(self.root, k1_hat_h5=1)
        for change in ({"kind": "candidate"}, {"tag": "v1.1.0"}, {"boards": {}},
                       {"boards": {**self.published["boards"], C5: {"fw": 2}}},
                       {"boards": {C5: {"fw": True}}}):
            with self.subTest(change=change), self.assertRaises(SystemExit):
                self.check(self.changelog, published={**self.published, **change})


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
""" + BASE
        versions = {"k1_hat_h5": 2, "k1_hat_c5": 1, "cyclo_imu_h5": 1}
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_versions(root, **versions)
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
            self.assertNotIn("No changes.", notes)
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
