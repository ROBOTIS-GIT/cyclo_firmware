# SPDX-License-Identifier: Apache-2.0
"""Check CI impact reports without contacting GitHub or building firmware."""

from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import report_library_impact as impact

BASE = "a" * 40
PUBLISHED = {
    "commit": "b" * 40, "schema": 1, "kind": "release", "role": "product-application",
    "tag": "v1.0.0", "boards": {f"{key}-rev07": {"fw": 1} for key in impact.PRODUCT_NAMES},
}
DXL = "dxl_slave/src/dxl_slave.c"
UART = "dxl_stm32_uart_lpdma/src/dxl_stm32_uart_lpdma.c"
LOADER = "bootloader/src/bootloader.c"


class ImpactTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        for product in impact.PRODUCT_NAMES:
            app = root / "products" / product / "app/build"
            loader = root / "products" / product / "bootloader/build"
            for folder in (app / "rev05", app / "rev07", app / "profile", loader):
                folder.mkdir(parents=True)
            # Include GCC continuation lines, -MP targets and both Make and CMake paths.
            (app / "rev07/a.d").write_text(
                f"x.o: ../../../libs/{DXL} \\\n ../../../libs/dxl_slave/include/dxl_slave.h\n"
                "../../../libs/unused/header.h:\n")
            (app / "profile/a.d").write_text("x.o: ../../../libs/profile_only/x.c\n")
            if product != "k1_hat_h5":
                (app / "rev07/b.c.obj.d").write_text(f"work/libs/fake/x.obj: /work/libs/{UART}\n")
            (loader / "load.d").write_text(f"x.o: ../../../libs/{LOADER}\n")
        (root / "products/k1_hat_c5/app/build/rev05/a.d").write_text(f"y.o: /work/libs/{DXL}\n")
        self.inputs = impact.library_dependencies(root)

    def test_product_and_image_boundaries(self):
        targets = impact.affected_targets(["libs/" + p for p in (DXL, UART, LOADER)], self.inputs)
        self.assertEqual(targets["dxl_slave"], ({f"{p}/app" for p in impact.PRODUCT_NAMES}, False))
        self.assertEqual(targets["dxl_stm32_uart_lpdma"], ({"k1_hat_c5/app", "cyclo_imu_h5/app"}, False))
        self.assertEqual(targets["bootloader"], ({f"{p}/bootloader" for p in impact.PRODUCT_NAMES}, False))
        self.assertEqual(self.inputs["k1_hat_c5/app"],
                         sorted([DXL, UART, "dxl_slave/include/dxl_slave.h"]))

    def test_one_notification_for_multiple_files_and_revisions(self):
        changes = ["libs/" + DXL, "libs/dxl_slave/include/dxl_slave.h"]
        with patch.object(impact, "firmware_version", side_effect=lambda p, root: 2 if p == "k1_hat_c5" else 1):
            lines, notices = impact.report(BASE, changes, self.inputs, PUBLISHED)
        self.assertEqual(len(notices), 1)
        self.assertEqual(notices[0].count("K1 HAT C5"), 1)
        self.assertIn("K1 HAT C5 (FW1 → FW2)", notices[0])
        self.assertIn("K1 HAT H5 (FW1 unchanged)", notices[0])
        self.assertIn("v1.0.0", "\n".join(lines))

    def test_ignore_docs_tests_and_non_library_edits(self):
        paths = ["products/k1_hat_c5/app/main.c", "README.md", "libs/imu_vqf/README.md",
                 "libs/dxl_slave/test/test.c", "libs/dxl_slave/examples/servo.c"]
        self.assertEqual(impact.affected_targets(paths, self.inputs), {})

    def test_product_build_edits_need_manual_review(self):
        lines, _ = impact.report(BASE, ["products/k1_hat_c5/app/CMakeLists.txt"], self.inputs, PUBLISHED)
        self.assertIn("Product build files changed", "\n".join(lines))

    def test_deletions_source_lists_and_unmapped_libraries_are_explicit(self):
        for path in ("src/removed.c", "sources.txt"):
            impact_map = impact.affected_targets(["libs/dxl_slave/" + path], self.inputs)
            self.assertEqual(impact_map["dxl_slave"], ({f"{p}/app" for p in impact.PRODUCT_NAMES}, True))
        _, notices = impact.report(BASE, ["libs/new\n::warning::bad/src/a.c"], self.inputs, {})
        self.assertIn("unmapped", notices[0])
        self.assertNotIn("\n", notices[0])

    def test_action_appends_markdown_and_emits_notice_in_log(self):
        with TemporaryDirectory() as tmp:
            summary = Path(tmp) / "summary"
            summary.write_text("Earlier results\n")
            inputs = Path(tmp) / "inputs.json"
            inputs.write_text(json.dumps(self.inputs))
            log = StringIO()
            with patch.dict(os.environ, GITHUB_STEP_SUMMARY=str(summary)), \
                    patch.object(sys, "argv", ["report", str(inputs)]), \
                    patch.object(impact, "changed_files", return_value=(BASE, ["libs/" + LOADER])), \
                    redirect_stdout(log):
                impact.main()
            self.assertIn("Earlier results\n## Shared library impact", summary.read_text())
            self.assertIn("| `bootloader` | — | K1 HAT H5", summary.read_text())
            self.assertNotIn("::notice", summary.read_text())
            self.assertEqual(log.getvalue().count("::notice title=Shared library impact::"), 1)

    @patch.object(subprocess, "run")
    def test_pr_and_push_use_event_base_and_releases_use_published_commit(self, run):
        run.return_value = subprocess.CompletedProcess([], 0, b"libs/old.c\0libs/new.c\0")
        for event, expected in ((BASE, BASE), ("0" * 40, PUBLISHED["commit"]), ("", PUBLISHED["commit"])):
            self.assertEqual(impact.changed_files(event, PUBLISHED), (expected, ["libs/old.c", "libs/new.c"]))
            self.assertIn("--no-renames", run.call_args.args[0])
        run.return_value = subprocess.CompletedProcess([], 1)
        self.assertEqual(impact.changed_files(BASE, {}), (None, []))
        self.assertIn("No comparison", impact.report(None, [], self.inputs, {})[0][-1])


if __name__ == "__main__":
    unittest.main()
