from __future__ import annotations

from pathlib import Path
import unittest
from unittest.mock import patch

from app import (
    OFFLINE_SMOKE_TEST_FLAG,
    install_runtime_debug_safely,
    offline_smoke_test_requested,
)


class AppEntryPointTests(unittest.TestCase):
    def test_offline_smoke_flag_is_explicit_and_never_inferred(self) -> None:
        self.assertTrue(
            offline_smoke_test_requested([OFFLINE_SMOKE_TEST_FLAG])
        )
        self.assertFalse(offline_smoke_test_requested([]))
        self.assertFalse(offline_smoke_test_requested(["--help"]))

    def test_release_bundle_is_one_file_and_contains_all_upload_inputs(self) -> None:
        build_script = (
            Path(__file__).resolve().parents[1] / "build_exe.bat"
        ).read_text(encoding="utf-8")

        self.assertIn("CD1_SwingLegConsole_20260807", build_script)
        self.assertIn("--onefile", build_script)
        self.assertIn("--add-data \"%CD%\\resources;resources\"", build_script)
        self.assertIn("--add-data \"%CD%\\payload;payload\"", build_script)
        self.assertIn("--add-data \"%CD%\\..\\7;7\"", build_script)
        self.assertIn(
            "ecan-master.v2.3.7+4d8e15.arm64.2607241515.deb;resources",
            build_script,
        )
        self.assertIn("--clean", build_script)

    def test_process_debug_failure_does_not_prevent_gui_startup(self) -> None:
        with patch("app.install_runtime_debug", side_effect=OSError("disk full")):
            self.assertFalse(install_runtime_debug_safely(Path("unused")))


if __name__ == "__main__":
    unittest.main()
