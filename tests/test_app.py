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

    def test_release_bundle_uses_cd1_vendor_package_only(self) -> None:
        build_script = (
            Path(__file__).resolve().parents[1] / "build_exe.bat"
        ).read_text(encoding="utf-8")

        self.assertIn("SwingLegConsole_CD1_20260804_OneClick", build_script)
        self.assertIn("--add-data \"%CD%\\resources;resources\"", build_script)
        self.assertIn("--clean", build_script)
        self.assertNotIn("cd1_factory_joint_isolator.cpp", build_script)
        self.assertNotIn("cd1_raw_command_snapshot.py", build_script)
        self.assertNotIn("cd1_joint_motion_test.txt;payload", build_script)
        self.assertNotIn("cd1_direct_controller.cpp;payload", build_script)
        self.assertNotIn("cd1_cycle_controller.cpp;payload", build_script)

    def test_process_debug_failure_does_not_prevent_gui_startup(self) -> None:
        with patch("app.install_runtime_debug", side_effect=OSError("disk full")):
            self.assertFalse(install_runtime_debug_safely(Path("unused")))


if __name__ == "__main__":
    unittest.main()
