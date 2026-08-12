from __future__ import annotations

from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

from app import (
    ECAN_PACKAGE_NAME,
    OFFLINE_SMOKE_TEST_FLAG,
    find_cd1_runtime_directory,
    find_ecan_package,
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

    def test_release_bundle_is_signed_one_file_and_contains_all_upload_inputs(self) -> None:
        wrapper = (
            Path(__file__).resolve().parents[1] / "build_exe.bat"
        ).read_text(encoding="utf-8")
        build_script = (
            Path(__file__).resolve().parents[1] / "build_release.ps1"
        ).read_text(encoding="utf-8")
        preflight_script = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "check_release_signing.ps1"
        ).read_text(encoding="utf-8")

        self.assertIn("build_release.ps1", wrapper)
        self.assertIn("check_release_signing.ps1", wrapper)
        self.assertIn("CD1_SwingLegConsole_20260807", build_script)
        self.assertIn("CD1_SwingLegConsole_20260807_v$AppVersion", build_script)
        self.assertIn('[ValidateSet("1.6", "2.0", "2.1", "2.2", "2.3")]', build_script)
        self.assertIn('[string]$AppVersion = "2.3"', build_script)
        self.assertIn(
            "2B630ACAA26261990BE5FE0E0F9E4D92800A85356392F3F32C0E3630E74D0C21",
            build_script,
        )
        self.assertIn('if ($AppVersion -eq "2.3")', build_script)
        self.assertIn("Runtime7 hash mismatch", build_script)
        self.assertIn('$runtimeHook', build_script)
        self.assertIn("CD1_BUNDLED_APP_VERSION", build_script)
        self.assertIn("PublishUnsigned", build_script)
        self.assertIn("--onefile", build_script)
        self.assertIn("--noupx", build_script)
        self.assertIn("--version-file", build_script)
        self.assertIn('"resources") + ";resources"', build_script)
        self.assertIn('"payload") + ";payload"', build_script)
        self.assertIn('$runtimeBinary + ";7"', build_script)
        self.assertIn('$runtimeIni + ";7"', build_script)
        self.assertNotIn('$RuntimeDirectory + ";7"', build_script)
        self.assertIn(
            'ecanFile + ";resources"',
            build_script,
        )
        self.assertIn("--clean", build_script)
        self.assertIn('"swing_leg_run"', build_script)
        self.assertIn('"swing_leg_run.ini"', build_script)
        self.assertIn("Set-AuthenticodeSignature", build_script)
        self.assertIn("Get-AuthenticodeSignature", build_script)
        self.assertIn("CD1_SIGN_CERT_THUMBPRINT", build_script)
        self.assertIn("PYTHONHASHSEED", build_script)
        self.assertIn("SOURCE_DATE_EPOCH", build_script)
        self.assertIn("--offline-smoke-test", build_script)
        self.assertIn("release_backups", build_script)
        self.assertIn("previous-backup", build_script)
        self.assertIn("1.3.6.1.5.5.7.3.3", preflight_script)
        self.assertIn("HasPrivateKey", preflight_script)
        self.assertIn("LocalChainValid", preflight_script)
        self.assertIn("Get-AuthenticodeSignature", preflight_script)
        self.assertIn("CD1_SwingLegConsole_20260807_v1.5.1.exe", preflight_script)

        self.assertIn("filevers=($major, $minor, 0, 0)", build_script)
        self.assertIn("FileVersion', u'$appFileVersion'", build_script)
        self.assertIn("OriginalFilename', u'$appName.exe'", build_script)
        self.assertIn("ProductVersion', u'$AppVersion'", build_script)

    def test_frozen_app_finds_only_embedded_upload_inputs(self) -> None:
        project_root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as temp_dir:
            bundle = Path(temp_dir) / "onefile-extracted"
            (bundle / "resources").mkdir(parents=True)
            runtime_source = project_root.parent / "7"
            if not runtime_source.is_dir():
                runtime_source = project_root / "7"
            shutil.copytree(runtime_source, bundle / "7")
            embedded_ecan = bundle / "resources" / ECAN_PACKAGE_NAME
            embedded_ecan.write_bytes(b"embedded-ecan-test-package")
            with patch.object(sys, "frozen", True, create=True):
                self.assertEqual(find_ecan_package(bundle), embedded_ecan)
                self.assertEqual(
                    find_cd1_runtime_directory(bundle),
                    (bundle / "7").resolve(),
                )

    def test_process_debug_failure_does_not_prevent_gui_startup(self) -> None:
        with patch("app.install_runtime_debug", side_effect=OSError("disk full")):
            self.assertFalse(install_runtime_debug_safely(Path("unused")))


if __name__ == "__main__":
    unittest.main()
