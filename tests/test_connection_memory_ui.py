from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QApplication

from controller.log_directory import (
    LOG_CONTAINER_DIRECTORY_NAME,
    TEMPERATURE_LOG_DIRECTORY_SETTING,
    TEMPERATURE_LOG_SUBDIRECTORY_NAME,
)
from ui.main_window import MainWindow


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"


class ConnectionMemoryUiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.settings_path = self.root / "window.ini"
        self.settings = QSettings(str(self.settings_path), QSettings.IniFormat)
        self.log_directory = (
            self.root
            / LOG_CONTAINER_DIRECTORY_NAME
            / TEMPERATURE_LOG_SUBDIRECTORY_NAME
        )
        self.settings.setValue(
            TEMPERATURE_LOG_DIRECTORY_SETTING,
            str(self.log_directory),
        )
        self.settings.sync()
        self.windows: list[MainWindow] = []

    def tearDown(self) -> None:
        for window in reversed(self.windows):
            window.close()
        self.temporary.cleanup()

    def _window(self, settings_path: Path | None = None) -> MainWindow:
        window = MainWindow(
            ARCHIVE,
            self.root / "data",
            settings=QSettings(str(self.settings_path), QSettings.IniFormat),
            connection_settings_path=settings_path or self.root / "missing.json",
            application_directory=self.root / "application",
        )
        self.windows.append(window)
        self.app.processEvents()
        return window

    def test_fresh_exe_uses_complete_bundled_connection_defaults(self) -> None:
        window = self._window()

        self.assertEqual(window.host_edit.text(), "10.21.33.103")
        self.assertEqual(window.port_spin.value(), 22)
        self.assertEqual(window.user_edit.text(), "user")
        self.assertEqual(window.auth_combo.currentData(), "password")
        self.assertEqual(window.password_edit.text(), "'")
        self.assertEqual(window.sudo_edit.text(), "'")
        self.assertEqual(window.key_edit.text(), "")
        self.assertEqual(window.remote_dir_edit.text(), "/home/user")
        self.assertIn("EXE", window.connection_source_label.text())

    def test_successful_profile_overrides_later_program_defaults(self) -> None:
        first = self._window()
        first.host_edit.setText("192.0.2.123")
        first.port_spin.setValue(2202)
        first.user_edit.setText("operator")
        first.password_edit.setText("new-ssh")
        first.sudo_edit.setText("new-sudo")
        first.remote_dir_edit.setText("/srv/operator")
        saved_profile = first._current_connection_profile()
        first._save_connection_settings(saved_profile)

        external_path = self.root / "new-version-defaults.json"
        external_path.write_text(
            """{
              "model_profiles": {
                "CD1": {"ssh_host": "198.51.100.10", "ssh_username": "new-default"},
                "M20": {"ssh_password": "changed-default", "sudo_password": "changed-sudo"}
              }
            }""",
            encoding="utf-8",
        )
        restored = self._window(external_path)

        self.assertEqual(restored.host_edit.text(), "192.0.2.123")
        self.assertEqual(restored.port_spin.value(), 2202)
        self.assertEqual(restored.user_edit.text(), "operator")
        self.assertEqual(restored.password_edit.text(), "new-ssh")
        self.assertEqual(restored.sudo_edit.text(), "new-sudo")
        self.assertEqual(restored.remote_dir_edit.text(), "/srv/operator")
        self.assertIn("上次连接成功", restored.connection_source_label.text())

    def test_failed_or_unconnected_edits_do_not_replace_saved_profile(self) -> None:
        first = self._window()
        original = first._current_connection_profile()
        original.update(
            {
                "host": "192.0.2.50",
                "ssh_password": "working-ssh",
                "sudo_password": "working-sudo",
            }
        )
        first._save_connection_settings(original)

        first.host_edit.setText("203.0.113.99")
        first.password_edit.setText("wrong-ssh")
        first.sudo_edit.setText("wrong-sudo")
        first._save_settings()
        first.settings.sync()

        restored = self._window()
        self.assertEqual(restored.host_edit.text(), "192.0.2.50")
        self.assertEqual(restored.password_edit.text(), "working-ssh")
        self.assertEqual(restored.sudo_edit.text(), "working-sudo")

    def test_automatically_detected_log_directory_is_remembered(self) -> None:
        fresh_settings_path = self.root / "fresh-log-window.ini"
        first_directory = (
            self.root
            / "first-root"
            / LOG_CONTAINER_DIRECTORY_NAME
            / TEMPERATURE_LOG_SUBDIRECTORY_NAME
        )
        later_default = (
            self.root
            / "later-default"
            / LOG_CONTAINER_DIRECTORY_NAME
            / TEMPERATURE_LOG_SUBDIRECTORY_NAME
        )

        with patch(
            "controller.log_directory.DEFAULT_TEMPERATURE_LOG_DIRECTORY",
            first_directory,
        ):
            first = MainWindow(
                ARCHIVE,
                self.root / "fresh-data",
                settings=QSettings(
                    str(fresh_settings_path), QSettings.IniFormat
                ),
                application_directory=self.root / "fresh-application",
            )
        self.windows.append(first)
        first.settings.sync()
        self.assertEqual(first.temperature_log_dir, first_directory.resolve())

        with patch(
            "controller.log_directory.DEFAULT_TEMPERATURE_LOG_DIRECTORY",
            later_default,
        ):
            restored = MainWindow(
                ARCHIVE,
                self.root / "restored-data",
                settings=QSettings(
                    str(fresh_settings_path), QSettings.IniFormat
                ),
                application_directory=self.root / "restored-application",
            )
        self.windows.append(restored)

        self.assertEqual(restored.temperature_log_dir, first_directory.resolve())
        self.assertNotEqual(restored.temperature_log_dir, later_default.resolve())


if __name__ == "__main__":
    unittest.main()
