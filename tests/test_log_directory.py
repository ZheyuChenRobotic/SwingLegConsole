from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from controller.log_directory import (
    DEFAULT_TEMPERATURE_LOG_DIRECTORY,
    LOG_CONTAINER_DIRECTORY_NAME,
    TEMPERATURE_LOG_SUBDIRECTORY_NAME,
    ensure_writable_log_directory,
    initial_temperature_log_directory,
    migrate_temperature_logs,
    temperature_log_directory_for_root,
)


class TemperatureLogDirectoryTests(unittest.TestCase):
    def test_selected_directory_is_created_and_write_verified(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            target = Path(temp_dir) / "operator-selected"
            resolved = ensure_writable_log_directory(target)
            self.assertTrue(resolved.is_dir())
            self.assertEqual(
                list(resolved.glob(".cd1-log-write-test-*.tmp")),
                [],
            )

    def test_persisted_directory_wins_over_default_d_drive(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            target = Path(temp_dir) / "remembered"
            resolved, ready, reason = initial_temperature_log_directory(target)
            self.assertTrue(ready)
            self.assertEqual(
                resolved,
                (
                    target
                    / LOG_CONTAINER_DIRECTORY_NAME
                    / TEMPERATURE_LOG_SUBDIRECTORY_NAME
                ).resolve(),
            )
            self.assertEqual(reason, "")

    def test_unavailable_persisted_directory_is_not_silently_replaced(self) -> None:
        stored_root = Path("C:/remembered-operator-root")
        with patch(
            "controller.log_directory.ensure_writable_log_directory",
            side_effect=OSError("remembered directory unavailable"),
        ) as ensure:
            path, ready, reason = initial_temperature_log_directory(
                stored_root,
                Path("C:/different-exe-directory"),
                Path("C:/different-safety-directory"),
            )

        self.assertEqual(
            path,
            stored_root
            / LOG_CONTAINER_DIRECTORY_NAME
            / TEMPERATURE_LOG_SUBDIRECTORY_NAME,
        )
        self.assertFalse(ready)
        self.assertIn("remembered directory unavailable", reason)
        ensure.assert_called_once_with(path)

    def test_managed_persisted_directory_is_not_nested_twice(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            managed = (
                Path(temp_dir)
                / LOG_CONTAINER_DIRECTORY_NAME
                / TEMPERATURE_LOG_SUBDIRECTORY_NAME
            )
            resolved, ready, reason = initial_temperature_log_directory(managed)
            self.assertTrue(ready)
            self.assertEqual(resolved, managed.resolve())
            self.assertEqual(reason, "")

    def test_operator_root_always_receives_named_log_container(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir) / "operator-selected"
            self.assertEqual(
                temperature_log_directory_for_root(root),
                root
                / LOG_CONTAINER_DIRECTORY_NAME
                / TEMPERATURE_LOG_SUBDIRECTORY_NAME,
            )

    def test_unwritable_default_falls_back_to_exe_directory(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            fallback = Path(temp_dir) / "exe-home"
            fallback.mkdir()
            original = ensure_writable_log_directory

            def fail_only_default(path):
                if Path(path) == DEFAULT_TEMPERATURE_LOG_DIRECTORY:
                    raise OSError("D drive unavailable")
                return original(path)

            with patch(
                "controller.log_directory.ensure_writable_log_directory",
                side_effect=fail_only_default,
            ):
                path, ready, reason = initial_temperature_log_directory(
                    "", fallback, Path(temp_dir) / "safety"
                )
        self.assertEqual(
            path,
            (
                fallback
                / LOG_CONTAINER_DIRECTORY_NAME
                / TEMPERATURE_LOG_SUBDIRECTORY_NAME
            ).resolve(),
        )
        self.assertTrue(ready)
        self.assertEqual(reason, "")

    def test_both_default_and_exe_directory_fail_requires_selection(self) -> None:
        fallback = Path("C:/also-denied")
        with patch(
            "controller.log_directory.ensure_writable_log_directory",
            side_effect=OSError("directory unavailable"),
        ):
            path, ready, reason = initial_temperature_log_directory(
                "", fallback, Path("C:/final-denied")
            )
        self.assertEqual(
            path,
            Path("C:/final-denied")
            / LOG_CONTAINER_DIRECTORY_NAME
            / TEMPERATURE_LOG_SUBDIRECTORY_NAME,
        )
        self.assertFalse(ready)
        self.assertIn("directory unavailable", reason)

    def test_directory_change_moves_verified_logs_without_overwrite(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            source = root / "old"
            target = root / "new"
            source.mkdir()
            target.mkdir()
            name = "temperature-angle-20260807-120000-000000-host.txt"
            (source / name).write_text("old-session", encoding="utf-8")
            (target / name).write_text("existing-session", encoding="utf-8")

            migrated = migrate_temperature_logs(source, target)

            self.assertEqual(len(migrated), 1)
            self.assertFalse((source / name).exists())
            self.assertEqual((target / name).read_text(encoding="utf-8"), "existing-session")
            self.assertEqual(migrated[0].read_text(encoding="utf-8"), "old-session")
            self.assertIn("-migrated-2", migrated[0].name)


if __name__ == "__main__":
    unittest.main()
