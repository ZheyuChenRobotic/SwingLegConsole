from __future__ import annotations

import hashlib
import os
import random
import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QApplication, QDialog

from controller.log_directory import (
    LOG_CONTAINER_DIRECTORY_NAME,
    TEMPERATURE_LOG_DIRECTORY_SETTING,
    TEMPERATURE_LOG_SUBDIRECTORY_NAME,
)
from controller.robot import (
    RobotConnection,
    RuntimeServiceTopology,
    SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
)
from controller.runtime_package import (
    PARAMETER_LIMITS,
    REMOTE_RUNTIME_DIR,
    inspect_runtime_package,
)
from ui.main_window import MainWindow


ROOT = Path(__file__).resolve().parents[1]
PACKAGE_DIR = ROOT.parent / "7"
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"
OPERATOR_PARAMETER_NAMES = (
    "kp_hipx", "kd_hipx", "kp_hipy", "kd_hipy",
    "kp_knee", "kd_knee", "kp_foot", "kd_foot",
    "swing_frequency",
    "amplitude0", "offset0", "phase0",
    "amplitude1", "offset1", "phase1",
    "amplitude2", "offset2", "phase2",
    "amplitude3", "offset3", "phase3",
)
RUNTIME_PARAMETER_NAMES = tuple(PARAMETER_LIMITS)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class RuntimeParameterMemoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.settings_path = self.root / "window.ini"
        settings = QSettings(str(self.settings_path), QSettings.IniFormat)
        settings.setValue(
            TEMPERATURE_LOG_DIRECTORY_SETTING,
            str(
                self.root
                / LOG_CONTAINER_DIRECTORY_NAME
                / TEMPERATURE_LOG_SUBDIRECTORY_NAME
            ),
        )
        settings.sync()
        self.windows: list[MainWindow] = []

    def tearDown(self) -> None:
        for window in reversed(self.windows):
            window.close()
        self.temporary.cleanup()

    def _window(self, runtime_package_dir: Path | None = None) -> MainWindow:
        window = MainWindow(
            ARCHIVE,
            self.root / f"data-{len(self.windows)}",
            runtime_package_dir=runtime_package_dir,
            settings=QSettings(str(self.settings_path), QSettings.IniFormat),
            connection_settings_path=self.root / "missing-connection.json",
            application_directory=self.root / "application",
        )
        self.windows.append(window)
        self.app.processEvents()
        return window

    @staticmethod
    def _distinct_visible_values(window: MainWindow, seed: int) -> dict[str, float]:
        rng = random.Random(seed)
        values = window.parameter_dialog.values()
        for name in OPERATOR_PARAMETER_NAMES:
            minimum, maximum = PARAMETER_LIMITS[name]
            if name == "swing_frequency":
                values[name] = round(rng.uniform(0.05, 1.25), 2)
            elif name.startswith(("amplitude", "offset", "phase")):
                lower = max(minimum, -2.0)
                upper = min(maximum, 2.0)
                values[name] = round(rng.uniform(lower, upper), 3)
            elif name.startswith("kd"):
                values[name] = round(rng.uniform(1.0, min(maximum, 120.0)), 1)
            else:
                values[name] = round(rng.uniform(10.0, min(maximum, 600.0)), 1)
        return values

    def test_all_21_visible_values_overwrite_and_survive_reopen(self) -> None:
        first = self._window()
        first_values = self._distinct_visible_values(first, 100)
        first.parameter_dialog.restore(first_values)
        first._save_settings()

        second_values = self._distinct_visible_values(first, 200)
        second_values["kd_hipy"] = 100.0
        first.parameter_dialog.restore(second_values)
        first._save_settings()

        restored = self._window()
        actual = restored.parameter_dialog.values()
        for name in OPERATOR_PARAMETER_NAMES:
            self.assertEqual(actual[name], second_values[name], name)
        self.assertEqual(actual["kd_hipy"], 100.0)

    def test_cancel_restores_pre_dialog_values_without_saving_edits(self) -> None:
        window = self._window()
        before = self._distinct_visible_values(window, 300)
        window.parameter_dialog.restore(before)
        window._save_settings()

        def edit_then_cancel() -> int:
            changed = self._distinct_visible_values(window, 301)
            window.parameter_dialog.restore(changed)
            return QDialog.Rejected

        with patch.object(
            window.parameter_dialog,
            "exec_",
            side_effect=edit_then_cancel,
        ):
            window._open_motion_parameters()

        actual = window.parameter_dialog.values()
        for name in OPERATOR_PARAMETER_NAMES:
            self.assertEqual(actual[name], before[name], name)

        restored = self._window()
        persisted = restored.parameter_dialog.values()
        for name in OPERATOR_PARAMETER_NAMES:
            self.assertEqual(persisted[name], before[name], name)

    def test_restore_uses_package_defaults_and_can_be_persisted(self) -> None:
        window = self._window()
        window.parameter_dialog.restore(
            self._distinct_visible_values(window, 400)
        )
        window.parameter_dialog._restore_package_defaults()

        reset_values = window.parameter_dialog.values()
        for name in OPERATOR_PARAMETER_NAMES:
            self.assertEqual(
                reset_values[name],
                window.runtime_defaults[name],
                name,
            )
        window._save_settings()

        restored = self._window()
        actual = restored.parameter_dialog.values()
        for name in OPERATOR_PARAMETER_NAMES:
            self.assertEqual(actual[name], window.runtime_defaults[name], name)

    def test_one_hundred_save_cycles_keep_only_the_latest_profile(self) -> None:
        window = self._window()
        expected: dict[str, float] = {}
        for seed in range(500, 600):
            requested = self._distinct_visible_values(window, seed)
            window.parameter_dialog.restore(requested)
            expected = {
                name: window.parameter_dialog.values()[name]
                for name in OPERATOR_PARAMETER_NAMES
            }
            window._save_settings()

        restored = self._window()
        actual = restored.parameter_dialog.values()
        for name in OPERATOR_PARAMETER_NAMES:
            self.assertEqual(actual[name], expected[name], name)

    def test_damaged_or_nonfinite_settings_fall_back_without_startup_error(self) -> None:
        settings = QSettings(str(self.settings_path), QSettings.IniFormat)
        settings.setValue("runtime7/kp_hipx", "not-a-number")
        settings.setValue("runtime7/kd_hipy", "nan")
        settings.setValue("runtime7/kp_foot", "inf")
        settings.setValue("runtime7/amplitude3", -999.0)
        settings.setValue("runtime7/offset3", 999.0)
        settings.setValue("motion/factory_cycle_count", "broken")
        settings.setValue("motion/wheel_speed", "-inf")
        settings.sync()

        window = self._window()
        actual = window.parameter_dialog.values()
        self.assertEqual(actual["kp_hipx"], window.runtime_defaults["kp_hipx"])
        self.assertEqual(actual["kd_hipy"], window.runtime_defaults["kd_hipy"])
        self.assertEqual(actual["kp_foot"], window.runtime_defaults["kp_foot"])
        self.assertEqual(actual["amplitude3"], PARAMETER_LIMITS["amplitude3"][0])
        self.assertEqual(actual["offset3"], PARAMETER_LIMITS["offset3"][1])
        self.assertEqual(actual["cycle_count"], 1)
        self.assertEqual(actual["wheel_speed"], 0.05)

    def test_saved_value_wins_after_exe_defaults_change_until_explicit_reset(self) -> None:
        first = self._window(PACKAGE_DIR)
        remembered = first.parameter_dialog.values()
        remembered["kp_foot"] = 100.0
        first.parameter_dialog.restore(remembered)
        first._save_settings()

        next_version = self.root / "next-version-7"
        next_version.mkdir()
        shutil.copy2(PACKAGE_DIR / "swing_leg_run", next_version / "swing_leg_run")
        next_ini = (PACKAGE_DIR / "swing_leg_run.ini").read_text(encoding="utf-8")
        self.assertIn("kp_foot=50.0", next_ini)
        (next_version / "swing_leg_run.ini").write_text(
            next_ini.replace("kp_foot=50.0", "kp_foot=123.0", 1),
            encoding="utf-8",
        )

        upgraded = self._window(next_version)
        self.assertEqual(upgraded.runtime_defaults["kp_foot"], 123.0)
        self.assertEqual(upgraded.parameter_dialog.values()["kp_foot"], 100.0)

        upgraded.parameter_dialog._restore_package_defaults()
        self.assertEqual(upgraded.parameter_dialog.values()["kp_foot"], 123.0)


class RuntimeParameterTransportTests(unittest.TestCase):
    def setUp(self) -> None:
        self.package = inspect_runtime_package(PACKAGE_DIR)
        self.source_hashes = {
            path.name: _sha256(path)
            for path in (self.package.binary, self.package.ini)
        }

    def _capture_command(self, parameters: dict[str, float]) -> str:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        transport = Mock()
        transport.is_active.return_value = True
        transport.open_session.return_value = channel
        client = Mock()
        client.get_transport.return_value = transport
        robot._client = client  # type: ignore[assignment]
        robot._deployed_dir = REMOTE_RUNTIME_DIR  # type: ignore[attr-defined]
        robot._runtime_parameter_defaults = dict(  # type: ignore[attr-defined]
            self.package.parameter_defaults
        )
        robot.inspect_runtime_service_topology = Mock(  # type: ignore[method-assign]
            return_value=RuntimeServiceTopology(
                mode=SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
                motion_master_load_state="not-found",
                robot_server_load_state="not-found",
            )
        )

        class ImmediateStartupThread:
            def __init__(self, *args: object, **kwargs: object) -> None:
                del args, kwargs

            def start(self) -> None:
                robot._vendor_test_started_seen = True  # type: ignore[attr-defined]
                robot._vendor_startup_event.set()  # type: ignore[attr-defined]

        supplied = dict(parameters)
        supplied["mxx5_runtime_dir"] = REMOTE_RUNTIME_DIR
        with patch(
            "controller.robot.threading.Thread",
            ImmediateStartupThread,
        ):
            robot.start_vendor_motion(
                REMOTE_RUNTIME_DIR,
                [1],
                "",
                vendor_parameters=supplied,
                joints=[4],
            )
        command = channel.exec_command.call_args.args[0]
        robot._running = False  # type: ignore[attr-defined]
        return command

    def test_all_21_values_reach_the_temporary_ini_exactly(self) -> None:
        parameters = dict(self.package.parameter_defaults)
        parameters.update(
            {
                "kp_hipx": 101.1,
                "kd_hipx": 11.1,
                "kp_hipy": 202.2,
                "kd_hipy": 22.2,
                "kp_knee": 303.3,
                "kd_knee": 33.3,
                "kp_foot": 104.4,
                "kd_foot": 14.4,
                "kp": 155.5,
                "kd": 15.5,
                "kp1": 6.6,
                "kd1": 1.6,
                "swing_frequency": 0.37,
                "amplitude0": 0.111,
                "offset0": 0.222,
                "phase0": -0.333,
                "amplitude1": 0.444,
                "offset1": 0.555,
                "phase1": -0.666,
                "amplitude2": 0.777,
                "offset2": 0.888,
                "phase2": -0.999,
                "amplitude3": 1.111,
                "offset3": 1.222,
                "phase3": -1.333,
            }
        )
        command = self._capture_command(parameters)

        for name in RUNTIME_PARAMETER_NAMES:
            expected = f"{float(parameters[name]):.6g}"
            self.assertIn(f"set_key {name} {expected}", command, name)
        self.assertIn(
            'config="$run_tmp_dir/swing_leg_run.ini"',
            command,
        )
        self.assertIn(
            'cp -a -- "$src_dir/swing_leg_run" "$src_dir/swing_leg_run.ini"',
            command,
        )

    def test_one_hundred_parameter_profiles_never_change_the_source_package(self) -> None:
        rng = random.Random(20260808)
        for _ in range(100):
            parameters = dict(self.package.parameter_defaults)
            for name, (minimum, maximum) in PARAMETER_LIMITS.items():
                parameters[name] = rng.uniform(minimum, maximum)
            command = self._capture_command(parameters)
            self.assertIn("mktemp -d /tmp/cd1-runtime7.XXXXXX", command)
            self.assertIn('cleanup() { rm -rf -- "$run_tmp_dir"; }', command)
            self.assertIn("trap cleanup EXIT HUP INT TERM", command)

        actual_hashes = {
            path.name: _sha256(path)
            for path in (self.package.binary, self.package.ini)
        }
        self.assertEqual(actual_hashes, self.source_hashes)


if __name__ == "__main__":
    unittest.main()
