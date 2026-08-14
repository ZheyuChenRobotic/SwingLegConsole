from __future__ import annotations

import os
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import (
    QApplication,
    QDialog,
)

from controller.robot import (
    RobotConnection,
    RobotError,
    RuntimeServiceTopology,
    SERVICE_TOPOLOGY_MIXED,
    SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
    SERVICE_TOPOLOGY_STANDARD,
)
from controller.inspection_excel_report import generate_inspection_workbook
from controller.runtime_package import (
    M20S_PARAMETER_DEFAULTS,
    REMOTE_RUNTIME_DIR,
    inspect_runtime_package,
)
from ui.main_window import (
    DEVICE_MODEL_CD1,
    DEVICE_MODEL_M20S,
    MainWindow,
)
from ui.one_click_inspection_report_dialog import OneClickInspectionReportDialog


ROOT = Path(__file__).resolve().parents[1]
PACKAGE_DIR = ROOT.parent / "7"
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"


def _topology_output(
    motion_load: str,
    robot_load: str,
    *,
    motion_active: str = "inactive",
    robot_active: str = "inactive",
    vendor_pid: int | None = None,
) -> str:
    lines = [
        f"CD1_SERVICE_UNIT unit=motion_master.service load={motion_load} "
        f"active={motion_active}",
        f"CD1_SERVICE_UNIT unit=robot_server.service load={robot_load} "
        f"active={robot_active}",
    ]
    if vendor_pid is not None:
        lines.append(f"CD1_VENDOR_PROCESS pid={vendor_pid} state=S")
    return "\n".join(lines)


class ServiceTopologyTests(unittest.TestCase):
    @staticmethod
    def _finished_channel(exit_code: int = 130) -> Mock:
        channel = Mock()
        channel.recv_ready.return_value = False
        channel.recv_stderr_ready.return_value = False
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = exit_code
        return channel

    def test_both_services_present_is_standard(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(return_value=(0, _topology_output("loaded", "loaded")))
        topology = robot.inspect_runtime_service_topology()
        self.assertEqual(topology.mode, SERVICE_TOPOLOGY_STANDARD)
        self.assertTrue(topology.motion_allowed)

    def test_both_services_absent_is_supported_runtime7_direct(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        output = _topology_output("not-found", "not-found")
        robot._run = Mock(return_value=(0, output))
        result = robot.inspect_runtime_service_topology()
        self.assertEqual(
            robot.runtime_service_topology.mode,
            SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
        )
        self.assertTrue(result.motion_allowed)
        script = robot._run.call_args.args[0]
        self.assertNotIn("systemctl start", script)

    def test_one_service_only_is_mixed_and_does_not_mutate_services(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(
            return_value=(0, _topology_output("loaded", "not-found"))
        )
        result = robot.inspect_runtime_service_topology()
        self.assertEqual(robot.runtime_service_topology.mode, SERVICE_TOPOLOGY_MIXED)
        self.assertFalse(robot.runtime_service_topology.motion_allowed)
        self.assertFalse(result.motion_allowed)
        self.assertEqual(robot._run.call_count, 1)

    def test_external_vendor_pid_is_reported_and_never_signalled(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(
            return_value=(
                0,
                _topology_output("not-found", "not-found", vendor_pid=321),
            )
        )
        result = robot.inspect_runtime_service_topology()
        self.assertEqual(result.active_vendor_pids, (321,))
        script = robot._run.call_args.args[0]
        self.assertNotIn("kill ", script)
        self.assertNotIn("pkill", script)

    def test_direct_topology_restore_is_a_safe_noop(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(
            return_value=(0, _topology_output("not-found", "not-found"))
        )
        self.assertEqual(
            robot.restore_services(""),
            "RUNTIME7_DIRECT_NO_SERVICES_TO_RESTORE",
        )
        self.assertEqual(robot._run.call_count, 1)

    def test_direct_feedback_service_guard_is_a_safe_noop(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(
            return_value=(0, _topology_output("not-found", "not-found"))
        )
        self.assertEqual(
            robot.ensure_temperature_feedback_services(""),
            "RUNTIME7_DIRECT_NO_LEGACY_FEEDBACK_SERVICES",
        )
        self.assertEqual(robot._run.call_count, 1)
        self.assertNotIn("systemctl start", robot._run.call_args.args[0])

    def test_mixed_feedback_service_guard_fails_without_mutation(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(
            return_value=(0, _topology_output("loaded", "not-found"))
        )
        with self.assertRaisesRegex(RobotError, "服务混合异常"):
            robot.ensure_temperature_feedback_services("")
        self.assertEqual(robot._run.call_count, 1)
        self.assertNotIn("systemctl start", robot._run.call_args.args[0])

    def test_external_vendor_feedback_is_observed_without_service_mutation(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(
            return_value=(
                0,
                _topology_output(
                    "not-found", "not-found", vendor_pid=321
                ),
            )
        )
        self.assertEqual(
            robot.ensure_temperature_feedback_services(""),
            "VENDOR_FEEDBACK_ACTIVE external_pids=321",
        )
        self.assertEqual(robot._run.call_count, 1)
        script = robot._run.call_args.args[0]
        self.assertNotIn("systemctl start", script)
        self.assertNotIn("kill ", script)
        self.assertNotIn("pkill", script)

    def test_standard_reader_restores_services_before_publishing_done(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = self._finished_channel()
        robot._run_channel = channel
        robot._running = True
        robot._vendor_reader_done.clear()
        observed: list[tuple[str, bool, bool]] = []

        def restore(password: str) -> str:
            observed.append((password, robot.running, robot._vendor_reader_done.is_set()))
            return "STANDARD_FEEDBACK_ACTIVE"

        robot.restore_services = Mock(side_effect=restore)
        robot._read_vendor_output(channel, SERVICE_TOPOLOGY_STANDARD, "sudo-pass")

        robot.restore_services.assert_called_once_with("sudo-pass")
        self.assertEqual(observed, [("sudo-pass", True, False)])
        self.assertTrue(robot._vendor_reader_done.is_set())
        self.assertFalse(robot.running)
        self.assertIsNotNone(robot.vendor_process_exit_monotonic_ns)
        self.assertEqual(robot.vendor_service_restore_error, "")

    def test_runtime7_direct_reader_skips_service_restore(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = self._finished_channel()
        robot._run_channel = channel
        robot._running = True
        robot._vendor_reader_done.clear()
        robot.restore_services = Mock()

        robot._read_vendor_output(
            channel, SERVICE_TOPOLOGY_RUNTIME7_DIRECT, "sudo-pass"
        )

        robot.restore_services.assert_not_called()
        self.assertTrue(robot._vendor_reader_done.is_set())
        self.assertEqual(robot.vendor_service_restore_error, "")

    def test_channel_close_failure_cannot_skip_standard_service_restore(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = self._finished_channel()
        channel.close.side_effect = OSError("local close boom")
        robot._run_channel = channel
        robot._running = True
        robot._vendor_reader_done.clear()
        robot.restore_services = Mock(return_value="STANDARD_FEEDBACK_ACTIVE")

        robot._read_vendor_output(channel, SERVICE_TOPOLOGY_STANDARD, "sudo-pass")

        robot.restore_services.assert_called_once_with("sudo-pass")
        self.assertTrue(robot._vendor_reader_done.is_set())
        self.assertFalse(robot.running)

    def test_disconnect_is_blocked_during_standard_service_recovery(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._vendor_reader_done.clear()
        with self.assertRaisesRegex(RobotError, "motion runtime still owns"):
            robot.disconnect()

    def test_standard_restore_failure_blocks_the_next_stage(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = self._finished_channel()
        robot._run_channel = channel
        robot._running = True
        robot._vendor_reader_done.clear()
        robot.restore_services = Mock(side_effect=RobotError("restore boom"))
        robot._read_vendor_output(channel, SERVICE_TOPOLOGY_STANDARD, "")
        self.assertEqual(robot.vendor_service_restore_error, "restore boom")

        robot.inspect_runtime_service_topology = Mock()
        with self.assertRaisesRegex(RobotError, "restore boom"):
            robot.start_vendor_motion(
                REMOTE_RUNTIME_DIR,
                [1],
                "",
                vendor_parameters={"mxx5_runtime_dir": REMOTE_RUNTIME_DIR},
                joints=[1],
            )
        robot.inspect_runtime_service_topology.assert_not_called()


class DeviceModeUiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.settings_path = self.root / "window.ini"
        self.windows: list[MainWindow] = []

    def tearDown(self) -> None:
        for window in reversed(self.windows):
            window.close()
        self.temporary.cleanup()

    def window(self) -> MainWindow:
        window = MainWindow(
            ARCHIVE,
            self.root / f"data-{len(self.windows)}",
            runtime_package_dir=PACKAGE_DIR,
            settings=QSettings(str(self.settings_path), QSettings.IniFormat),
            connection_settings_path=self.root / "missing.json",
            application_directory=self.root / "app",
        )
        self.windows.append(window)
        self.app.processEvents()
        return window

    def test_first_install_defaults_to_cd1_and_uses_shared_package_path(self) -> None:
        window = self.window()
        self.assertEqual(window.parameter_dialog.current_model, DEVICE_MODEL_CD1)
        self.assertEqual(window.title_label.text(), "CD1 关节测试工具")
        self.assertEqual(window.runtime_package_dir.resolve(), PACKAGE_DIR.resolve())
        self.assertEqual(window._parameters()["mxx5_runtime_dir"], REMOTE_RUNTIME_DIR)
        self.assertIs(
            window.parameter_button.parentWidget(),
            window.connect_button.parentWidget(),
        )
        connection_layout = window.parameter_button.parentWidget().layout()
        self.assertEqual(
            connection_layout.indexOf(window.parameter_button),
            connection_layout.count() - 2,
        )
        self.assertEqual(window.parameter_dialog.model_tabs.objectName(), "DeviceModelTabs")
        self.assertFalse(window.parameter_dialog.model_tabs.tabBar().isHidden())
        model_style = window.parameter_dialog.model_tabs.styleSheet()
        self.assertIn("background: #101827", model_style)
        self.assertIn("background: #24517D", model_style)

    def test_cd1_defaults_remain_the_exact_v22_runtime7_package_values(self) -> None:
        """M20S support must not replace any proven v2.2 CD1 default."""

        window = self.window()
        package_values = dict(inspect_runtime_package(PACKAGE_DIR).parameter_defaults)
        expected_v22 = {
            "kp_hipx": 80.0,
            "kd_hipx": 40.0,
            "kp_hipy": 200.0,
            "kd_hipy": 60.0,
            "kp_knee": 300.0,
            "kd_knee": 60.0,
            "kp_foot": 50.0,
            "kd_foot": 5.0,
            "swing_frequency": 0.2,
            "amplitude0": 1.3,
            "offset0": 0.5,
            "phase0": 0.0,
            "amplitude1": 1.7,
            "offset1": 1.8,
            "phase1": -1.5,
            "amplitude2": 1.7,
            "offset2": 1.8,
            "phase2": -1.5,
            "amplitude3": 1.39,
            "offset3": 0.0,
            "phase3": 0.0,
        }
        cd1_values = window.parameter_dialog.runtime_values_for_model(
            DEVICE_MODEL_CD1
        )
        for name, expected in expected_v22.items():
            self.assertEqual(package_values[name], expected, name)
            self.assertEqual(cd1_values[name], expected, name)

    def test_v22_unscoped_settings_upgrade_into_cd1_only(self) -> None:
        settings = QSettings(str(self.settings_path), QSettings.IniFormat)
        legacy_cd1 = {
            "kp_hipx": 91.0,
            "kd_hipx": 41.0,
            "kp_foot": 57.0,
            "amplitude0": 1.23,
            "offset0": 0.45,
        }
        for name, value in legacy_cd1.items():
            settings.setValue(f"runtime7/{name}", value)
        settings.sync()

        window = self.window()
        cd1_values = window.parameter_dialog.runtime_values_for_model(
            DEVICE_MODEL_CD1
        )
        m20s_values = window.parameter_dialog.runtime_values_for_model(
            DEVICE_MODEL_M20S
        )
        for name, expected in legacy_cd1.items():
            self.assertEqual(cd1_values[name], expected, name)
            self.assertEqual(m20s_values[name], M20S_PARAMETER_DEFAULTS[name], name)

    def test_only_runtime7_direct_consumes_the_vendor_feedback_queue(self) -> None:
        window = self.window()
        window._temperature_monitor_enabled = True

        def telemetry(source_ns: int) -> str:
            return "CD1_TEMPERATURE_V1 " + f"source_ns={source_ns} " + " ".join(
                f"L{index // 4 + 1}J{index % 4 + 1}="
                f"{index / 10},0,0,{30 + index / 10},{40 + index / 10},1,{100 + index}"
                for index in range(16)
            )

        window.robot._runtime_service_topology = RuntimeServiceTopology(
            mode=SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
            motion_master_load_state="not-found",
            robot_server_load_state="not-found",
        )
        with patch.object(window, "_apply_temperature_snapshot") as apply_snapshot:
            window.robot._append_telemetry(telemetry(1_000_000_000))
            window._poll_state()
            apply_snapshot.assert_called_once()

            apply_snapshot.reset_mock()
            window.robot._runtime_service_topology = RuntimeServiceTopology(
                mode=SERVICE_TOPOLOGY_STANDARD,
                motion_master_load_state="loaded",
                robot_server_load_state="loaded",
            )
            window.robot._append_telemetry(telemetry(1_200_000_000))
            window._poll_state()
            apply_snapshot.assert_not_called()

    def test_saved_m20s_is_next_start_mode_and_profiles_stay_independent(self) -> None:
        first = self.window()
        cd1 = first.parameter_dialog.runtime_values_for_model(DEVICE_MODEL_CD1)
        cd1["kp_foot"] = 77.0
        first.parameter_dialog.restore_model(DEVICE_MODEL_CD1, cd1)
        m20s = first.parameter_dialog.runtime_values_for_model(DEVICE_MODEL_M20S)
        m20s["kp_foot"] = 23.0
        first.parameter_dialog.restore_model(DEVICE_MODEL_M20S, m20s)
        first.parameter_dialog.set_current_model(DEVICE_MODEL_M20S)
        first._save_settings()
        first._apply_device_model_ui()

        restored = self.window()
        self.assertEqual(restored.parameter_dialog.current_model, DEVICE_MODEL_M20S)
        self.assertEqual(restored.title_label.text(), "M20S 关节测试工具")
        self.assertIn("M20S Runtime7", restored.windowTitle())
        self.assertEqual(restored._parameters()["kp_foot"], 23.0)
        self.assertEqual(
            restored.parameter_dialog.runtime_values_for_model(DEVICE_MODEL_CD1)[
                "kp_foot"
            ],
            77.0,
        )

    def test_cancelled_model_switch_does_not_change_saved_mode(self) -> None:
        window = self.window()
        self.assertEqual(window.parameter_dialog.current_model, DEVICE_MODEL_CD1)

        def switch_then_cancel() -> int:
            window.parameter_dialog.set_current_model(DEVICE_MODEL_M20S)
            return QDialog.Rejected

        with patch.object(
            window.parameter_dialog, "exec_", side_effect=switch_then_cancel
        ):
            window._open_motion_parameters()
        self.assertEqual(window.parameter_dialog.current_model, DEVICE_MODEL_CD1)
        self.assertEqual(window.title_label.text(), "CD1 关节测试工具")

    def test_model_tabs_are_clickable_during_connected_idle_session(self) -> None:
        window = self.window()
        transport = Mock()
        transport.is_active.return_value = True
        client = Mock()
        client.get_transport.return_value = transport
        window.robot._client = client
        window.deployed = True
        window._update_controls()
        dialog = window.parameter_dialog
        dialog.set_current_model(DEVICE_MODEL_M20S)
        dialog.show()
        self.app.processEvents()

        tab_bar = dialog.model_tabs.tabBar()
        self.assertTrue(tab_bar.isEnabled())
        QTest.mouseClick(
            tab_bar,
            Qt.LeftButton,
            pos=tab_bar.tabRect(0).center(),
        )
        self.app.processEvents()
        self.assertEqual(dialog.current_model, DEVICE_MODEL_CD1)
        self.assertTrue(window.start_button.isEnabled())

    def test_external_vendor_is_rechecked_at_start_not_cached_as_ui_lock(self) -> None:
        window = self.window()
        transport = Mock()
        transport.is_active.return_value = True
        client = Mock()
        client.get_transport.return_value = transport
        window.robot._client = client
        window.robot._runtime_service_topology = RuntimeServiceTopology(
            mode=SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
            motion_master_load_state="not-found",
            motion_master_active_state="inactive",
            robot_server_load_state="not-found",
            robot_server_active_state="inactive",
            active_vendor_pids=(4242,),
        )
        fixture_index = window.test_environment_combo.findData(
            "full_clearance_fixture"
        )
        window.test_environment_combo.setCurrentIndex(fixture_index)
        window._fixture_acknowledged_signature = (
            window._current_fixture_authorization_signature()
        )
        self.assertEqual(window._motion_block_reason(), "")

    def test_connection_routes_service_preparation_without_touching_temperature_logic(self) -> None:
        window = self.window()
        prepare = window.robot.ensure_temperature_feedback_services = Mock(
            return_value="STANDARD_FEEDBACK_ACTIVE"
        )

        standard = RuntimeServiceTopology(mode=SERVICE_TOPOLOGY_STANDARD)
        direct = RuntimeServiceTopology(mode=SERVICE_TOPOLOGY_RUNTIME7_DIRECT)
        mixed = RuntimeServiceTopology(
            mode=SERVICE_TOPOLOGY_MIXED,
            motion_master_load_state="loaded",
            robot_server_load_state="not-found",
        )

        self.assertEqual(
            window._prepare_feedback_for_service_topology(standard, "sudo-pass"),
            "STANDARD_FEEDBACK_ACTIVE",
        )
        prepare.assert_called_once_with("sudo-pass")

        prepare.reset_mock()
        self.assertIn(
            "已跳过服务启动",
            window._prepare_feedback_for_service_topology(direct, "sudo-pass"),
        )
        prepare.assert_not_called()

        self.assertIn(
            "服务混合异常",
            window._prepare_feedback_for_service_topology(mixed, "sudo-pass"),
        )
        prepare.assert_not_called()

    def test_m20s_report_ui_and_excel_use_the_saved_device_name(self) -> None:
        report = {
            "device_model": DEVICE_MODEL_M20S,
            "test_name": "定时检测",
            "result": "success",
            "started_at": "2026-08-13T12:00:00+08:00",
            "ended_at": "2026-08-13T12:00:20+08:00",
            "planned_seconds": 20,
            "actual_seconds": 20,
            "stop_confirmed": True,
            "parameters": {"device_model": DEVICE_MODEL_M20S},
            "stages": [],
            "joint_stats": [],
            "temperature_log_path": "",
            "show_stage_results": False,
        }
        dialog = OneClickInspectionReportDialog(report)
        self.assertIn("M20S关节测试控制台", dialog.windowTitle())
        dialog.close()

        workbook = self.root / "m20s-report.xlsx"
        generate_inspection_workbook(report, workbook, include_stage_sheet=False)
        with zipfile.ZipFile(workbook) as archive:
            xml_text = "".join(
                archive.read(name).decode("utf-8", errors="replace")
                for name in archive.namelist()
                if name.endswith(".xml")
            )
        self.assertIn("M20S 定时检测正式报告", xml_text)
        self.assertIn("M20S关节测试控制台", xml_text)


class DeviceModeCommandTests(unittest.TestCase):
    def _capture_command(
        self,
        model: str,
        topology_mode: str = SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
    ) -> str:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        transport = Mock()
        transport.is_active.return_value = True
        transport.open_session.return_value = channel
        client = Mock()
        client.get_transport.return_value = transport
        robot._client = client
        robot._deployed_dir = REMOTE_RUNTIME_DIR
        robot.inspect_runtime_service_topology = Mock(
            return_value=RuntimeServiceTopology(
                mode=topology_mode,
                motion_master_load_state=(
                    "loaded"
                    if topology_mode == SERVICE_TOPOLOGY_STANDARD
                    else "not-found"
                ),
                robot_server_load_state=(
                    "loaded"
                    if topology_mode == SERVICE_TOPOLOGY_STANDARD
                    else "not-found"
                ),
            )
        )

        class ImmediateStartupThread:
            def __init__(self, *args: object, **kwargs: object) -> None:
                del args, kwargs

            def start(self) -> None:
                robot._vendor_test_started_seen = True
                robot._vendor_startup_event.set()

        with patch("controller.robot.threading.Thread", ImmediateStartupThread):
            robot.start_vendor_motion(
                REMOTE_RUNTIME_DIR,
                [1],
                "",
                vendor_parameters={
                    "device_model": model,
                    "mxx5_runtime_dir": REMOTE_RUNTIME_DIR,
                },
                joints=[4],
            )
        robot._running = False
        return channel.exec_command.call_args.args[0]

    def test_cd1_and_m20s_both_generate_runtime7_commands(self) -> None:
        cd1 = self._capture_command(DEVICE_MODEL_CD1)
        m20s = self._capture_command(DEVICE_MODEL_M20S)
        for command in (cd1, m20s):
            self.assertIn("LD_LIBRARY_PATH=/opt/robot/lib", command)
            self.assertIn("LD_PRELOAD=./libcd1_temperature_tap.so", command)
            self.assertIn("enable_leg1_foot 1", command)
            self.assertIn("src_dir=/home/user/7", command)
        self.assertIn("set_key kp_foot 50", cd1)
        self.assertIn("set_key kp_foot 40", m20s)
        self.assertIn("set_key amplitude0 1.3", cd1)
        self.assertIn("set_key amplitude0 0.7", m20s)

    def test_cd1_standard_and_direct_keep_the_same_v22_launch_contract(self) -> None:
        standard = self._capture_command(
            DEVICE_MODEL_CD1, SERVICE_TOPOLOGY_STANDARD
        )
        direct = self._capture_command(
            DEVICE_MODEL_CD1, SERVICE_TOPOLOGY_RUNTIME7_DIRECT
        )
        self.assertEqual(standard, direct)
        for command in (standard, direct):
            self.assertNotIn("systemctl start", command)
            self.assertNotIn("systemctl stop", command)
            self.assertIn("mktemp -d /tmp/cd1-runtime7.XXXXXX", command)
            self.assertIn("LD_LIBRARY_PATH=/opt/robot/lib", command)
            self.assertIn("LD_PRELOAD=./libcd1_temperature_tap.so", command)

    def test_unknown_model_fails_before_opening_a_channel(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = REMOTE_RUNTIME_DIR
        robot.inspect_runtime_service_topology = Mock(
            return_value=RuntimeServiceTopology(
                mode=SERVICE_TOPOLOGY_RUNTIME7_DIRECT
            )
        )
        robot._transport = Mock()
        with self.assertRaisesRegex(RobotError, "不支持的设备模式"):
            robot.start_vendor_motion(
                REMOTE_RUNTIME_DIR,
                [1],
                "",
                vendor_parameters={
                    "device_model": "UNKNOWN",
                    "mxx5_runtime_dir": REMOTE_RUNTIME_DIR,
                },
                joints=[1],
            )
        robot._transport.assert_not_called()


if __name__ == "__main__":
    unittest.main()
