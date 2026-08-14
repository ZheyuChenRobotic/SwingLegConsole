from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, PropertyMock, call, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import (
    QApplication,
    QDialog,
    QLabel,
    QMessageBox,
    QSizePolicy,
)

from controller.existing_factory_runtime import ExistingFactoryReferenceAdapter
from controller.robot import RobotError
from ui.main_window import (
    JointHardFuseDialog,
    MainWindow,
    TemperatureAlarmDialog,
    Worker,
)


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"
SDK_PAYLOAD = ROOT / "payload" / "cd1_joint_motion_test.txt"
DIRECT_CYCLE_PAYLOAD = ROOT / "payload" / "cd1_cycle_controller.cpp"


class WorkerDiagnosticsTests(unittest.TestCase):
    def test_restricted_exception_still_reaches_error_signal_and_debug_log(self) -> None:
        class RestrictedError(Exception):
            def __setattr__(self, name: str, value: object) -> None:
                if name == "__traceback_text__":
                    raise AttributeError("exception attributes are locked")
                super().__setattr__(name, value)

        failure = RestrictedError("original worker failure")

        def fail() -> None:
            raise failure

        worker = Worker(fail)
        errors: list[Exception] = []
        finished: list[bool] = []
        worker.signals.error.connect(errors.append)
        worker.signals.finished.connect(lambda: finished.append(True))
        with patch("ui.main_window.log_runtime_event") as record:
            worker.run()

        self.assertEqual(errors, [failure])
        self.assertEqual(finished, [True])
        self.assertEqual(record.call_args.args, ("worker.exception",))
        self.assertEqual(record.call_args.kwargs["message"], "original worker failure")
        self.assertIn("RestrictedError", record.call_args.kwargs["traceback"])


class MotionSelectionUiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.temp_dir = tempfile.TemporaryDirectory()
        self.settings_path = Path(self.temp_dir.name) / "window.ini"
        self.window = MainWindow(
            ARCHIVE,
            Path(self.temp_dir.name),
            settings=QSettings(str(self.settings_path), QSettings.IniFormat),
        )
        self.app.processEvents()
        self.default_test_environment = (
            self.window.test_environment_combo.currentData()
        )
        self._acknowledge_fixture("full_clearance_fixture")

    def _acknowledge_fixture(self, mode: str) -> None:
        fixture_index = self.window.test_environment_combo.findData(mode)
        self.assertGreaterEqual(fixture_index, 0)
        self.window.test_environment_combo.setCurrentIndex(fixture_index)
        with patch(
            "ui.main_window.QMessageBox.question",
            return_value=QMessageBox.Yes,
        ):
            self.window._acknowledge_test_environment()
        self.app.processEvents()

    def tearDown(self) -> None:
        self.window.close()
        self.temp_dir.cleanup()

    def test_operator_facing_leg_and_joint_names_are_descriptive(self) -> None:
        self.assertEqual(
            [button.text() for button in self.window.leg_buttons],
            ["左前腿", "右前腿", "左后腿", "右后腿"],
        )
        self.assertEqual(
            [button.text() for button in self.window.joint_buttons],
            ["侧摆关节", "髋关节", "膝关节", "轮关节"],
        )
        self.assertTrue(
            all(
                button.sizePolicy().horizontalPolicy() == QSizePolicy.Ignored
                for button in self.window.leg_buttons + self.window.joint_buttons
            )
        )
        self.assertEqual(
            self.window.windowTitle(), "CD1 Runtime7 · 关节测试控制台"
        )
        title = self.window.findChild(QLabel, "Title")
        self.assertIsNotNone(title)
        assert title is not None
        self.assertEqual(title.text(), "CD1 关节测试工具")
        self.assertIn(
            "左前 侧摆",
            self.window.temperature_labels[(1, 1)].text(),
        )

    def test_single_leg_can_select_one_or_multiple_joints_directly(self) -> None:
        self.assertFalse(self.window.joint_choice_panel.isHidden())
        self.assertEqual(self.window._selected_legs(), [1])
        self.assertEqual(self.window._selected_joints(), [1])

        self.window.joint_buttons[2].click()
        self.window.joint_buttons[3].click()
        self.app.processEvents()
        self._acknowledge_fixture("full_clearance_fixture")

        self.assertTrue(all(button.isEnabled() for button in self.window.joint_buttons))
        self.assertEqual(self.window.motion_mode_combo.currentData(), "multi_joint")
        self.assertEqual(self.window._selected_legs(), [1])
        self.assertEqual(self.window._selected_joints(), [1, 3, 4])
        self.assertIn("左前腿", self.window.motion_summary.text())
        self.assertIn("膝关节", self.window.motion_summary.text())
        self.assertFalse(self.window._has_unsupported_joint_selection())

    def test_j2_and_j3_remain_independent_user_selections(self) -> None:
        self.window.joint_buttons[1].click()
        self.app.processEvents()

        self.assertEqual(self.window._selected_joints(), [2])
        self.assertFalse(self.window.joint_buttons[2].isChecked())

        self.window.joint_buttons[2].click()
        self.app.processEvents()
        self.assertEqual(self.window._selected_joints(), [2, 3])

    def test_ctrl_c_is_reserved_for_copy_and_stop_is_single_flight(self) -> None:
        self.assertFalse(hasattr(self.window, "ctrl_c_shortcut"))
        self.assertEqual(self.window.stop_button.text(), "■  停止测试")
        self.window.remote_dir_edit.setText("/home/user/first")
        self.window.sudo_edit.setText("captured-password")

        with patch.object(self.window, "_run_task") as run_task:
            self.window._stop_test()
            self.window.remote_dir_edit.setText("/home/user/changed")
            self.window.sudo_edit.setText("changed-password")
            self.window._stop_test()

        run_task.assert_called_once()
        stop_call = run_task.call_args.args[1]
        stop_complete = run_task.call_args.args[2]
        with patch.object(
            self.window.robot,
            "stop_vendor_motion",
            return_value="VENDOR_CTRL_C_ACKNOWLEDGED",
        ) as stop_vendor:
            self.assertEqual(stop_call(), "VENDOR_CTRL_C_ACKNOWLEDGED")
        stop_vendor.assert_called_once_with(
            "/home/user/first", "captured-password"
        )
        stop_complete("VENDOR_CTRL_C_ACKNOWLEDGED")
        self.assertFalse(self.window._stop_in_progress)

    def test_fixture_defaults_locked_and_explicit_mode_is_visible(self) -> None:
        self.assertEqual(self.default_test_environment, "unconfirmed")
        self.assertFalse(self.window.test_environment_combo.isHidden())
        self.assertEqual(
            self.window.test_environment_combo.currentData(),
            "full_clearance_fixture",
        )
        self.assertTrue(self.window._test_environment_acknowledged())
        self.assertFalse(self.window.test_environment_ack_button.isHidden())

    def test_fixture_selection_alone_does_not_reintroduce_the_removed_v22_gate(self) -> None:
        self.window._reset_test_environment_acknowledgement("test")
        fixture_index = self.window.test_environment_combo.findData(
            "body_joint_fixture"
        )
        self.window.test_environment_combo.setCurrentIndex(fixture_index)
        self.assertFalse(self.window._test_environment_acknowledged())
        # CD1 v2.2 deliberately removed fixture acknowledgement from the
        # Runtime7 software motion gate. Keep the visible acknowledgement
        # state for the operator, but do not silently restore the old blocker.
        self.assertEqual(self.window._motion_block_reason(), "")

    def test_fixture_mode_does_not_reintroduce_the_removed_v22_gate(self) -> None:
        self.window.leg_buttons[0].click()
        self.window.joint_buttons[0].click()
        self.app.processEvents()
        wheel_fixture = self.window.test_environment_combo.findData(
            "wheel_fixture"
        )
        self.window.test_environment_combo.setCurrentIndex(wheel_fixture)
        self.assertEqual(self.window._motion_block_reason(), "")
        self.window.joint_buttons[3].click()
        self.window.joint_buttons[0].click()
        self.app.processEvents()
        self._acknowledge_fixture("wheel_fixture")
        self.assertEqual(self.window._selected_joints(), [4])
        self.assertFalse(self.window._has_unsupported_joint_selection())

    def test_fixture_acknowledgement_resets_for_a_new_connection(self) -> None:
        self.assertEqual(
            self.window.test_environment_combo.currentData(),
            "full_clearance_fixture",
        )
        self.window._reset_test_environment_acknowledgement("test")
        self.assertEqual(
            self.window.test_environment_combo.currentData(), "unconfirmed"
        )
        self.assertEqual(self.window._motion_block_reason(), "")

    def test_hard_fuse_defaults_to_all_sixteen_available_and_is_not_saved(self) -> None:
        self.assertEqual(self.window._hard_fused_joints, set())
        self.assertIn("16/16关节可用", self.window.hard_fuse_summary.text())

        self.window._hard_fused_joints = {(2, 3), (4, 1)}
        self.window._save_settings()
        self.assertFalse(
            any("fuse" in key.lower() for key in self.window.settings.allKeys())
        )

    def test_hard_fuse_dialog_exposes_sixteen_independent_axes(self) -> None:
        dialog = JointHardFuseDialog({(2, 3)}, self.window)
        self.assertEqual(len(dialog.joint_buttons), 16)
        self.assertTrue(dialog.joint_buttons[(2, 3)].isChecked())
        self.assertIn("右前 膝", dialog.joint_buttons[(2, 3)].text())
        self.assertIn(
            "右前腿 膝关节", dialog.joint_buttons[(2, 3)].toolTip()
        )
        self.assertFalse(dialog.joint_buttons[(1, 1)].isChecked())
        dialog.joint_buttons[(1, 1)].click()
        self.assertEqual(dialog.fused_joints(), {(1, 1), (2, 3)})
        dialog.deleteLater()

    def test_disconnect_clears_the_non_persistent_hard_fuse_set(self) -> None:
        self.window._hard_fused_joints = {(2, 3)}
        self.window._refresh_hard_fuse_summary()
        self.window._disconnect_robot()
        self.assertEqual(self.window._hard_fused_joints, set())
        self.assertIn("16/16关节可用", self.window.hard_fuse_summary.text())

    def test_unexpected_transport_loss_also_clears_hard_fuses(self) -> None:
        self.window._hard_fused_joints = {(3, 4)}
        self.window._last_robot_connected = True
        self.assertFalse(self.window.robot.connected)
        self.window._poll_state()
        self.assertEqual(self.window._hard_fused_joints, set())
        self.assertFalse(self.window._last_robot_connected)

    def test_unexpected_transport_loss_stops_collector_b(self) -> None:
        worker = Mock()
        worker.drain.return_value = []
        self.window._temperature_worker = worker
        self.window._temperature_monitor_enabled = True
        self.window._last_robot_connected = True
        self.assertFalse(self.window.robot.connected)
        self.window._poll_state()
        worker.stop.assert_called_once_with()
        self.assertFalse(self.window._temperature_monitor_enabled)
        self.assertFalse(self.window._temperature_monitor_restart_pending)
        self.window._temperature_worker = None

    def test_malformed_temperature_worker_batch_cannot_escape_qt_poll(self) -> None:
        worker = Mock()
        self.window._temperature_worker = worker

        # An unconfigured Mock mirrors a stale/replaced auxiliary worker whose
        # queued timer callback arrives during UI teardown.  It must be treated
        # as an empty batch rather than raising through Qt's event loop.
        self.window._drain_temperature_worker()

        worker.drain.assert_called_once_with()
        self.window._temperature_worker = None

    def test_all_requested_axes_hard_fused_blocks_start(self) -> None:
        self.window.leg_buttons[0].setChecked(True)
        self.window.joint_buttons[0].setChecked(True)
        self.window._hard_fused_joints = {(1, 1)}
        self.assertIn("全部处于硬熔断", self.window._motion_block_reason())

    def test_motion_summary_reports_fifteen_effective_axes(self) -> None:
        for button in self.window.leg_buttons + self.window.joint_buttons:
            button.setChecked(True)
        self.window._hard_fused_joints = {(2, 3)}
        self.window._refresh_motion_summary()
        self.assertIn("硬熔断覆盖1路", self.window.motion_summary.text())
        self.assertIn("实际运行15路", self.window.motion_summary.text())
        self.assertIn("右前腿 膝关节", self.window.motion_summary.text())

    def test_fixture_acknowledgement_is_scoped_to_the_exact_axis_selection(self) -> None:
        # Runtime7 intentionally starts from the all-off INI state. Explicitly
        # select and acknowledge leg 1 before proving that adding leg 2
        # invalidates that exact-axis physical acknowledgement.
        self.window.leg_buttons[0].click()
        self.app.processEvents()
        self._acknowledge_fixture("full_clearance_fixture")

        self.window.leg_buttons[1].click()
        self.app.processEvents()

        self.assertEqual(self.window._selected_legs(), [1, 2])
        self.assertEqual(
            self.window.test_environment_combo.currentData(), "unconfirmed"
        )
        self.assertEqual(self.window._motion_block_reason(), "")

    def test_close_is_blocked_while_a_background_task_can_touch_the_window(self) -> None:
        event = Mock()
        self.window.busy_count = 1
        try:
            with patch("ui.main_window.QMessageBox.warning") as warning:
                self.window.closeEvent(event)
            event.ignore.assert_called_once_with()
            event.accept.assert_not_called()
            warning.assert_called_once()
        finally:
            self.window.busy_count = 0

    def test_temperature_session_log_is_created_and_closed_with_connection_lifecycle(self) -> None:
        self.window._begin_temperature_session_log("10.21.33.103")
        path = self.window._temperature_session_log.path
        assert path is not None
        self.assertTrue(path.is_file())
        self.assertTrue(self.window._temperature_session_log.is_open)
        self.assertEqual(self.window.temperature_history_button.text(), "查看历史日志")

        self.window._end_temperature_session_log("test_disconnect")
        self.assertFalse(self.window._temperature_session_log.is_open)
        text = path.read_text(encoding="utf-8")
        self.assertIn("# close_reason=test_disconnect", text)

    def test_second_leg_keeps_explicit_joint_selection_and_never_adds_j4(self) -> None:
        self.window.leg_buttons[1].click()
        self.app.processEvents()

        self.assertFalse(self.window.joint_choice_panel.isHidden())
        self.assertIn("多腿活动", self.window.motion_summary.text())
        self.assertEqual(self.window._selected_legs(), [1, 2])
        self.assertEqual(self.window._selected_joints(), [1])
        self.assertEqual(self.window.motion_mode_combo.currentData(), "multi_leg")
        self.assertTrue(all(button.isEnabled() for button in self.window.joint_buttons))
        self.window.joint_buttons[1].click()
        self.window.joint_buttons[2].click()
        self.app.processEvents()
        self._acknowledge_fixture("full_clearance_fixture")
        self.assertEqual(self.window._selected_joints(), [1, 2, 3])
        self.assertNotIn(4, self.window._selected_joints())
        self.assertFalse(self.window._has_unsupported_joint_selection())

    def test_returning_to_one_leg_restores_free_joint_selection(self) -> None:
        self.window.leg_buttons[1].click()
        self.window.leg_buttons[0].click()
        self.app.processEvents()

        self.assertEqual(self.window._selected_legs(), [2])
        self.assertTrue(all(button.isEnabled() for button in self.window.joint_buttons))
        self.window.joint_buttons[3].click()
        self.window.joint_buttons[0].click()
        self.app.processEvents()
        self.assertEqual(self.window._selected_joints(), [4])
        self.assertEqual(self.window.motion_mode_combo.currentData(), "single_joint")

    def test_selection_changes_keep_a_read_only_verified_controller(self) -> None:
        self.window.deployed = True
        self.window.leg_buttons[1].click()
        self.window.joint_buttons[2].click()
        self.app.processEvents()

        self.assertTrue(self.window.deployed)

    def test_joint_four_is_the_wheel_without_a_separate_mode(self) -> None:
        self.window.joint_buttons[3].click()
        self.window.joint_buttons[0].click()
        self.app.processEvents()
        self.assertEqual(self.window._selected_joints(), [4])
        self.assertIn("轮", self.window.motion_summary.text())
        self.assertTrue(self.window.motion_mode_combo.isHidden())

    def test_at_least_one_leg_and_joint_remain_selected(self) -> None:
        self.window.leg_buttons[0].click()
        self.window.joint_buttons[0].click()
        self.app.processEvents()
        self.assertEqual(self.window._selected_legs(), [1])
        self.assertEqual(self.window._selected_joints(), [1])

    def test_leg_three_is_clickable_and_uses_feedback_guard(self) -> None:
        self.assertTrue(self.window.leg_buttons[2].isEnabled())
        self.window.leg_buttons[2].click()
        self.window.leg_buttons[0].click()
        self.app.processEvents()
        self._acknowledge_fixture("full_clearance_fixture")
        self.assertEqual(self.window._selected_legs(), [3])
        self.assertFalse(self.window._has_unsupported_joint_selection())

    def test_leg_three_combination_requires_pc_calibration_profile(self) -> None:
        self.window.leg_buttons[2].click()
        self.window.leg_buttons[0].click()
        self.window.joint_buttons[1].click()
        self.window.joint_buttons[2].click()
        self.app.processEvents()
        self._acknowledge_fixture("full_clearance_fixture")
        self.assertEqual(self.window._selected_legs(), [3])
        self.assertEqual(self.window._selected_joints(), [1, 2, 3])
        self.assertIn("逐轴完成双侧校准", self.window._motion_block_reason())
        self.assertIn("保护锁定", self.window.mode_notice.text())

    def test_run_card_has_no_checkbox_or_typed_confirmation(self) -> None:
        self.assertFalse(hasattr(self.window, "clearance_check"))
        self.assertFalse(hasattr(self.window, "phrase_edit"))
        self.assertIn("直接点击", self.window.start_gate_label.text())

    def test_main_page_shows_limit_and_temperature_status(self) -> None:
        self.assertFalse(self.window.temperature_card.isHidden())
        self.assertEqual(self.window.temperature_alarm_button.text(), "高温报警 65°C")
        dialog = TemperatureAlarmDialog(self.window)
        self.assertEqual(
            dialog.threshold_spin.minimum(), 50
        )
        self.assertEqual(
            dialog.threshold_spin.maximum(), 120
        )
        dialog.restore(49.0, True)
        self.assertEqual(dialog.threshold_spin.value(), 50)
        dialog.restore(121.0, True)
        self.assertEqual(dialog.threshold_spin.value(), 120)
        self.assertTrue(dialog.auto_stop_check.isChecked())
        dialog.deleteLater()
        self.assertIn("默认双向", self.window.limit_status_label.text())
        self.window._update_limit_status_from_log(
            "[stderr] LIMIT_CONTACT leg=3 joint=2 hit=1"
        )
        self.assertIn("左后腿 髋关节", self.window.limit_status_label.text())
        self.assertIn("第1侧", self.window.limit_status_label.text())
        previous = self.window.limit_status_label.text()
        self.window._update_limit_status_from_log(
            "diagnostic expected LIMIT_CONTACT leg=1 joint=1 hit=9"
        )
        self.assertEqual(self.window.limit_status_label.text(), previous)

    def test_visible_runtime_log_uses_descriptive_axis_names(self) -> None:
        self.window.robot._append_log(  # type: ignore[attr-defined]
            "[反馈] 腿2 J3异常；L4J1离线"
        )
        self.window._poll_state()
        visible = self.window.log_view.toPlainText()
        self.assertIn("右前腿 膝关节异常", visible)
        self.assertIn("右后腿 侧摆关节离线", visible)
        self.assertNotIn("腿2 J3", visible)

    def test_temperature_alarm_settings_are_saved_from_the_title_button(self) -> None:
        dialog = TemperatureAlarmDialog(self.window)

        def edit_and_accept() -> int:
            dialog.threshold_spin.setValue(120)
            dialog.auto_stop_check.setChecked(False)
            return QDialog.Accepted

        with patch(
            "ui.main_window.TemperatureAlarmDialog", return_value=dialog
        ), patch.object(dialog, "exec_", side_effect=edit_and_accept):
            self.window.temperature_alarm_button.click()

        self.assertEqual(self.window.temperature_warning_celsius, 120.0)
        self.assertFalse(self.window.temperature_alarm_auto_stop)
        self.assertEqual(self.window.temperature_alarm_button.text(), "高温报警 120°C")
        self.assertEqual(
            self.window.settings.value(
                "temperature_alarm/threshold_celsius", 0.0, type=float
            ),
            120.0,
        )
        self.assertFalse(
            self.window.settings.value(
                "temperature_alarm/auto_stop", True, type=bool
            )
        )

    def test_temperature_alarm_marks_joint_red_button_and_stops_only_once(self) -> None:
        self.window._temperature_monitor_enabled = True

        def telemetry(source_ns: int, motor_temperature: float) -> str:
            return "CD1_TEMPERATURE_V1 " + f"source_ns={source_ns} " + " ".join(
                f"L{index // 4 + 1}J{index % 4 + 1}="
                f"{index / 10},0,0,"
                f"{motor_temperature if index == 0 else 40.0},41.0,1,{100 + index}"
                for index in range(16)
            )

        self.window.robot._running = True  # type: ignore[attr-defined]
        try:
            with patch.object(self.window, "_stop_test") as stop_test:
                self.window.robot._append_telemetry(  # type: ignore[attr-defined]
                    telemetry(1_000_000_000, 65.0)
                )
                self.window._poll_state()
                self.window.robot._append_telemetry(  # type: ignore[attr-defined]
                    telemetry(1_200_000_000, 66.0)
                )
                self.window._poll_state()

                stop_test.assert_called_once_with()
                self.assertTrue(self.window._temperature_alarm_active)
                self.assertEqual(
                    self.window.temperature_alarm_button.property("role"), "danger"
                )
                self.assertIn("66.0°C", self.window.temperature_alarm_button.text())
                self.assertIn(
                    "#F3B65A", self.window.temperature_labels[(1, 1)].styleSheet()
                )

                self.window.robot._append_telemetry(  # type: ignore[attr-defined]
                    telemetry(1_400_000_000, 64.9)
                )
                self.window._poll_state()

            self.assertFalse(self.window._temperature_alarm_active)
            self.assertEqual(self.window.temperature_alarm_button.property("role"), "")
            self.assertEqual(self.window.temperature_alarm_button.text(), "高温报警 65°C")
            self.assertEqual(self.window.temperature_labels[(1, 1)].styleSheet(), "")
        finally:
            self.window.robot._running = False  # type: ignore[attr-defined]

    def test_temperature_alarm_can_warn_without_stopping(self) -> None:
        self.window.temperature_warning_celsius = 70.0
        self.window.temperature_alarm_auto_stop = False
        self.window.robot._running = True  # type: ignore[attr-defined]
        try:
            with patch.object(self.window, "_stop_test") as stop_test:
                self.window._update_temperature_alarm(
                    [70.0] + [40.0] * 31,
                    ["腿1 J1 电机 70.0°C"],
                )
            stop_test.assert_not_called()
            self.assertTrue(self.window._temperature_alarm_active)
            self.assertEqual(
                self.window.temperature_alarm_button.property("role"), "danger"
            )
        finally:
            self.window.robot._running = False  # type: ignore[attr-defined]

    def test_temperature_alarm_remains_single_flight_during_sustained_heat(self) -> None:
        self.window.robot._running = True  # type: ignore[attr-defined]
        try:
            with patch.object(self.window, "_stop_test") as stop_test:
                for index in range(500):
                    temperature = 65.0 + (index % 20) / 10.0
                    self.window._update_temperature_alarm(
                        [temperature] + [40.0] * 31,
                        [f"腿1 J1 电机 {temperature:.1f}°C"],
                    )
                    if index % 50 == 0:
                        self.app.processEvents()
                stop_test.assert_called_once_with()
                self.assertTrue(self.window._temperature_alarm_active)

                self.window._update_temperature_alarm([64.9] * 32, [])

            self.assertFalse(self.window._temperature_alarm_active)
            self.assertEqual(self.window.temperature_alarm_button.property("role"), "")
        finally:
            self.window.robot._running = False  # type: ignore[attr-defined]

    def test_runtime7_tap_is_not_merged_into_collector_b_results(self) -> None:
        self.window._temperature_monitor_enabled = True
        line = "CD1_TEMPERATURE_V1 source_ns=123456789 " + " ".join(
            f"L{index // 4 + 1}J{index % 4 + 1}="
            f"{index / 10},0,0,{30 + index / 10},"
            f"{40 + index / 10},{0 if index == 5 else 1},{100 + index}"
            for index in range(16)
        )
        self.window.robot._append_telemetry(line)  # type: ignore[attr-defined]
        self.window._poll_state()
        self.assertNotIn("电 30.0°C", self.window.temperature_labels[(1, 1)].text())
        self.assertEqual(self.window._temperature_telemetry_sequence, 1)

    def test_connected_wifi_entry_uses_profile_companion_for_temperature(self) -> None:
        self.window.host_edit.setText("10.21.41.1")
        self.window.compatibility_profile = SimpleNamespace(
            identity_canonical_host="10.21.33.103",
            identity_host="10.21.41.1",
            companion_host="10.21.33.106",
        )
        with patch("ui.main_window.TemperatureStreamClient") as stream, patch(
            "ui.main_window.TemperatureMonitorWorker"
        ) as worker_type:
            self.window._start_temperature_monitor()

        kwargs = stream.call_args.kwargs
        self.assertEqual(kwargs["identity_host"], "10.21.33.106")
        self.assertEqual(kwargs["source_identity_host"], "10.21.33.103")
        self.assertEqual(
            kwargs["fallback_hosts"],
            ("10.21.33.103", "10.21.41.1"),
        )
        self.assertTrue(kwargs["exclusive_feedback_collector"])
        worker_type.assert_called_once_with(stream.return_value)
        worker_type.return_value.start.assert_called_once_with()

    def test_starting_temperature_monitor_twice_keeps_one_collector_b(self) -> None:
        with patch("ui.main_window.TemperatureStreamClient") as stream, patch(
            "ui.main_window.TemperatureMonitorWorker"
        ) as worker_type:
            self.window._start_temperature_monitor()
            self.window._start_temperature_monitor()
        stream.assert_called_once()
        worker_type.assert_called_once_with(stream.return_value)
        worker_type.return_value.start.assert_called_once_with()

    def test_reconnect_waits_for_old_collector_before_starting_one_replacement(
        self,
    ) -> None:
        old_worker = Mock()
        old_worker.drain.return_value = [("finished", None)]
        self.window._temperature_worker = old_worker
        self.window._temperature_monitor_enabled = False
        with patch.object(
            type(self.window.robot),
            "connected",
            new_callable=PropertyMock,
            return_value=True,
        ), patch("ui.main_window.TemperatureStreamClient") as stream, patch(
            "ui.main_window.TemperatureMonitorWorker"
        ) as worker_type:
            self.window._start_temperature_monitor()
            self.assertTrue(self.window._temperature_monitor_restart_pending)
            stream.assert_not_called()
            self.window._drain_temperature_worker()

        stream.assert_called_once()
        worker_type.assert_called_once_with(stream.return_value)
        worker_type.return_value.start.assert_called_once_with()
        self.assertIs(self.window._temperature_worker, worker_type.return_value)

    def test_reconnect_transfers_unresolved_remote_owner_to_new_b(self) -> None:
        ownership = {
            "capture_host": "10.88.0.103",
            "capture_pid": 9001,
            "capture_interface": "eth1",
            "capture_mode": "ecan",
            "trigger_host": None,
            "trigger_pid": None,
        }
        old_worker = Mock()
        old_worker.client.export_pending_remote_ownership.return_value = ownership
        old_worker.drain.return_value = [("finished", None)]
        self.window._temperature_worker = old_worker
        self.window._temperature_monitor_enabled = False

        with patch.object(
            type(self.window.robot),
            "connected",
            new_callable=PropertyMock,
            return_value=True,
        ), patch("ui.main_window.TemperatureStreamClient") as stream, patch(
            "ui.main_window.TemperatureMonitorWorker"
        ) as worker_type:
            self.window._start_temperature_monitor()
            self.window._drain_temperature_worker()

        kwargs = stream.call_args.kwargs
        self.assertIn("10.88.0.103", kwargs["fallback_hosts"])
        stream.return_value.adopt_pending_remote_ownership.assert_called_once_with(
            ownership
        )
        worker_type.return_value.start.assert_called_once_with()

    def test_motion_start_requests_process_profile_on_the_same_b(self) -> None:
        worker = Mock()
        worker.client.request_profile.return_value = True
        self.window._temperature_worker = worker
        self.window._temperature_monitor_enabled = True
        self.window._temperature_previous_robot_running = False
        self.window.robot._running = True  # type: ignore[attr-defined]
        try:
            # The early robot.running edge is only process creation; it must
            # not switch before the exact vendor "测试开始" confirmation.
            self.window._maintain_temperature_feedback_source()
            worker.client.request_profile.assert_not_called()
            self.window._maintain_temperature_feedback_source("process")
        finally:
            self.window.robot._running = False  # type: ignore[attr-defined]

        worker.client.request_profile.assert_called_once_with("process")
        self.assertIs(self.window._temperature_worker, worker)
        self.assertIn("同一个B", self.window.temperature_status_label.text())

    def test_motion_start_and_stop_keep_one_b_and_one_tracker(self) -> None:
        worker = Mock()
        worker.client.request_profile.return_value = True
        tracker = self.window._temperature_tracker
        self.window._temperature_worker = worker
        self.window._temperature_monitor_enabled = True
        self.window._temperature_previous_robot_running = False

        with patch.object(tracker, "reset") as reset:
            self.window.robot._running = True  # type: ignore[attr-defined]
            self.window._maintain_temperature_feedback_source("process")
            # A repeated poll while still running is not another handoff.
            self.window._maintain_temperature_feedback_source()
            self.window.robot._running = False  # type: ignore[attr-defined]
            self.window._maintain_temperature_feedback_source()

        self.assertEqual(
            worker.client.request_profile.call_args_list,
            [call("process"), call("rtps")],
        )
        self.assertIs(self.window._temperature_worker, worker)
        self.assertIs(self.window._temperature_tracker, tracker)
        reset.assert_not_called()

    def test_motion_edges_never_restart_temperature_feedback_services(self) -> None:
        worker = Mock()
        worker.client.request_profile.return_value = True
        self.window._temperature_worker = worker
        self.window._temperature_monitor_enabled = True
        self.window.robot.ensure_temperature_feedback_services = Mock()

        self.window.robot._running = True  # type: ignore[attr-defined]
        self.window._maintain_temperature_feedback_source("process")
        self.window.robot._running = False  # type: ignore[attr-defined]
        self.window._maintain_temperature_feedback_source("rtps")
        self.window._maintain_temperature_feedback_source()

        self.assertEqual(
            worker.client.request_profile.call_args_list,
            [call("process"), call("rtps")],
        )
        self.window.robot.ensure_temperature_feedback_services.assert_not_called()

    def test_handoff_wait_keeps_last_real_frame_visible(self) -> None:
        worker = Mock()
        worker.drain.return_value = [("state", "等待新的只读反馈源")]
        self.window._temperature_worker = worker
        self.window._temperature_monitor_enabled = True
        self.window._temperature_last_sample_monotonic = 1.0
        label = self.window.temperature_labels[(1, 1)]
        label.setText("左前 侧摆 角 +1.0°\n电 30.0°C 驱 40.0°C")

        self.window._drain_temperature_worker()

        self.assertIn("角 +1.0°", label.text())
        self.assertIn("保留上一帧真实数据", self.window.temperature_status_label.text())

    def test_deliverable_has_no_camera_dependency(self) -> None:
        self.assertFalse(hasattr(self.window, "camera_button"))
        self.assertFalse(hasattr(self.window, "camera_dialog"))

    def test_subtitle_does_not_add_aos_page_copy(self) -> None:
        self.assertNotIn(" AOS", self.window.payload_label.text())

    def test_manual_deploy_diagnostics_are_hidden_but_safe_parameters_are_visible(self) -> None:
        self.assertTrue(self.window.deploy_button.isHidden())
        self.assertTrue(self.window.preflight_card.isHidden())
        self.assertTrue(self.window.restore_button.isHidden())
        self.assertFalse(self.window.parameter_button.isHidden())

    def test_main_card_has_one_parameter_entry_and_no_inline_summary(self) -> None:
        self.assertFalse(hasattr(self.window, "parameter_summary"))
        self.assertIs(
            self.window.run_count_spin,
            self.window.parameter_dialog.cycle_count_spin,
        )
        self.assertIs(
            self.window.wheel_speed_control_spin,
            self.window.parameter_dialog.wheel_speed_spin,
        )
        self.assertEqual(self.window.parameter_button.text(), "参数设置…")

    def test_parameter_button_opens_dialog_and_saves_accepted_values(self) -> None:
        dialog = self.window.parameter_dialog

        def edit_and_accept() -> int:
            dialog.cycle_count_spin.setValue(24)
            dialog.wheel_speed_spin.setValue(0.08)
            return QDialog.Accepted

        with patch.object(dialog, "exec_", side_effect=edit_and_accept) as opened:
            self.window.parameter_button.click()

        opened.assert_called_once_with()
        self.assertEqual(
            self.window.settings.value(
                "motion/factory_cycle_count", 0, type=int
            ),
            24,
        )
        self.assertEqual(
            self.window.settings.value("motion/wheel_speed", 0.0, type=float),
            0.08,
        )

    def test_unverified_fatigue_and_limit_adapter_cannot_reach_remote_start(self) -> None:
        transport = Mock()
        transport.is_active.return_value = True
        client = Mock()
        client.get_transport.return_value = transport
        self.window.robot._client = client
        self.window.robot._compatibility_profile = SimpleNamespace(
            motion_allowed=True,
            selected_motion_route="factory_ecan_isolator",
            block_reason="",
            route=lambda _name: SimpleNamespace(
                status="supported",
                verified_operations=("factory_single_run",),
            ),
        )
        self.window.compatibility_profile = self.window.robot._compatibility_profile
        self.window.deployed = True
        self.window._run_task = Mock()  # type: ignore[method-assign]
        with patch("ui.main_window.QMessageBox.warning") as warning:
            self.window._start_test()
        self.window._run_task.assert_not_called()  # type: ignore[union-attr]
        warning.assert_called_once()
        self.assertIn("分段疲劳运行", warning.call_args.args[2])
        self.assertIn("力矩/限位反转", warning.call_args.args[2])

    def test_pc_plan_error_is_shown_without_starting_a_background_or_remote_task(self) -> None:
        transport = Mock()
        transport.is_active.return_value = True
        client = Mock()
        client.get_transport.return_value = transport
        self.window.robot._client = client
        profile = SimpleNamespace(
            motion_allowed=True,
            selected_motion_route="factory_ecan_isolator",
            block_reason="",
            route=lambda _name: SimpleNamespace(
                status="supported",
                verified_operations=("fatigue_runtime", "limit_exploration"),
            ),
        )
        self.window.robot._compatibility_profile = profile
        self.window.compatibility_profile = profile
        self.window.deployed = True
        self.window.robot.build_reference_fatigue_plan = Mock(
            side_effect=RobotError("offline plan rejected")
        )  # type: ignore[method-assign]
        self.window._run_task = Mock()  # type: ignore[method-assign]

        with patch("ui.main_window.QMessageBox.warning") as warning:
            self.window._start_test()

        self.window._run_task.assert_not_called()  # type: ignore[union-attr]
        warning.assert_called_once()
        self.assertIn("offline plan rejected", warning.call_args.args[2])

    def test_j4_selection_creates_wheel_plan_not_mechanical_limit_plan(self) -> None:
        transport = Mock()
        transport.is_active.return_value = True
        client = Mock()
        client.get_transport.return_value = transport
        self.window.robot._client = client
        self.window.robot._compatibility_profile = SimpleNamespace(
            motion_allowed=True,
            selected_motion_route="factory_ecan_isolator",
            block_reason="",
            route=lambda _name: SimpleNamespace(
                status="supported",
                verified_operations=("fatigue_runtime", "wheel_low_speed"),
            ),
        )
        self.window.compatibility_profile = self.window.robot._compatibility_profile
        self.window.deployed = True
        # v2.2 starts with every source-INI switch off. Select J1 explicitly
        # before toggling to J4; otherwise this test accidentally asks the
        # modal fixture validator to approve a mixed J1+J4 plan.
        self.window.leg_buttons[0].setChecked(True)
        self.window.joint_buttons[0].setChecked(True)
        self.window.joint_buttons[3].click()
        self.window.joint_buttons[0].click()
        self._acknowledge_fixture("wheel_fixture")
        wheel_builder = Mock(wraps=self.window.robot.build_reference_wheel_low_speed_plan)
        limit_builder = Mock(wraps=self.window.robot.build_reference_limit_probe_plan)
        self.window.robot.build_reference_wheel_low_speed_plan = wheel_builder  # type: ignore[method-assign]
        self.window.robot.build_reference_limit_probe_plan = limit_builder  # type: ignore[method-assign]
        self.window._run_task = Mock()  # type: ignore[method-assign]
        with patch("ui.main_window.QMessageBox.warning"):
            self.window._start_test()
        # The wheel plan is built once to derive the safe full-cycle duration
        # and once as the immutable operation plan dispatched by the UI.
        self.assertEqual(wheel_builder.call_count, 2)
        limit_builder.assert_not_called()
        self.window._run_task.assert_called_once()  # type: ignore[union-attr]

    def test_sdk_trajectory_is_applied_only_to_selected_joints(self) -> None:
        source = SDK_PAYLOAD.read_text(encoding="utf-8")
        self.assertIn('if selected and self.phase in ("motion", "return"):', source)
        self.assertNotIn('if self.phase in ("motion", "return"):\n                amplitude =', source)
        self.assertIn("if not selected:", source)
        self.assertIn("joint.kp = 0.0\n                joint.kd = 0.0\n                continue", source)
        self.assertIn("MOTION_NOT_ISOLATED", source)

    def test_server_failure_releases_all_joint_gains(self) -> None:
        source = SDK_PAYLOAD.read_text(encoding="utf-8")
        server_motion = source[source.index("def run_server_motion"):source.index("def server_main")]
        self.assertIn('node.set_phase("release")', server_motion)
        self.assertIn("SDK_EXIT result=", server_motion)

    def test_server_powers_joints_before_entering_sdk_mode(self) -> None:
        source = SDK_PAYLOAD.read_text(encoding="utf-8")
        server_motion = source[source.index("def run_server_motion"):source.index("def server_main")]
        entry = source[source.index("def enter_sdk_safely"):source.index("def run_server_motion")]
        self.assertIn("enter_sdk_safely(node, config)", server_motion)
        self.assertIn("power_result = node.call_joint_power(1)", entry)
        self.assertLess(
            entry.index("node.begin_sdk_entry_guard()"),
            entry.index("power_result = node.call_joint_power(1)"),
        )
        self.assertLess(
            entry.index("power_result = node.call_joint_power(1)"),
            entry.index("result = node.call_sdk(config.sdk_rate)"),
        )
        self.assertIn("SDK_ENTRY_ISOLATED", entry)
        self.assertIn("stale or external SDK mode", entry)

    def test_server_releases_gains_when_control_connection_closes(self) -> None:
        source = SDK_PAYLOAD.read_text(encoding="utf-8")
        server = source[source.index("def server_main"):source.index("def main")]
        self.assertIn('node.set_phase("release")', server)
        self.assertIn("SERVER_RELEASED_ZERO_GAIN", server)
        self.assertIn("SDK_EXIT result=", server)

    def test_torque_threshold_is_monitoring_only(self) -> None:
        source = SDK_PAYLOAD.read_text(encoding="utf-8")
        observer = source[
            source.index("def _observe_selected_feedback"):
            source.index("def feedback_ready")
        ]
        self.assertIn("MONITOR_WARNING", observer)
        self.assertNotIn("abort_reason", observer)
        self.assertNotIn('self.phase = "hold"', observer)

    def test_direct_cycle_releases_unselected_axes_and_waits_for_feedback(self) -> None:
        source = DIRECT_CYCLE_PAYLOAD.read_text(encoding="utf-8")
        self.assertIn("START_ACCEPTED", source)
        self.assertIn("WAITING_FOR_FEEDBACK", source)
        self.assertIn("LIMIT_REBOUND", source)
        self.assertIn("joint4=wheel", source)
        self.assertIn("auto units = passive_units(feedback);", source)
        self.assertIn("command.kp = 0;", source)
        self.assertIn("command.control = 4;", source)
        self.assertIn("kCd1FactoryTorques", source)

    def test_motion_preset_updates_visible_parameters(self) -> None:
        dialog = self.window.parameter_dialog
        dialog.preset_combo.setCurrentText("标准摆动")
        dialog._apply_selected_preset()
        values = dialog.values()
        self.assertEqual(values["kp"], 400.0)
        self.assertEqual(values["kd"], 20.0)
        self.assertEqual(values["swing_freq"], 0.10)
        self.assertEqual(values["motion_amplitude"], 0.250)
        self.assertEqual(values["wheel_speed"], 0.10)
        self.assertTrue(values["wheel_position_servo_enabled"])
        self.assertEqual(values["torque_limit"], 3.0)

    def test_limit_speed_is_user_adjustable_down_to_one_hundredth_rad_s(self) -> None:
        speed = self.window.parameter_dialog.limit_speed_spin
        self.assertEqual(speed.minimum(), 0.01)
        self.assertEqual(speed.maximum(), 0.25)
        speed.setValue(0.03)
        self.assertEqual(self.window.parameter_dialog.values()["limit_speed"], 0.03)

    def test_fatigue_segmentation_controls_are_bounded_and_reach_parameters(self) -> None:
        dialog = self.window.parameter_dialog
        self.assertEqual(dialog.cycle_count_spin.maximum(), 200_000)
        self.assertEqual(self.window.run_count_spin.maximum(), 200_000)
        dialog.segment_cycles_spin.setValue(50)
        dialog.segment_pause_spin.setValue(7.0)
        dialog.maximum_hours_spin.setValue(12.0)
        values = self.window._parameters()
        self.assertEqual(values["fatigue_segment_cycles"], 50)
        self.assertEqual(values["fatigue_pause_seconds"], 7.0)
        self.assertEqual(values["fatigue_maximum_hours"], 12.0)

    def test_visible_feedback_safety_bounds_match_the_bottom_layer(self) -> None:
        dialog = self.window.parameter_dialog
        self.assertEqual(dialog.velocity_limit_spin.minimum(), 0.01)
        self.assertEqual(dialog.velocity_limit_spin.maximum(), 0.10)
        self.assertEqual(dialog.feedback_timeout_spin.minimum(), 0.3)
        self.assertEqual(dialog.feedback_timeout_spin.maximum(), 2.0)

    def test_dialog_j4_low_speed_control_is_bounded_and_reaches_planner(self) -> None:
        speed = self.window.wheel_speed_control_spin
        self.assertIs(speed, self.window.parameter_dialog.wheel_speed_spin)
        self.assertEqual(speed.minimum(), 0.01)
        self.assertEqual(speed.maximum(), 0.25)
        speed.setValue(0.12)
        self.app.processEvents()
        self.assertEqual(self.window.parameter_dialog.wheel_speed_spin.value(), 0.12)
        self.assertEqual(self.window._parameters()["wheel_speed"], 0.12)

    def test_reference_adapter_is_installed_but_wheel_speed_freezes_during_a_run(self) -> None:
        self.assertIsInstance(
            self.window.robot._reference_runtime_adapter,
            ExistingFactoryReferenceAdapter,
        )
        with self.window.robot._lock:
            self.window.robot._reference_runtime_running = True
        try:
            self.window._update_controls()
            self.assertFalse(self.window.wheel_speed_control_spin.isEnabled())
            self.assertFalse(self.window.parameter_button.isEnabled())
        finally:
            with self.window.robot._lock:
                self.window.robot._reference_runtime_running = False
            self.window._update_controls()

    def test_parameters_and_selection_persist(self) -> None:
        self.window.run_count_spin.setValue(12)
        self.window.wheel_speed_control_spin.setValue(0.12)
        self.window.leg_buttons[1].click()
        self.window.leg_buttons[2].click()
        self.window.joint_buttons[1].click()
        self.window.joint_buttons[2].click()
        self.window.joint_buttons[3].click()
        self.window._save_settings()
        self.window.settings.sync()

        restored = MainWindow(
            ARCHIVE,
            Path(self.temp_dir.name) / "restored",
            settings=QSettings(str(self.settings_path), QSettings.IniFormat),
        )
        try:
            self.assertEqual(restored.parameter_dialog.freq_spin.value(), 0.05)
            self.assertEqual(restored.parameter_dialog.amplitude_spin.value(), 0.250)
            self.assertEqual(restored.parameter_dialog.kp_spin.value(), 400.0)
            self.assertEqual(restored.parameter_dialog.kd_spin.value(), 20.0)
            self.assertEqual(restored.parameter_dialog.wheel_speed_spin.value(), 0.12)
            self.assertEqual(restored.wheel_speed_control_spin.value(), 0.12)
            self.assertEqual(
                restored.test_environment_combo.currentData(),
                "unconfirmed",
            )
            self.assertIsNone(
                restored.settings.value("motion/test_environment", None)
            )
            self.assertEqual(restored.parameter_dialog.cycle_count_spin.value(), 12)
            self.assertEqual(restored.run_count_spin.value(), 12)
            self.assertEqual(restored.motion_mode_combo.currentData(), "multi_leg")
            self.assertEqual(restored._selected_legs(), [1, 2, 3])
            self.assertEqual(restored._selected_joints(), [1, 2, 3, 4])
            self.assertIn("左前腿、右前腿、左后腿", restored.motion_summary.text())
            self.assertIn(
                "每腿 侧摆关节、髋关节、膝关节、轮关节",
                restored.motion_summary.text(),
            )
        finally:
            restored.close()


if __name__ == "__main__":
    unittest.main()
