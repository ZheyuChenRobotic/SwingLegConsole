from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QApplication

from ui.main_window import MainWindow


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"
SDK_PAYLOAD = ROOT / "payload" / "cd1_joint_motion_test.txt"
DIRECT_CYCLE_PAYLOAD = ROOT / "payload" / "cd1_cycle_controller.cpp"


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

    def tearDown(self) -> None:
        self.window.close()
        self.temp_dir.cleanup()

    def test_single_leg_can_select_one_or_multiple_joints_directly(self) -> None:
        self.assertFalse(self.window.joint_choice_panel.isHidden())
        self.assertEqual(self.window._selected_legs(), [1])
        self.assertEqual(self.window._selected_joints(), [1])

        self.window.joint_buttons[2].click()
        self.window.joint_buttons[3].click()
        self.app.processEvents()

        self.assertTrue(all(button.isEnabled() for button in self.window.joint_buttons))
        self.assertEqual(self.window.motion_mode_combo.currentData(), "multi_joint")
        self.assertEqual(self.window._selected_legs(), [1])
        self.assertEqual(self.window._selected_joints(), [1, 3, 4])
        self.assertIn("腿1", self.window.motion_summary.text())
        self.assertIn("关节3", self.window.motion_summary.text())
        self.assertFalse(self.window._has_unsupported_joint_selection())

    def test_second_leg_keeps_both_legs_and_forces_all_joints(self) -> None:
        self.window.leg_buttons[1].click()
        self.app.processEvents()

        self.assertFalse(self.window.joint_choice_panel.isHidden())
        self.assertIn("多腿活动", self.window.motion_summary.text())
        self.assertEqual(self.window._selected_legs(), [1, 2])
        self.assertEqual(self.window._selected_joints(), [1, 2, 3, 4])
        self.assertEqual(self.window.motion_mode_combo.currentData(), "multi_leg")
        self.assertTrue(all(not button.isEnabled() for button in self.window.joint_buttons))
        self.assertFalse(self.window._has_unsupported_joint_selection())

    def test_returning_to_one_leg_restores_free_joint_selection(self) -> None:
        self.window.leg_buttons[1].click()
        self.window.leg_buttons[0].click()
        self.app.processEvents()

        self.assertEqual(self.window._selected_legs(), [2])
        self.assertTrue(all(button.isEnabled() for button in self.window.joint_buttons))
        self.window.joint_buttons[0].click()
        self.window.joint_buttons[1].click()
        self.window.joint_buttons[2].click()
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
        self.assertEqual(self.window._selected_legs(), [3])
        self.assertFalse(self.window._has_unsupported_joint_selection())

    def test_leg_three_combination_requires_pc_calibration_profile(self) -> None:
        self.window.leg_buttons[2].click()
        self.window.leg_buttons[0].click()
        self.window.joint_buttons[3].click()
        self.app.processEvents()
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
        self.assertIn("默认双向", self.window.limit_status_label.text())
        self.window._update_limit_status_from_log(
            "[stderr] LIMIT_CONTACT leg=3 joint=2 hit=1"
        )
        self.assertIn("腿3 关节2", self.window.limit_status_label.text())
        self.assertIn("第1侧", self.window.limit_status_label.text())

    def test_connected_wifi_entry_uses_profile_companion_for_temperature(self) -> None:
        class RecordingPool:
            worker = None

            def start(self, worker) -> None:
                self.worker = worker

        self.window.thread_pool = RecordingPool()
        self.window.host_edit.setText("10.21.41.1")
        self.window.compatibility_profile = SimpleNamespace(
            identity_canonical_host="10.21.33.103",
            identity_host="10.21.41.1",
            companion_host="10.21.33.106",
        )
        with patch("ui.main_window.TemperatureStreamClient") as stream:
            self.window._start_temperature_monitor()

        kwargs = stream.call_args.kwargs
        self.assertEqual(kwargs["identity_host"], "10.21.33.106")
        self.assertEqual(kwargs["source_identity_host"], "10.21.33.103")
        self.assertEqual(
            kwargs["fallback_hosts"],
            ("10.21.33.103", "10.21.41.1"),
        )
        self.assertIsNotNone(self.window.thread_pool.worker)

    def test_deliverable_has_no_camera_dependency(self) -> None:
        self.assertFalse(hasattr(self.window, "camera_button"))
        self.assertFalse(hasattr(self.window, "camera_dialog"))

    def test_subtitle_does_not_add_aos_page_copy(self) -> None:
        self.assertNotIn(" AOS", self.window.payload_label.text())

    def test_manual_deploy_and_diagnostic_buttons_are_hidden(self) -> None:
        self.assertTrue(self.window.deploy_button.isHidden())
        self.assertTrue(self.window.preflight_card.isHidden())
        self.assertTrue(self.window.restore_button.isHidden())
        self.assertTrue(self.window.parameter_button.isHidden())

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
        )
        self.window.compatibility_profile = self.window.robot._compatibility_profile
        self.window.deployed = True
        self.window._run_task = Mock()  # type: ignore[method-assign]
        with patch("ui.main_window.QMessageBox.warning") as warning:
            self.window._start_test()
        self.window._run_task.assert_not_called()  # type: ignore[union-attr]
        warning.assert_called_once()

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
        )
        self.window.compatibility_profile = self.window.robot._compatibility_profile
        self.window.deployed = True
        self.window.joint_buttons[3].click()
        self.window.joint_buttons[0].click()
        wheel_builder = Mock(wraps=self.window.robot.build_reference_wheel_low_speed_plan)
        limit_builder = Mock(wraps=self.window.robot.build_reference_limit_probe_plan)
        self.window.robot.build_reference_wheel_low_speed_plan = wheel_builder  # type: ignore[method-assign]
        self.window.robot.build_reference_limit_probe_plan = limit_builder  # type: ignore[method-assign]
        self.window._run_task = Mock()  # type: ignore[method-assign]
        with patch("ui.main_window.QMessageBox.warning"):
            self.window._start_test()
        wheel_builder.assert_called_once()
        limit_builder.assert_not_called()
        self.window._run_task.assert_not_called()  # type: ignore[union-attr]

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

    def test_leg_speed_is_user_adjustable_down_to_one_hundredth_hz(self) -> None:
        speed = self.window.parameter_dialog.freq_spin
        self.assertEqual(speed.minimum(), 0.01)
        self.assertEqual(speed.maximum(), 0.50)
        speed.setValue(0.03)
        self.assertEqual(self.window.parameter_dialog.values()["swing_freq"], 0.03)

    def test_visible_j4_low_speed_control_is_bounded_and_mirrored_to_planner(self) -> None:
        speed = self.window.wheel_speed_control_spin
        self.assertFalse(speed.isHidden())
        self.assertEqual(speed.minimum(), 0.01)
        self.assertEqual(speed.maximum(), 0.25)
        speed.setValue(0.12)
        self.app.processEvents()
        self.assertEqual(self.window.parameter_dialog.wheel_speed_spin.value(), 0.12)
        self.assertEqual(self.window._parameters()["wheel_speed"], 0.12)

    def test_parameters_and_selection_persist(self) -> None:
        self.window.run_count_spin.setValue(12)
        self.window.wheel_speed_control_spin.setValue(0.12)
        self.window.leg_buttons[1].click()
        self.window.leg_buttons[2].click()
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
            self.assertEqual(restored.parameter_dialog.cycle_count_spin.value(), 12)
            self.assertEqual(restored.run_count_spin.value(), 12)
            self.assertEqual(restored.motion_mode_combo.currentData(), "multi_leg")
            self.assertEqual(restored._selected_legs(), [1, 2, 3])
            self.assertEqual(restored._selected_joints(), [1, 2, 3, 4])
            self.assertIn("腿1、腿2、腿3", restored.motion_summary.text())
            self.assertIn("每腿关节1～4", restored.motion_summary.text())
        finally:
            restored.close()


if __name__ == "__main__":
    unittest.main()
