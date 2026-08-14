from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import PropertyMock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QApplication

from controller.quick_check import (
    COMPLETE_CHECK_PHASES,
    QUICK_CHECK_PHASES,
    OneClickInspectionSession,
)
from controller.robot import RobotError
from ui.main_window import MainWindow
from ui.one_click_inspection_report_dialog import (
    OneClickInspectionReportDialog,
    load_inspection_series,
    save_excel_copy,
)


ROOT = Path(__file__).resolve().parents[1]


class OneClickInspectionUiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        root = Path(self.temporary.name)
        self.window = MainWindow(
            ROOT / "resources" / "swing-leg-20260804.zip",
            root,
            runtime_package_dir=ROOT.parent / "7",
            settings=QSettings(str(root / "settings.ini"), QSettings.IniFormat),
            application_directory=root,
        )
        self.app.processEvents()

    def tearDown(self) -> None:
        if self.window._inspection_active and self.window._inspection_session is not None:
            self.window._finish_inspection_reporting("manual_stop", stop_confirmed=True)
        self.window._inspection_active = False
        self.window.close()
        self.temporary.cleanup()

    def test_two_named_one_click_buttons_are_available_while_disconnected(self) -> None:
        self.assertEqual(self.window.quick_inspection_button.text(), "快速检测（约5分钟）")
        self.assertEqual(self.window.complete_inspection_button.text(), "一键检测（约15分钟）")
        self.assertTrue(self.window.quick_inspection_button.isEnabled())
        self.assertTrue(self.window.complete_inspection_button.isEnabled())
        self.assertIn("21项/300秒", self.window.quick_inspection_button.toolTip())
        self.assertIn("7项/780秒", self.window.complete_inspection_button.toolTip())

    def test_two_one_click_buttons_remain_side_by_side_at_1366_width(self) -> None:
        self.window.resize(1366, 768)
        self.window.show()
        self.app.processEvents()
        quick = self.window.quick_inspection_button.geometry()
        complete = self.window.complete_inspection_button.geometry()
        self.assertEqual(quick.y(), complete.y())
        self.assertGreaterEqual(quick.width(), 140)
        self.assertGreaterEqual(complete.width(), 140)
        self.assertGreater(complete.x(), quick.x())

    def test_duration_shortcut_row_is_removed_but_manual_editor_remains(self) -> None:
        self.assertEqual(self.window.countdown_preset_buttons, [])
        self.assertFalse(self.window.countdown_hour_spin.isHidden())
        self.assertFalse(self.window.countdown_minute_spin.isHidden())
        self.assertFalse(self.window.countdown_second_spin.isHidden())
        self.assertFalse(self.window.countdown_adopt_button.isHidden())

    def test_disconnected_click_uses_auto_connect_without_touching_user_selection(self) -> None:
        original_legs = self.window._selected_legs()
        original_joints = self.window._selected_joints()
        self.window._set_countdown_preset(30)
        self.window._adopt_countdown()
        captured: dict[str, object] = {}

        def fake_connect(*args: object, **kwargs: object) -> None:
            captured["args"] = args
            captured.update(kwargs)

        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=False,
            ),
            patch.object(self.window, "_connect_robot", side_effect=fake_connect),
        ):
            self.window._start_one_click_inspection("quick")

        self.assertTrue(self.window._inspection_active)
        self.assertEqual(len(self.window._inspection_phases), 21)
        self.assertTrue(callable(captured.get("on_connected")))
        self.assertTrue(callable(captured.get("on_failed")))
        self.assertEqual(self.window._selected_legs(), original_legs)
        self.assertEqual(self.window._selected_joints(), original_joints)
        self.assertEqual(self.window._countdown_adopted_seconds, 30)

    def test_automatic_connection_does_not_require_prestart_feedback(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "quick"
        self.window._inspection_generation = 7
        self.window._temperature_last_sample_monotonic = 0.0
        self.window._temperature_monitor_enabled = False
        order: list[str] = []

        def start_monitor() -> None:
            order.append("capture")
            self.window._temperature_monitor_enabled = True

        def launch(generation: int) -> None:
            self.assertEqual(generation, 7)
            order.append("launch")

        with (
            patch("ui.main_window.QTimer.singleShot") as single_shot,
            patch.object(self.window, "_start_temperature_monitor", side_effect=start_monitor),
            patch.object(self.window, "_launch_one_click_inspection", side_effect=launch),
        ):
            self.window._inspection_auto_connected(7)
        self.assertEqual(order, ["capture", "launch"])
        single_shot.assert_not_called()

    def test_already_connected_without_feedback_launches_without_alarm_or_timer(self) -> None:
        self.window._temperature_last_sample_monotonic = 0.0
        self.window._temperature_monitor_enabled = True
        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch("ui.main_window.QTimer.singleShot") as single_shot,
            patch.object(self.window, "_launch_one_click_inspection") as launch,
        ):
            self.window._start_one_click_inspection("quick")
        launch.assert_called_once_with(self.window._inspection_generation)
        single_shot.assert_not_called()
        self.assertNotIn("反馈不可用", self.window.countdown_status_label.text())

    def test_already_connected_with_fresh_feedback_skips_reconnect_and_keeps_settings(self) -> None:
        self.window._temperature_last_sample_monotonic = 99.0
        self.window._temperature_monitor_enabled = True
        self.window._set_countdown_preset(45)
        self.window._adopt_countdown()
        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch("ui.main_window.time.monotonic", return_value=100.0),
            patch.object(self.window, "_launch_one_click_inspection") as launch,
            patch.object(self.window, "_connect_robot") as connect,
        ):
            self.window._start_one_click_inspection("complete")
        launch.assert_called_once_with(self.window._inspection_generation)
        connect.assert_not_called()
        self.assertEqual(self.window._countdown_adopted_seconds, 45)
        self.assertEqual(len(self.window._inspection_phases), 7)

    def test_one_click_status_shows_phase_and_total_remaining_countdowns(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "complete"
        self.window._inspection_phases = COMPLETE_CHECK_PHASES
        session = OneClickInspectionSession(
            Path(self.temporary.name) / "countdown-report",
            run_id="countdown-display",
            phases=COMPLETE_CHECK_PHASES,
            test_mode="complete",
        )
        self.window._inspection_session = session
        session.phase_started(1, captured_ns=session.start_ns)
        self.window._inspection_last_remote_phase_index = 1

        with patch(
            "ui.main_window.time.monotonic_ns",
            return_value=session.start_ns + 23_000_000_000,
        ):
            self.window._refresh_active_countdown_display()

        status = self.window.countdown_status_label.text()
        self.assertIn("1/7", status)
        self.assertIn(COMPLETE_CHECK_PHASES[0].display_name, status)
        self.assertIn("本项剩余", status)
        self.assertIn("总流程计划运动剩余", status)
        self.assertIn(self.window._format_countdown(37), status)
        self.assertIn(self.window._format_countdown(757), status)

        session.phase_finished(captured_ns=session.start_ns + 60_000_000_000)
        session.phase_started(5, captured_ns=session.start_ns + 70_000_000_000)
        self.window._inspection_last_remote_phase_index = 5
        with patch(
            "ui.main_window.time.monotonic_ns",
            return_value=session.start_ns + 93_000_000_000,
        ):
            self.window._refresh_active_countdown_display()
        status = self.window.countdown_status_label.text()
        self.assertIn("5/7", status)
        self.assertIn(self.window._format_countdown(97), status)
        self.assertIn(self.window._format_countdown(517), status)

    def test_launch_builds_process_per_stage_supervisor_without_dynamic_schedule(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "quick"
        self.window._inspection_generation = 3
        self.window._inspection_phases = QUICK_CHECK_PHASES
        self.window._inspection_session = OneClickInspectionSession(
            Path(self.temporary.name) / "report",
            run_id="ui-launch",
            phases=QUICK_CHECK_PHASES,
        )

        captured: dict[str, object] = {}

        def capture_task(_label: str, fn: object, success: object, failed: object) -> None:
            captured.update(fn=fn, success=success, failed=failed)

        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(self.window, "_begin_local_motion_log"),
            patch.object(self.window, "_maintain_temperature_feedback_source"),
            patch.object(self.window._timed_run_awake_guard, "acquire"),
            patch.object(self.window.robot, "ensure_runtime_directory_uploaded"),
            patch.object(self.window.robot, "ensure_temperature_feedback_tap"),
            patch.object(self.window.robot, "start_vendor_motion") as start,
            patch.object(self.window, "_run_task", side_effect=capture_task),
        ):
            self.window._launch_one_click_inspection(3)
            supervisor = self.window._inspection_sequence
            self.assertIsNotNone(supervisor)
            assert supervisor is not None
            supervisor._prepare()
            first = QUICK_CHECK_PHASES[0]
            supervisor._start_stage(first, first.axes, first.axis_mask, supervisor.cancel_event)
            final = QUICK_CHECK_PHASES[-1]
            supervisor._start_stage(final, final.axes, final.axis_mask, supervisor.cancel_event)

        self.assertEqual(start.call_count, 2)
        first_call, final_call = start.call_args_list
        self.assertEqual(first_call.args[1], [1])
        self.assertEqual(first_call.kwargs["joints"], [1])
        self.assertEqual(first_call.kwargs["stage_expected_mask"], 0x0001)
        self.assertNotIn("inspection_schedule", first_call.kwargs)
        self.assertEqual(final_call.args[1], [1, 2, 3, 4])
        self.assertEqual(final_call.kwargs["joints"], [1, 2, 3, 4])
        self.assertEqual(final_call.kwargs["stage_expected_mask"], 0xFFFF)
        self.assertIsNotNone(self.window._inspection_temperature_log)
        assert self.window._inspection_temperature_log is not None
        self.assertEqual(self.window._inspection_temperature_log.log_interval_seconds, 2.0)
        self.assertTrue(self.window._inspection_temperature_log.path.is_file())

    def test_m20s_quick_and_complete_stages_use_the_m20s_profile(self) -> None:
        self.window.parameter_dialog.set_current_model("M20S")
        m20s_values = self.window.parameter_dialog.runtime_values_for_model(
            "M20S"
        )
        m20s_values["kp_foot"] = 27.0
        self.window.parameter_dialog.restore_model("M20S", m20s_values)

        for generation, mode, phases in (
            (31, "quick", QUICK_CHECK_PHASES),
            (32, "complete", COMPLETE_CHECK_PHASES),
        ):
            with self.subTest(mode=mode):
                self.window._inspection_active = True
                self.window._inspection_mode = mode
                self.window._inspection_generation = generation
                self.window._inspection_phases = phases
                self.window._inspection_session = OneClickInspectionSession(
                    Path(self.temporary.name) / f"m20s-{mode}",
                    run_id=f"m20s-{mode}",
                    phases=phases,
                )
                captured: dict[str, object] = {}

                def capture_task(
                    _label: str, fn: object, success: object, failed: object
                ) -> None:
                    captured.update(fn=fn, success=success, failed=failed)

                with (
                    patch.object(
                        type(self.window.robot),
                        "connected",
                        new_callable=PropertyMock,
                        return_value=True,
                    ),
                    patch.object(self.window, "_begin_local_motion_log"),
                    patch.object(self.window._timed_run_awake_guard, "acquire"),
                    patch.object(self.window.robot, "start_vendor_motion") as start,
                    patch.object(self.window, "_run_task", side_effect=capture_task),
                ):
                    self.window._launch_one_click_inspection(generation)
                    supervisor = self.window._inspection_sequence
                    assert supervisor is not None
                    phase = phases[0]
                    supervisor._start_stage(
                        phase, phase.axes, phase.axis_mask, supervisor.cancel_event
                    )

                parameters = start.call_args.kwargs["vendor_parameters"]
                self.assertEqual(parameters["device_model"], "M20S")
                self.assertEqual(parameters["kp_foot"], 27.0)
                self.window._inspection_temperature_log.close("test_cleanup")
                self.window._inspection_session.finalize(
                    stop_reason="manual_stop",
                    stop_confirmed=True,
                    temperature_log_path=(
                        self.window._inspection_temperature_log.path
                    ),
                )
                self.window._inspection_active = False
                self.window._inspection_session = None

    def test_inspection_high_temperature_stops_even_when_general_auto_stop_is_off(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "quick"
        self.window._inspection_phases = QUICK_CHECK_PHASES
        self.window._inspection_session = OneClickInspectionSession(
            Path(self.temporary.name) / "hot",
            run_id="ui-hot",
            phases=QUICK_CHECK_PHASES,
        )
        self.window.temperature_alarm_auto_stop = False
        with (
            patch.object(
                type(self.window.robot),
                "running",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(self.window, "_request_test_stop") as stop,
        ):
            self.window._update_temperature_alarm(
                [66.0] * 32,
                ["左前腿侧摆关节驱动器 66.0°C"],
            )
        stop.assert_called_once_with("high_temperature")
        self.assertTrue(self.window._inspection_high_temperature_recorded)

    def test_high_temperature_still_stops_when_report_event_write_fails(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "quick"
        self.window._inspection_phases = QUICK_CHECK_PHASES
        session = OneClickInspectionSession(
            Path(self.temporary.name) / "hot-io-error",
            run_id="ui-hot-io-error",
            phases=QUICK_CHECK_PHASES,
        )
        self.window._inspection_session = session
        with (
            patch.object(
                type(self.window.robot),
                "running",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(session, "mark_high_temperature", side_effect=OSError("disk full")),
            patch.object(self.window, "_request_test_stop") as stop,
        ):
            self.window._update_temperature_alarm(
                [66.0] * 32,
                ["左前腿侧摆关节驱动器 66.0°C"],
            )
        stop.assert_called_once_with("high_temperature")
        self.assertTrue(self.window._inspection_high_temperature_recorded)

    def test_connection_failure_finishes_failure_report_without_motion_start(self) -> None:
        callbacks: dict[str, object] = {}

        def fake_connect(*args: object, **kwargs: object) -> None:
            del args
            callbacks.update(kwargs)

        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=False,
            ),
            patch.object(self.window, "_connect_robot", side_effect=fake_connect),
            patch.object(self.window, "_show_inspection_report") as show_report,
            patch.object(self.window.robot, "start_vendor_motion") as start_motion,
        ):
            self.window._start_one_click_inspection("quick")
            failure_callback = callbacks["on_failed"]
            failure_callback(RuntimeError("mock connection failed"))  # type: ignore[operator]

        self.assertFalse(self.window._inspection_active)
        self.assertEqual(self.window._inspection_report["result"], "failure")
        self.assertEqual(self.window._inspection_report["stop_reason"], "connection_failed")
        start_motion.assert_not_called()
        show_report.assert_called_once()

    def test_stale_auto_connect_callback_after_manual_stop_never_launches_motion(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "quick"
        self.window._inspection_phases = QUICK_CHECK_PHASES
        self.window._inspection_generation = 12
        self.window._inspection_session = OneClickInspectionSession(
            Path(self.temporary.name) / "warmup-stop",
            run_id="warmup-stop",
            phases=QUICK_CHECK_PHASES,
        )
        with (
            patch.object(
                type(self.window.robot),
                "running",
                new_callable=PropertyMock,
                return_value=False,
            ),
            patch.object(self.window, "_show_inspection_report") as show_report,
            patch.object(self.window, "_launch_one_click_inspection") as launch,
        ):
            self.window._stop_test()
            self.window._inspection_auto_connected(12)

        self.assertFalse(self.window._inspection_active)
        self.assertGreater(self.window._inspection_generation, 12)
        self.assertEqual(self.window._inspection_report["stop_reason"], "manual_stop")
        launch.assert_not_called()
        show_report.assert_called_once()

    def test_manual_stop_during_background_start_cancels_before_remote_motion(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "quick"
        self.window._inspection_phases = QUICK_CHECK_PHASES
        self.window._inspection_generation = 18
        self.window._inspection_session = OneClickInspectionSession(
            Path(self.temporary.name) / "start-race",
            run_id="start-race",
            phases=QUICK_CHECK_PHASES,
        )
        captured: dict[str, object] = {}

        def capture_task(_label: str, fn: object, success: object, failed: object) -> None:
            captured.update(fn=fn, success=success, failed=failed)

        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(
                type(self.window.robot),
                "running",
                new_callable=PropertyMock,
                return_value=False,
            ),
            patch.object(self.window, "_begin_local_motion_log"),
            patch.object(self.window, "_maintain_temperature_feedback_source"),
            patch.object(self.window._timed_run_awake_guard, "acquire"),
            patch.object(self.window.robot, "ensure_runtime_directory_uploaded") as upload,
            patch.object(self.window.robot, "start_vendor_motion") as start_motion,
            patch.object(self.window, "_run_task", side_effect=capture_task),
            patch.object(self.window, "_show_inspection_report") as show_report,
        ):
            self.window._launch_one_click_inspection(18)
            self.assertTrue(self.window._inspection_launch_in_progress)
            self.window._stop_test()
            self.assertTrue(self.window._inspection_active)
            self.assertTrue(self.window._inspection_cancel_event.is_set())
            self.assertIsNotNone(self.window._inspection_session)
            show_report.assert_not_called()

            worker = captured["fn"]
            result = worker()  # type: ignore[operator]
            self.assertEqual(result.stop_reason, "manual_stop")
            success_callback = captured["success"]
            success_callback(result)  # type: ignore[operator]

        upload.assert_not_called()
        start_motion.assert_not_called()
        self.assertFalse(self.window._inspection_active)
        self.assertEqual(self.window._inspection_report["stop_reason"], "manual_stop")
        show_report.assert_called_once()

    def test_poll_stops_process_that_appears_after_launch_cancellation(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "quick"
        self.window._inspection_phases = QUICK_CHECK_PHASES
        self.window._inspection_cancel_event.set()
        self.window._inspection_cancel_reason = "manual_stop"
        self.window._inspection_previous_robot_running = False

        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(
                type(self.window.robot),
                "running",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(self.window.robot, "logs_after", return_value=(0, [])),
            patch.object(self.window.robot, "telemetry_after", return_value=(0, [])),
            patch.object(self.window, "_drain_temperature_worker"),
            patch.object(self.window, "_record_inspection_missing_if_due"),
            patch.object(self.window, "_record_timed_run_missing_if_due"),
            patch.object(self.window, "_request_test_stop") as stop,
        ):
            self.window._poll_state()

        stop.assert_called_once_with("manual_stop")
        self.assertTrue(self.window._inspection_active)

    def test_temperature_log_creation_failure_is_fail_closed_before_motion(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "quick"
        self.window._inspection_phases = QUICK_CHECK_PHASES
        self.window._inspection_generation = 5
        self.window._inspection_session = OneClickInspectionSession(
            Path(self.temporary.name) / "log-start-failure",
            run_id="log-start-failure",
            phases=QUICK_CHECK_PHASES,
        )
        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch("ui.main_window.TemperatureSessionLog.start", side_effect=OSError("disk full")),
            patch.object(self.window, "_begin_local_motion_log") as local_motion_log,
            patch.object(self.window.robot, "start_vendor_motion") as start_motion,
            patch.object(self.window, "_show_inspection_report") as show_report,
        ):
            self.window._launch_one_click_inspection(5)

        self.assertFalse(self.window._inspection_active)
        self.assertEqual(self.window._inspection_report["stop_reason"], "temperature_log_error")
        local_motion_log.assert_not_called()
        start_motion.assert_not_called()
        show_report.assert_called_once()

    def test_remote_exit_before_completion_fails_and_is_not_restarted(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "quick"
        self.window._inspection_phases = QUICK_CHECK_PHASES
        self.window._inspection_previous_robot_running = True
        self.window._inspection_session = OneClickInspectionSession(
            Path(self.temporary.name) / "remote-exit",
            run_id="remote-exit",
            phases=QUICK_CHECK_PHASES,
        )
        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(
                type(self.window.robot),
                "running",
                new_callable=PropertyMock,
                return_value=False,
            ),
            patch.object(
                type(self.window.robot),
                "inspection_complete_seen",
                new_callable=PropertyMock,
                return_value=False,
            ),
            patch.object(
                type(self.window.robot),
                "inspection_violation",
                new_callable=PropertyMock,
                return_value="",
            ),
            patch.object(self.window.robot, "logs_after", return_value=(0, [])),
            patch.object(self.window.robot, "telemetry_after", return_value=(0, [])),
            patch.object(self.window, "_drain_temperature_worker"),
            patch.object(self.window, "_record_inspection_missing_if_due"),
            patch.object(self.window, "_record_timed_run_missing_if_due"),
            patch.object(self.window, "_maintain_temperature_feedback_source"),
            patch.object(self.window, "_show_inspection_report") as show_report,
            patch.object(self.window, "_launch_one_click_inspection") as relaunch,
        ):
            self.window._poll_state()

        self.assertFalse(self.window._inspection_active)
        self.assertEqual(self.window._inspection_report["stop_reason"], "remote_process_exit")
        self.assertEqual(self.window._inspection_report["result"], "failure")
        relaunch.assert_not_called()
        show_report.assert_called_once()

    def test_all_7_phase_markers_finish_once_when_remote_completion_is_verified(self) -> None:
        self.window._inspection_active = True
        self.window._inspection_mode = "complete"
        self.window._inspection_phases = COMPLETE_CHECK_PHASES
        self.window._inspection_previous_robot_running = True
        self.window._inspection_session = OneClickInspectionSession(
            Path(self.temporary.name) / "complete-markers",
            run_id="complete-markers",
            phases=COMPLETE_CHECK_PHASES,
            test_mode="complete",
        )
        lines = [
            (
                f"CD1_INSPECTION_PHASE index={phase.index} count=7 "
                f"mask=0x{phase.axis_mask:04X} elapsed_ns={phase.index}"
            )
            for phase in COMPLETE_CHECK_PHASES
        ]
        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(
                type(self.window.robot),
                "running",
                new_callable=PropertyMock,
                return_value=False,
            ),
            patch.object(
                type(self.window.robot),
                "inspection_complete_seen",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(
                type(self.window.robot),
                "inspection_violation",
                new_callable=PropertyMock,
                return_value="",
            ),
            patch.object(self.window.robot, "logs_after", return_value=(7, lines)),
            patch.object(self.window.robot, "telemetry_after", return_value=(0, [])),
            patch.object(self.window, "_drain_temperature_worker"),
            patch.object(self.window, "_record_inspection_missing_if_due"),
            patch.object(self.window, "_record_timed_run_missing_if_due"),
            patch.object(self.window, "_maintain_temperature_feedback_source"),
            patch.object(self.window, "_show_inspection_report") as show_report,
        ):
            self.window._poll_state()

        self.assertEqual(self.window._inspection_report["stop_reason"], "inspection_complete")
        self.assertEqual(len(self.window._inspection_report["stages"]), 7)
        self.assertEqual(self.window._inspection_last_remote_phase_index, 7)
        show_report.assert_called_once()


class OneClickInspectionReportUiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def test_empty_or_missing_curve_report_is_stable(self) -> None:
        report = {
            "test_name": "一键检测（约15分钟）",
            "result": "failure",
            "stages": [],
            "joint_stats": [],
            "temperature_log_path": "Z:/does-not-exist.txt",
        }
        dialog = OneClickInspectionReportDialog(report)
        self.assertTrue(dialog.isMaximized())
        self.assertEqual(dialog.tabs.count(), 4)
        self.assertEqual(
            [dialog.tabs.tabText(index) for index in range(dialog.tabs.count())],
            ["主页面", "流程结果", "关节温度", "关节角度"],
        )
        self.assertEqual(dialog.stage_table.rowCount(), 0)
        self.assertEqual(dialog.joint_table.rowCount(), 0)
        self.assertEqual(dialog.angle_table.rowCount(), 0)
        self.assertEqual(dialog.save_excel_button.text(), "Excel另存为…")
        dialog.close()

    def test_light_report_surfaces_use_high_contrast_black_text(self) -> None:
        dialog = OneClickInspectionReportDialog(
            {
                "test_name": "定时检测",
                "result": "failure",
                "show_stage_results": False,
                "run_id": "contrast-check",
                "joint_stats": [],
            }
        )
        self.assertEqual(
            dialog.overview_table.item(0, 0).foreground().color().name(),
            "#111111",
        )
        self.assertEqual(
            dialog.overview_table.item(0, 1).foreground().color().name(),
            "#111111",
        )
        self.assertIn("color: #111111", dialog.overview_table.styleSheet())
        self.assertIn("color: #000000", dialog.tabs.styleSheet())
        dialog.close()

    def test_7_stage_rows_and_16_joint_rows_are_rendered(self) -> None:
        stages = [
            {
                **phase.to_dict(),
                "status": ("success", "warning", "failure")[phase.index % 3],
                "actual_seconds": phase.duration_seconds,
                "effective_axes": list(phase.axes),
                "reasons": [],
            }
            for phase in COMPLETE_CHECK_PHASES
        ]
        joints = [
            {
                "leg": leg,
                "joint": joint,
                "display_name": f"L{leg}J{joint}",
                "status": "success",
                "temperature_status": "warning" if (leg, joint) == (1, 1) else "success",
                "angle_status": "failure" if (leg, joint) == (1, 1) else "success",
                "samples": 10,
                "angle_min_deg": 0,
                "angle_max_deg": 2,
                "angle_range_deg": 2,
                "motor_avg_c": 30,
                "motor_max_c": 31,
                "driver_avg_c": 40,
                "driver_max_c": 41,
                "temperature_reasons": ["温度预警示例"] if (leg, joint) == (1, 1) else [],
                "angle_reasons": ["指定运动关节未持续摆动"] if (leg, joint) == (1, 1) else [],
                "reasons": [],
            }
            for leg in range(1, 5)
            for joint in range(1, 5)
        ]
        dialog = OneClickInspectionReportDialog(
            {
                "test_name": "一键检测（约15分钟）",
                "result": "warning",
                "stages": stages,
                "joint_stats": joints,
            }
        )
        self.assertEqual(dialog.stage_table.rowCount(), 7)
        self.assertEqual(dialog.joint_table.rowCount(), 16)
        self.assertEqual(dialog.angle_table.rowCount(), 16)
        self.assertEqual(dialog.stage_table.item(0, 7).text(), "预警")
        self.assertEqual(dialog.stage_table.item(1, 7).text(), "失败")
        self.assertEqual(dialog.stage_table.item(2, 7).text(), "成功")
        self.assertEqual(dialog.stage_table.item(0, 0).background().color().name(), "#fff4ce")
        self.assertEqual(dialog.stage_table.item(0, 0).foreground().color().name(), "#8a5a00")
        self.assertEqual(dialog.stage_table.item(1, 0).background().color().name(), "#fce8e6")
        self.assertEqual(dialog.stage_table.item(2, 0).background().color().name(), "#e6f4ea")
        self.assertEqual(dialog.temperature_table.item(0, 1).text(), "预警")
        self.assertEqual(dialog.temperature_table.item(0, 0).background().color().name(), "#fff4ce")
        self.assertEqual(dialog.angle_table.item(0, 1).text(), "失败")
        self.assertEqual(dialog.angle_table.item(0, 0).background().color().name(), "#fce8e6")
        dialog.close()

    def test_corrupt_temperature_log_rows_are_counted_not_crashed(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "temperature-angle-corrupt.txt"
            path.write_text(
                "# format=CD1_TEMPERATURE_ANGLE_LOG_V1\n"
                "broken\n"
                "2026-08-10T12:00:00.000+08:00\thost\t1\t1\t2.0\t0.0\t30.0\t40.0\t1\n"
                "2026-08-10T12:00:02.000+08:00\thost\tbad\trow\n",
                encoding="utf-8",
            )
            series = load_inspection_series(path)
        self.assertEqual(series.points[(1, 1, "angle")], ((0.0, 2.0),))
        self.assertEqual(series.malformed_rows, 1)

    def test_excel_copy_never_overwrites_source_or_existing_destination(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "report.xlsx"
            destination = root / "copy.xlsx"
            source.write_bytes(b"xlsx-source")
            destination.write_bytes(b"existing")
            with self.assertRaises(ValueError):
                save_excel_copy(source, source)
            with self.assertRaises(FileExistsError):
                save_excel_copy(source, destination)
            self.assertEqual(source.read_bytes(), b"xlsx-source")
            self.assertEqual(destination.read_bytes(), b"existing")


if __name__ == "__main__":
    unittest.main()
