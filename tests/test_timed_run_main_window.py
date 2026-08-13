from __future__ import annotations

import json
import os
import tempfile
import time
import unittest
import zipfile
from pathlib import Path
from unittest.mock import Mock, PropertyMock, call, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QApplication, QMessageBox

from controller.joint_feedback import (
    JointSessionTracker,
    parse_joint_feedback_cdr_payload,
)
from tests.test_joint_feedback import cdr_payload
from ui.main_window import MainWindow
from ui.one_click_inspection_report_dialog import OneClickInspectionReportDialog

ROOT = Path(__file__).resolve().parents[1]


class TimedRunMainWindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.temp_dir = tempfile.TemporaryDirectory()
        root = Path(self.temp_dir.name)
        self.window = MainWindow(
            ROOT / "resources" / "swing-leg-20260804.zip",
            root,
            runtime_package_dir=ROOT.parent / "7",
            settings=QSettings(str(root / "settings.ini"), QSettings.IniFormat),
            application_directory=root,
        )
        self.app.processEvents()

    def tearDown(self) -> None:
        if self.window._timed_run_active:
            self.window._finish_run_reporting("manual_stop", stop_confirmed=True)
        self.window.close()
        self.temp_dir.cleanup()

    def test_final_feedback_grid_has_exactly_thirty_half_open_slots(self) -> None:
        session = Mock()
        session.start_ns = 100_000_000_000
        session.planned_seconds = 30.0
        session.finalized = False
        self.window._timed_run_feedback_next_due_ns = session.start_ns

        self.window._flush_timed_run_feedback_slots(
            session,
            ended_ns=session.start_ns + 30_056_000_000,
        )

        self.assertEqual(session.record_feedback_missing.call_count, 30)
        self.assertEqual(
            [item.kwargs["captured_ns"] for item in session.record_feedback_missing.call_args_list],
            [session.start_ns + index * 1_000_000_000 for index in range(30)],
        )
        self.assertEqual(
            self.window._timed_run_feedback_next_due_ns,
            session.start_ns + 30_000_000_000,
        )

    def test_ctrl_c_wait_cannot_add_a_thirty_first_feedback_slot(self) -> None:
        self.window.robot._host_label = "offline-history"
        self.assertTrue(
            self.window._begin_run_reporting(
                planned_seconds=30,
                selected_axes=[(1, 1)],
                hard_fused_axes=(),
                parameters={},
            )
        )
        session = self.window._timed_run_session
        assert session is not None
        sample = {
            "L1J1": {
                "angle_deg": 1.0,
                "motor_celsius": 30.0,
                "driver_celsius": 40.0,
            }
        }
        for index in range(30):
            session.record_feedback(
                sample,
                captured_ns=session.start_ns + index * 1_000_000_000,
            )
        self.window._timed_run_feedback_next_due_ns = (
            session.start_ns + 30_000_000_000
        )
        self.window._timed_run_stop_requested_ns = (
            session.start_ns + 30_000_000_000
        )
        raw = parse_joint_feedback_cdr_payload(cdr_payload(), "offline-history", 31)
        snapshot = JointSessionTracker().update(raw)

        with patch(
            "ui.main_window.time.monotonic_ns",
            return_value=session.start_ns + 30_200_000_000,
        ):
            self.window._record_timed_run_feedback(snapshot)
        with patch(
            "ui.main_window.time.monotonic_ns",
            return_value=session.start_ns + 31_200_000_000,
        ):
            self.window._record_timed_run_missing_if_due()

        self.assertEqual(session._joints["L1J1"].opportunities, 30)
        self.assertEqual(session._joints["L1J1"].sample_count, 30)

    def test_prewarmed_first_frame_fills_t0_without_startup_grace(self) -> None:
        self.window.robot._host_label = "offline-history"
        self.assertTrue(
            self.window._begin_run_reporting(
                planned_seconds=5,
                selected_axes=[(1, 1)],
                hard_fused_axes=(),
                parameters={},
            )
        )
        session = self.window._timed_run_session
        assert session is not None
        raw = parse_joint_feedback_cdr_payload(cdr_payload(), "offline-history", 1)
        snapshot = JointSessionTracker().update(raw)

        with patch(
            "ui.main_window.time.monotonic_ns",
            return_value=session.start_ns + 200_000_000,
        ):
            self.window._record_timed_run_feedback(snapshot)

        self.assertEqual(session._joints["L1J1"].opportunities, 1)
        self.assertEqual(session._joints["L1J1"].sample_count, 1)
        self.assertEqual(
            self.window._timed_run_feedback_next_due_ns,
            session.start_ns + 1_000_000_000,
        )

    def test_manual_editor_requires_explicit_adoption(self) -> None:
        self.assertIsNone(self.window._countdown_adopted_seconds)
        self.assertIn("当前配置：不限时", self.window.countdown_status_label.text())
        self.assertEqual(self.window.countdown_preset_buttons, [])
        self.window.countdown_hour_spin.setValue(2)
        self.assertEqual(self.window._countdown_editor_seconds(), 2 * 3600)
        self.assertIsNone(self.window._countdown_adopted_seconds)
        self.assertIn("当前测试仍使用 不限时", self.window.countdown_status_label.text())

        self.window.countdown_adopt_button.click()
        self.assertEqual(self.window._countdown_adopted_seconds, 2 * 3600)
        self.assertIn("已采用", self.window.countdown_status_label.text())
        self.assertIn("后续每次启动", self.window.countdown_status_label.text())

    def test_edit_after_adoption_keeps_active_duration_until_reapplied(self) -> None:
        self.window._set_countdown_preset(3600)
        self.window._adopt_countdown()
        self.window.countdown_second_spin.setValue(1)
        self.assertEqual(self.window._countdown_adopted_seconds, 3600)
        self.assertEqual(self.window.countdown_adopt_button.text(), "采用修改")
        self.assertIn("当前测试仍使用 01时00分00秒", self.window.countdown_status_label.text())

        self.window.countdown_hour_spin.setValue(99)
        self.window.countdown_minute_spin.setValue(59)
        self.window.countdown_second_spin.setValue(59)
        self.assertEqual(
            self.window._countdown_editor_seconds(), 99 * 3600 + 59 * 60 + 59
        )

    def test_zero_countdown_explicitly_adopts_unlimited_operation(self) -> None:
        self.window._set_countdown_preset(30)
        self.window._adopt_countdown()
        self.assertEqual(self.window._countdown_adopted_seconds, 30)
        self.window.countdown_second_spin.setValue(0)
        with patch.object(QMessageBox, "warning") as warning:
            self.window._adopt_countdown()
        warning.assert_not_called()
        self.assertIsNone(self.window._countdown_adopted_seconds)
        self.assertEqual(self.window.countdown_adopt_button.text(), "已采用")
        self.assertIn("不限时运行", self.window.countdown_status_label.text())

    def test_adopted_duration_is_reused_after_multiple_run_finishes(self) -> None:
        self.window._set_countdown_preset(30)
        self.window._adopt_countdown()

        reports = []
        for run_number in range(2):
            self.assertEqual(self.window._countdown_adopted_seconds, 30)
            self.assertTrue(
                self.window._begin_run_reporting(
                    planned_seconds=self.window._countdown_adopted_seconds,
                    selected_axes=[],
                    hard_fused_axes=(),
                    parameters={"offline_run_number": run_number + 1},
                )
            )
            reports.append(
                self.window._finish_run_reporting(
                    "manual_stop", stop_confirmed=True
                )
            )
            self.assertEqual(self.window._countdown_adopted_seconds, 30)
            self.assertEqual(self.window.countdown_adopt_button.text(), "已采用")
            self.assertIn(
                "下次仍使用 00时00分30秒",
                self.window.countdown_status_label.text(),
            )

        self.assertEqual(
            [report["planned_seconds"] for report in reports],
            [30.0, 30.0],
        )

    def test_each_start_click_reuses_the_same_adopted_duration(self) -> None:
        self.window._set_countdown_preset(30)
        self.window._adopt_countdown()
        planned_values: list[int | None] = []

        def begin_reporting(**kwargs: object) -> bool:
            planned_values.append(kwargs.get("planned_seconds"))  # type: ignore[arg-type]
            return True

        def finish_start_task(
            _message: str,
            _worker: object,
            on_success: object,
            _on_error: object,
        ) -> None:
            on_success(None)  # type: ignore[operator]

        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(self.window, "_motion_block_reason", return_value=""),
            patch.object(self.window, "_selected_legs", return_value=[1]),
            patch.object(self.window, "_selected_joints", return_value=[1]),
            patch.object(
                self.window, "_requested_joint_axes", return_value={(1, 1)}
            ),
            patch.object(self.window, "_parameters", return_value={}),
            patch.object(self.window, "_begin_local_motion_log"),
            patch.object(self.window, "_append_local_log"),
            patch.object(self.window, "_begin_run_reporting", side_effect=begin_reporting),
            patch.object(self.window, "_maintain_temperature_feedback_source") as maintain,
            patch.object(self.window, "_update_controls"),
            patch.object(self.window, "_run_task", side_effect=finish_start_task),
            patch("ui.main_window.log_runtime_event"),
        ):
            self.window._start_test()
            self.window._start_test()

        self.assertEqual(planned_values, [30, 30])
        self.assertEqual(self.window._countdown_adopted_seconds, 30)
        self.assertEqual(
            maintain.call_args_list,
            [
                call("process"),
                call("process"),
                call("process"),
                call("process"),
            ],
        )

    def test_vendor_start_failure_returns_same_b_to_rtps(self) -> None:
        def fail_start_task(
            _message: str,
            _worker: object,
            _on_success: object,
            on_error: object,
        ) -> None:
            on_error(RuntimeError("offline vendor start failure"))  # type: ignore[operator]

        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(self.window, "_motion_block_reason", return_value=""),
            patch.object(self.window, "_selected_legs", return_value=[1]),
            patch.object(self.window, "_selected_joints", return_value=[1]),
            patch.object(
                self.window, "_requested_joint_axes", return_value={(1, 1)}
            ),
            patch.object(self.window, "_parameters", return_value={}),
            patch.object(self.window, "_begin_local_motion_log"),
            patch.object(self.window, "_append_local_log"),
            patch.object(self.window, "_maintain_temperature_feedback_source") as maintain,
            patch.object(self.window, "_show_error") as show_error,
            patch.object(self.window, "_update_controls"),
            patch.object(self.window, "_run_task", side_effect=fail_start_task),
            patch("ui.main_window.log_runtime_event"),
        ):
            self.window._start_test()

        self.assertEqual(
            maintain.call_args_list,
            [call("process"), call("rtps")],
        )
        show_error.assert_called_once()

    def test_synchronous_worker_rejection_releases_process_prewarm(self) -> None:
        with (
            patch.object(
                type(self.window.robot),
                "connected",
                new_callable=PropertyMock,
                return_value=True,
            ),
            patch.object(self.window, "_motion_block_reason", return_value=""),
            patch.object(self.window, "_selected_legs", return_value=[1]),
            patch.object(self.window, "_selected_joints", return_value=[1]),
            patch.object(
                self.window, "_requested_joint_axes", return_value={(1, 1)}
            ),
            patch.object(self.window, "_parameters", return_value={}),
            patch.object(self.window, "_begin_local_motion_log"),
            patch.object(self.window, "_append_local_log"),
            patch.object(self.window, "_maintain_temperature_feedback_source") as maintain,
            patch.object(self.window, "_show_error") as show_error,
            patch.object(self.window, "_update_controls"),
            patch.object(
                self.window,
                "_run_task",
                side_effect=RuntimeError("offline thread-pool rejection"),
            ),
            patch("ui.main_window.log_runtime_event"),
        ):
            self.window._start_test()

        self.assertEqual(
            maintain.call_args_list,
            [call("process"), call("rtps")],
        )
        show_error.assert_called_once()

    def test_unlimited_manual_stop_with_historical_feedback_generates_success_report(
        self,
    ) -> None:
        self.window.robot._host_label = "offline-history"
        self.assertTrue(
            self.window._begin_run_reporting(
                planned_seconds=None,
                selected_axes=[(1, 1)],
                hard_fused_axes=(),
                parameters={"swing_frequency": 0.1},
            )
        )
        raw = parse_joint_feedback_cdr_payload(cdr_payload(), "offline-history", 1)
        snapshot = JointSessionTracker().update(raw)
        self.window._record_timed_run_feedback(snapshot)
        self.window._timed_run_stop_requested_ns = time.monotonic_ns()
        report = self.window._finish_run_reporting("manual_stop", stop_confirmed=True)

        self.assertIsNotNone(report)
        assert report is not None
        self.assertEqual(report["result"], "success")
        self.assertEqual(len(report["joint_stats"]), 1)
        self.assertEqual(report["joint_stats"][0]["leg"], 1)
        self.assertEqual(report["joint_stats"][0]["joint"], 1)
        self.assertTrue(report["joint_stats"][0]["selected_for_motion"])
        summary_path = Path(report["summary_text_path"])
        summary = summary_path.read_text(encoding="utf-8")
        self.assertIn("左前腿 侧摆关节", summary)
        self.assertIn("电机平均/最高", summary)
        self.assertIn("swing_frequency=0.1", summary)
        excel_path = Path(str(report["excel_path"]))
        self.assertTrue(excel_path.is_file())
        with zipfile.ZipFile(excel_path) as archive:
            workbook_xml = archive.read("xl/workbook.xml").decode("utf-8")
            names = set(archive.namelist())
            workbook_text = "".join(
                archive.read(name).decode("utf-8")
                for name in names
                if name == "xl/sharedStrings.xml"
                or name.startswith("xl/worksheets/sheet")
            )
        self.assertEqual(workbook_xml.count("<sheet "), 3)
        self.assertIn("主页面", workbook_xml)
        self.assertNotIn("流程结果", workbook_xml)
        self.assertIn("关节温度", workbook_xml)
        self.assertIn("关节角度", workbook_xml)
        self.assertNotIn("流程：成功", workbook_text)
        detail = OneClickInspectionReportDialog(report)
        self.assertTrue(detail.isMaximized())
        self.assertEqual(detail.tabs.count(), 3)
        self.assertEqual(
            [detail.tabs.tabText(index) for index in range(detail.tabs.count())],
            ["主页面", "关节温度", "关节角度"],
        )
        self.assertEqual(detail.joint_table.rowCount(), 1)
        self.assertEqual(detail.save_excel_button.text(), "Excel另存为…")
        self.assertTrue(detail.save_excel_button.isEnabled())
        self.assertFalse(hasattr(detail, "save_summary_button"))
        detail.close()

    def test_all_16_feedback_axes_are_copied_but_only_selected_axes_move(
        self,
    ) -> None:
        self.window.robot._host_label = "offline-history"
        self.assertTrue(
            self.window._begin_run_reporting(
                planned_seconds=None,
                selected_axes=[(1, 1), (1, 2), (2, 3), (4, 4)],
                hard_fused_axes=((4, 4),),
                parameters={"swing_frequency": 0.1},
            )
        )
        raw = parse_joint_feedback_cdr_payload(cdr_payload(), "offline-history", 1)
        snapshot = JointSessionTracker().update(raw)
        self.window._record_timed_run_feedback(snapshot)
        self.window._timed_run_stop_requested_ns = time.monotonic_ns()
        report = self.window._finish_run_reporting("manual_stop", stop_confirmed=True)

        self.assertIsNotNone(report)
        assert report is not None
        self.assertEqual(
            {
                (item["leg"], item["joint"])
                for item in report["joint_stats"]
                if item["selected_for_motion"]
            },
            {(1, 1), (1, 2), (2, 3)},
        )
        raw_report = json.loads(Path(report["json_path"]).read_text(encoding="utf-8"))
        self.assertEqual(len(raw_report["joint_stats"]), 16)
        records = [
            json.loads(line)
            for line in Path(report["incremental_jsonl_path"])
            .read_text(encoding="utf-8")
            .splitlines()
            if line.strip()
        ]
        feedback = next(record for record in records if record["record_type"] == "feedback")
        self.assertEqual(len(feedback["samples"]), 16)
        temperature_rows = [
            line.split("\t")
            for line in Path(report["temperature_log_path"])
            .read_text(encoding="utf-8")
            .splitlines()
            if line[:4].isdigit()
        ]
        self.assertEqual(len(temperature_rows), 16)
        self.assertEqual(
            {(int(row[2]), int(row[3])) for row in temperature_rows},
            {(leg, joint) for leg in range(1, 5) for joint in range(1, 5)},
        )

    def test_global_100_degree_hard_limit_covers_every_active_run_mode(
        self,
    ) -> None:
        self.window.robot._running = True
        self.window.temperature_alarm_auto_stop = False
        try:
            modes = ((False, None), (True, None), (True, 60))
            for timed_active, adopted_seconds in modes:
                with self.subTest(
                    timed_active=timed_active,
                    adopted_seconds=adopted_seconds,
                ), patch.object(self.window, "_request_test_stop") as request_stop:
                    self.window._timed_run_active = timed_active
                    self.window._countdown_adopted_seconds = adopted_seconds
                    self.window._apply_global_hard_temperature_limit([])
                    self.window._apply_global_hard_temperature_limit(
                        [float("nan"), 99.9, 100.0]
                    )
                    request_stop.assert_not_called()
                    self.window._apply_global_hard_temperature_limit([100.01])
                    request_stop.assert_called_once_with(
                        "high_temperature", disconnect_after=True
                    )
        finally:
            self.window.robot._running = False
            self.window._timed_run_active = False
            self.window._countdown_adopted_seconds = None

    def test_event_log_failure_cannot_block_high_temperature_stop(self) -> None:
        class BrokenSession:
            finalized = False

            def record_event(self, *args: object, **kwargs: object) -> None:
                raise OSError("offline injected disk failure")

        self.window._timed_run_active = True
        self.window._countdown_adopted_seconds = 60
        self.window._timed_run_session = BrokenSession()  # type: ignore[assignment]
        self.window.robot._running = True
        try:
            with patch.object(self.window, "_request_test_stop") as request_stop:
                self.window._apply_global_hard_temperature_limit([100.01])
            request_stop.assert_called_once_with(
                "high_temperature", disconnect_after=True
            )
        finally:
            self.window._timed_run_active = False
            self.window._countdown_adopted_seconds = None
            self.window._timed_run_session = None
            self.window.robot._running = False

    def test_warning_temperature_fails_report_even_when_auto_stop_is_disabled(
        self,
    ) -> None:
        self.window.temperature_warning_celsius = 65.0
        self.window.temperature_alarm_auto_stop = False
        self.assertTrue(
            self.window._begin_run_reporting(
                planned_seconds=None,
                selected_axes=[],
                hard_fused_axes=(),
                parameters={},
            )
        )

        with patch.object(self.window, "_request_test_stop") as request_stop:
            for _ in range(2):
                self.window._update_temperature_alarm(
                    [66.0],
                    ["左前腿 髋关节 电机 66.0°C"],
                    hottest_observation=((1, 2), "电机", 66.0),
                )
        request_stop.assert_not_called()

        report = self.window._finish_run_reporting(
            "manual_stop", stop_confirmed=True
        )
        self.assertIsNotNone(report)
        assert report is not None
        self.assertEqual(report["result"], "failure")
        high_temperature_events = [
            event
            for event in report["events"]
            if event["event"] == "high_temperature"
        ]
        self.assertEqual(len(high_temperature_events), 1)
        self.assertEqual(high_temperature_events[0]["level"], "error")
        self.assertIn("65°C", high_temperature_events[0]["message"])

    def test_competing_stop_sources_use_one_ctrl_c_and_keep_highest_priority(
        self,
    ) -> None:
        self.assertTrue(
            self.window._begin_run_reporting(
                planned_seconds=None,
                selected_axes=[],
                hard_fused_axes=(),
                parameters={},
            )
        )
        with patch.object(self.window, "_run_task") as run_task:
            self.window._request_test_stop("manual_stop")
            self.window._request_test_stop("high_temperature", disconnect_after=True)

        run_task.assert_called_once()
        self.assertEqual(self.window._timed_run_stop_reason, "high_temperature")
        stop_complete = run_task.call_args.args[2]
        with patch.object(self.window, "_show_timed_run_report") as report_dialog:
            stop_complete("VENDOR_CTRL_C_ACKNOWLEDGED")
        report_dialog.assert_called_once()
        self.assertFalse(self.window._timed_run_active)
        self.assertEqual(
            self.window._timed_run_report["stop_reason"], "high_temperature"
        )

    def test_deadline_cannot_relabel_an_already_requested_manual_stop(self) -> None:
        self.window._timed_run_active = True
        self.window._stop_in_progress = True
        self.window._timed_run_stop_reason = "manual_stop"
        try:
            self.window._timed_run_deadline_reached(object())  # type: ignore[arg-type]
            self.assertEqual(self.window._timed_run_stop_reason, "manual_stop")
        finally:
            self.window._stop_in_progress = False
            self.window._timed_run_active = False

    def test_hard_fuse_reason_cannot_be_overwritten_by_later_disconnect(self) -> None:
        self.assertEqual(self.window._promote_stop_reason("hard_fuse"), "hard_fuse")
        self.assertEqual(
            self.window._promote_stop_reason("ssh_disconnect"), "hard_fuse"
        )
        self.assertEqual(
            self.window._promote_stop_reason("remote_process_exit"), "hard_fuse"
        )

    def test_local_ctrl_c_scheduling_failure_clears_stop_state(self) -> None:
        self.assertTrue(
            self.window._begin_run_reporting(
                planned_seconds=None,
                selected_axes=[],
                hard_fused_axes=(),
                parameters={},
            )
        )
        with (
            patch.object(
                self.window.thread_pool,
                "start",
                side_effect=RuntimeError("offline worker scheduling failure"),
            ),
            patch.object(self.window, "_show_error") as show_error,
            patch.object(self.window, "_show_timed_run_report") as report_dialog,
        ):
            self.window._request_test_stop("manual_stop")

        self.assertFalse(self.window._stop_in_progress)
        self.assertFalse(self.window._timed_run_active)
        self.assertEqual(self.window.busy_count, 0)
        self.assertFalse(self.window._timed_run_report["stop_confirmed"])
        show_error.assert_called_once()
        report_dialog.assert_called_once()

    def test_report_materialization_is_retried_once_before_session_is_released(
        self,
    ) -> None:
        self.assertTrue(
            self.window._begin_run_reporting(
                planned_seconds=None,
                selected_axes=[],
                hard_fused_axes=(),
                parameters={},
            )
        )
        session = self.window._timed_run_session
        assert session is not None
        original_write = session._write_atomic
        attempts = 0

        def fail_first_write(path: Path, content: str) -> None:
            nonlocal attempts
            attempts += 1
            if attempts == 1:
                raise OSError("offline transient rename contention")
            original_write(path, content)

        with patch.object(session, "_write_atomic", side_effect=fail_first_write):
            report = self.window._finish_run_reporting(
                "manual_stop", stop_confirmed=True
            )

        self.assertIsNotNone(report)
        self.assertTrue(session.report_materialized)
        self.assertGreaterEqual(attempts, 3)


if __name__ == "__main__":
    unittest.main()
