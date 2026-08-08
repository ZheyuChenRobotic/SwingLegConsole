from __future__ import annotations

import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QApplication, QMessageBox

from controller.joint_feedback import (
    JointSessionTracker,
    parse_joint_feedback_cdr_payload,
)
from tests.test_joint_feedback import cdr_payload
from ui.main_window import MainWindow
from ui.timed_run_report_dialog import TimedRunDetailedReportDialog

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

    def test_presets_only_fill_editor_and_adopt_is_explicit(self) -> None:
        self.assertIsNone(self.window._countdown_adopted_seconds)
        self.window.countdown_preset_buttons[2].click()
        self.assertEqual(self.window._countdown_editor_seconds(), 2 * 3600)
        self.assertIsNone(self.window._countdown_adopted_seconds)

        self.window.countdown_adopt_button.click()
        self.assertEqual(self.window._countdown_adopted_seconds, 2 * 3600)
        self.assertIn("已采用", self.window.countdown_status_label.text())

    def test_edit_after_adoption_cancels_and_maximum_is_99_59_59(self) -> None:
        self.window._set_countdown_preset(3600)
        self.window._adopt_countdown()
        self.window.countdown_second_spin.setValue(1)
        self.assertIsNone(self.window._countdown_adopted_seconds)
        self.assertIn("未采用", self.window.countdown_status_label.text())

        self.window.countdown_hour_spin.setValue(99)
        self.window.countdown_minute_spin.setValue(59)
        self.window.countdown_second_spin.setValue(59)
        self.assertEqual(
            self.window._countdown_editor_seconds(), 99 * 3600 + 59 * 60 + 59
        )

    def test_zero_countdown_is_rejected_without_becoming_adopted(self) -> None:
        with patch.object(QMessageBox, "warning", return_value=QMessageBox.Ok):
            self.window._adopt_countdown()
        self.assertIsNone(self.window._countdown_adopted_seconds)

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
        self.assertEqual(len(report["joint_stats"]), 16)
        summary_path = Path(report["summary_text_path"])
        summary = summary_path.read_text(encoding="utf-8")
        self.assertIn("左前腿 侧摆关节", summary)
        self.assertIn("电机平均/最高", summary)
        self.assertIn("swing_frequency=0.1", summary)
        detail = TimedRunDetailedReportDialog(report)
        self.assertIn("swing_frequency=0.1", detail.parameters_label.text())
        self.assertIn("左前腿 侧摆关节", detail.basic_table.item(6, 1).text())
        detail.close()

    def test_timed_110_degree_hard_limit_requests_safe_stop_and_disconnect(
        self,
    ) -> None:
        self.window._timed_run_active = True
        self.window._countdown_adopted_seconds = 60
        with patch.object(self.window, "_request_test_stop") as request_stop:
            self.window._apply_timed_hard_temperature_limit([109.9, 110.0])
            request_stop.assert_not_called()
            self.window._apply_timed_hard_temperature_limit([110.01])
        request_stop.assert_called_once_with("high_temperature", disconnect_after=True)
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
        try:
            with patch.object(self.window, "_request_test_stop") as request_stop:
                self.window._apply_timed_hard_temperature_limit([110.01])
            request_stop.assert_called_once_with(
                "high_temperature", disconnect_after=True
            )
        finally:
            self.window._timed_run_active = False
            self.window._countdown_adopted_seconds = None
            self.window._timed_run_session = None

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
        with patch("ui.main_window.TimedRunReportDialog") as report_dialog:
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
            patch("ui.main_window.TimedRunReportDialog") as report_dialog,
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
