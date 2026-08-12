from __future__ import annotations

import os
import tempfile
import time
import unittest
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QApplication, QMessageBox

from controller.joint_feedback import (
    JointSessionTracker,
    parse_joint_feedback_cdr_payload,
)
from controller.timed_run_stability import TimedRunStabilitySession
from tests.test_joint_feedback import cdr_payload
from ui.main_window import MainWindow

ROOT = Path(__file__).resolve().parents[1]
NANOSECONDS_PER_SECOND = 1_000_000_000


class FakeClock:
    def __init__(self) -> None:
        self.now_ns = 0

    def __call__(self) -> int:
        return self.now_ns

    def at(self, seconds: float) -> int:
        self.now_ns = round(seconds * NANOSECONDS_PER_SECOND)
        return self.now_ns


def historical_sample(angle_deg: float) -> dict[str, dict[str, float]]:
    return {
        f"L{leg}J{joint}": {
            "angle_deg": angle_deg,
            "motor_celsius": 40.0,
            "driver_celsius": 41.0,
        }
        for leg in range(1, 5)
        for joint in range(1, 5)
    }


class StabilityResilienceTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.clock = FakeClock()

    def tearDown(self) -> None:
        self.temporary.cleanup()

    def session(self, planned_seconds: float) -> TimedRunStabilitySession:
        return TimedRunStabilitySession(
            Path(self.temporary.name),
            selected_axes=["L1J1"],
            planned_seconds=planned_seconds,
            run_id=f"resilience-{planned_seconds:g}",
            clock_ns=self.clock,
            wall_clock=lambda: datetime(2026, 8, 8, tzinfo=timezone.utc),
        )

    def test_long_stationary_angle_records_event_but_accepts_later_motion(self) -> None:
        session = self.session(62.0)
        for elapsed in (0.0, 30.0, 60.0):
            session.record_feedback(
                historical_sample(5.0), captured_ns=self.clock.at(elapsed)
            )

        self.assertFalse(session.finalized)
        self.assertTrue(
            any(
                event["event_type"] == "long_time_stationary"
                for event in session.events
            )
        )

        later = session.record_feedback(
            historical_sample(12.0), captured_ns=self.clock.at(61.0)
        )
        self.assertEqual(len(later["valid_axes"]), 16)
        self.assertFalse(session.finalized)

        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at(62.0),
        )
        self.assertEqual(report["result"], "failure")
        self.assertTrue(report["joint_stats"]["L1J1"]["long_time_stationary"])
        self.assertTrue(
            any("长时间不动" in reason for reason in report["reasons"])
        )

    def test_missing_feedback_long_gap_fails_only_at_finalize(self) -> None:
        session = self.session(33.0)
        session.record_feedback(
            historical_sample(0.0), captured_ns=self.clock.at(0.0)
        )
        missing = session.record_feedback_missing(
            "历史回放：被动反馈/温度/角度数据缺失",
            axes=["L1J1"],
            captured_ns=self.clock.at(31.0),
        )
        self.assertIn("被动反馈/温度/角度数据缺失", missing["reason"])
        self.assertFalse(session.finalized)

        resumed = session.record_feedback(
            historical_sample(8.0), captured_ns=self.clock.at(32.0)
        )
        final_sample = session.record_feedback(
            historical_sample(9.0), captured_ns=self.clock.at(33.0)
        )
        self.assertEqual(len(resumed["valid_axes"]), 16)
        self.assertEqual(len(final_sample["valid_axes"]), 16)
        self.assertFalse(session.finalized)

        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at(33.0),
        )
        stats = report["joint_stats"]["L1J1"]
        self.assertEqual(report["result"], "failure")
        self.assertGreaterEqual(stats["completeness"], 0.70)
        self.assertLess(stats["completeness"], 0.80)
        self.assertTrue(stats["long_time_read_failure"])
        self.assertFalse(
            any("记录完整率低于70%" in reason for reason in report["reasons"])
        )
        self.assertTrue(
            any("连续30秒无完整数据" in reason for reason in report["reasons"])
        )


class MainWindowResilienceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        local = Path(self.temporary.name)
        self.window = MainWindow(
            ROOT / "resources" / "swing-leg-20260804.zip",
            local,
            runtime_package_dir=ROOT.parent / "7",
            settings=QSettings(str(local / "settings.ini"), QSettings.IniFormat),
            application_directory=local,
        )
        self.app.processEvents()

    def tearDown(self) -> None:
        self.window._timed_run_active = False
        self.window._timed_run_session = None
        self.window._timed_run_temperature_log = None
        self.window._countdown_adopted_seconds = None
        self.window.close()
        self.temporary.cleanup()

    @staticmethod
    def snapshot():
        raw = parse_joint_feedback_cdr_payload(
            cdr_payload(), "offline-history", 1
        )
        return JointSessionTracker().update(raw)

    def test_feedback_and_temperature_log_write_errors_never_request_stop(self) -> None:
        session = Mock()
        session.finalized = False
        session.effective_selected_axes = {
            f"L{leg}J{joint}"
            for leg in range(1, 5)
            for joint in range(1, 5)
        }
        session.record_feedback.side_effect = OSError("offline report disk error")
        dedicated_log = Mock()
        dedicated_log.record_if_due.side_effect = OSError(
            "offline temperature log error"
        )
        self.window._timed_run_active = True
        self.window._countdown_adopted_seconds = 60
        self.window._timed_run_session = session
        self.window._timed_run_temperature_log = dedicated_log
        self.window._timed_run_feedback_next_due_ns = time.monotonic_ns()

        with patch.object(self.window, "_request_test_stop") as request_stop, patch.object(
            self.window, "_append_local_log"
        ) as local_log:
            self.window._record_timed_run_feedback(self.snapshot())

        request_stop.assert_not_called()
        session.record_feedback.assert_called_once()
        dedicated_log.close.assert_called_once_with("write_error")
        self.assertIsNone(self.window._timed_run_temperature_log)
        self.assertTrue(
            any("统计写入失败" in str(call) for call in local_log.call_args_list)
        )

    def test_periodic_missing_record_error_never_requests_stop(self) -> None:
        session = Mock()
        session.finalized = False
        session.record_feedback_missing.side_effect = OSError(
            "offline missing-record error"
        )
        self.window._timed_run_active = True
        self.window._countdown_adopted_seconds = 60
        self.window._timed_run_session = session
        self.window._timed_run_feedback_next_due_ns = (
            time.monotonic_ns() - NANOSECONDS_PER_SECOND
        )

        with patch.object(self.window, "_request_test_stop") as request_stop, patch.object(
            self.window, "_append_local_log"
        ) as local_log:
            self.window._record_timed_run_missing_if_due()

        request_stop.assert_not_called()
        session.record_feedback_missing.assert_called_once()
        self.assertTrue(
            any("反馈缺失记录失败" in str(call) for call in local_log.call_args_list)
        )

    def test_high_temperature_still_requests_stop_and_manual_stop_is_available(
        self,
    ) -> None:
        self.window._timed_run_active = True
        self.window._countdown_adopted_seconds = 60
        self.window._timed_run_session = None
        self.window._stop_in_progress = False
        self.window.robot._running = True
        try:
            with patch.object(self.window, "_request_test_stop") as request_stop:
                self.window._apply_global_hard_temperature_limit([100.01])
                request_stop.assert_called_once_with(
                    "high_temperature", disconnect_after=True
                )
                request_stop.reset_mock()
                self.window._stop_test()
                request_stop.assert_called_once_with("manual_stop")
        finally:
            self.window.robot._running = False

    def test_ssh_disconnect_is_abnormal_finalization_without_auto_restart(self) -> None:
        session = Mock()
        session.finalized = False
        self.window._last_robot_connected = True
        self.window._timed_run_active = True
        self.window._countdown_adopted_seconds = 60
        self.window._timed_run_session = session

        with patch.object(self.window, "_finish_run_reporting", return_value=None) as finish, patch.object(
            self.window, "_record_timed_run_event"
        ) as record_event, patch.object(
            self.window, "_reset_joint_hard_fuses"
        ), patch.object(
            self.window, "_drain_temperature_worker"
        ), patch.object(
            self.window, "_record_timed_run_missing_if_due"
        ), patch.object(
            self.window, "_maintain_temperature_feedback_source"
        ), patch.object(
            self.window, "_update_controls"
        ), patch.object(
            self.window, "_request_test_stop"
        ) as request_stop, patch.object(
            self.window, "_start_test"
        ) as restart_motion, patch.object(
            self.window, "_run_task"
        ) as run_task, patch.object(
            QMessageBox, "critical", return_value=QMessageBox.Ok
        ):
            self.window._poll_state()

        finish.assert_called_once_with("ssh_disconnect", stop_confirmed=False)
        self.assertEqual(record_event.call_args.args[0], "ssh_disconnect")
        request_stop.assert_not_called()
        restart_motion.assert_not_called()
        run_task.assert_not_called()

    def test_remote_process_exit_is_abnormal_finalization_without_auto_restart(
        self,
    ) -> None:
        session = Mock()
        session.finalized = False
        self.window._last_robot_connected = False
        self.window._timed_run_active = True
        self.window._countdown_adopted_seconds = 60
        self.window._timed_run_previous_robot_running = True
        self.window._timed_run_stop_reason = ""
        self.window._timed_run_session = session
        self.window._stop_in_progress = False

        with patch.object(self.window, "_finish_run_reporting", return_value=None) as finish, patch.object(
            self.window, "_record_timed_run_event"
        ) as record_event, patch.object(
            self.window, "_drain_temperature_worker"
        ), patch.object(
            self.window, "_record_timed_run_missing_if_due"
        ), patch.object(
            self.window, "_maintain_temperature_feedback_source"
        ), patch.object(
            self.window, "_update_controls"
        ), patch.object(
            self.window, "_request_test_stop"
        ) as request_stop, patch.object(
            self.window, "_start_test"
        ) as restart_motion, patch.object(
            self.window, "_run_task"
        ) as run_task:
            self.window._poll_state()

        finish.assert_called_once_with("remote_process_exit", stop_confirmed=True)
        self.assertEqual(record_event.call_args.args[0], "runtime_error")
        request_stop.assert_not_called()
        restart_motion.assert_not_called()
        run_task.assert_not_called()


if __name__ == "__main__":
    unittest.main()
