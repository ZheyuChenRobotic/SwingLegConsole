from __future__ import annotations

import json
import tempfile
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path
from unittest.mock import patch

from controller.timed_run_stability import (
    StabilitySessionError,
    TimedRunStabilitySession,
    canonical_axis,
    load_recoverable_records,
)

SECOND = 1_000_000_000


class FakeClock:
    def __init__(self, initial_ns: int = 1_000_000_000) -> None:
        self.now_ns = initial_ns

    def __call__(self) -> int:
        return self.now_ns

    def at_seconds(self, seconds: float) -> int:
        return 1_000_000_000 + int(seconds * SECOND)


class FakeWallClock:
    def __init__(self) -> None:
        self.now = datetime(2026, 8, 8, 8, 0, tzinfo=timezone.utc)

    def __call__(self) -> datetime:
        value = self.now
        self.now += timedelta(seconds=1)
        return value


def sample(angle: float = 0.0, motor: float = 40.0, driver: float = 42.0) -> dict:
    return {
        "angle_deg": angle,
        "motor_celsius": motor,
        "driver_celsius": driver,
    }


def full_feedback(
    axis: str = "L1J1",
    axis_sample: dict | None = None,
    *,
    background_angle: float = 0.0,
) -> dict[str, dict]:
    result = {
        f"L{leg}J{joint}": sample(background_angle, 40.0, 42.0)
        for leg in range(1, 5)
        for joint in range(1, 5)
    }
    result[axis] = axis_sample or sample(background_angle, 40.0, 42.0)
    return result


class TimedRunStabilitySessionTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.directory = Path(self.temporary.name)
        self.clock = FakeClock()
        self.wall_clock = FakeWallClock()

    def tearDown(self) -> None:
        self.temporary.cleanup()

    def make_session(
        self,
        *,
        selected_axes=("L1J1",),
        hard_fused_axes=(),
        planned_seconds=10.0,
        run_id="test-run",
    ) -> TimedRunStabilitySession:
        return TimedRunStabilitySession(
            self.directory,
            selected_axes=selected_axes,
            hard_fused_axes=hard_fused_axes,
            planned_seconds=planned_seconds,
            run_id=run_id,
            clock_ns=self.clock,
            wall_clock=self.wall_clock,
            temperature_log_path=self.directory / "temperature.jsonl",
            motion_log_path=self.directory / "motion.jsonl",
        )

    def record_axis_series(
        self,
        session: TimedRunStabilitySession,
        seconds: range,
        *,
        axis: str = "L1J1",
        constant: bool = False,
    ) -> None:
        for elapsed in seconds:
            angle = 10.0 if constant else float(elapsed % 5)
            session.record_feedback(
                full_feedback(
                    axis,
                    sample(angle, 40.0 + elapsed / 100, 42.0 + elapsed / 100),
                    background_angle=float(elapsed % 5),
                ),
                captured_ns=self.clock.at_seconds(elapsed),
            )

    def test_timed_success_requires_deadline_stop_confirmation_and_good_data(
        self,
    ) -> None:
        session = self.make_session()
        self.record_axis_series(session, range(11))
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(10),
        )

        self.assertEqual(report["result"], "success")
        self.assertEqual(report["reasons"], [])
        stats = report["joint_stats"]["L1J1"]
        self.assertEqual(stats["sample_count"], 11)
        self.assertEqual(stats["angle_initial_deg"], 0.0)
        self.assertEqual(stats["angle_final_deg"], 0.0)
        self.assertEqual(stats["angle_min_deg"], 0.0)
        self.assertEqual(stats["angle_max_deg"], 4.0)
        self.assertEqual(stats["angle_range_deg"], 4.0)
        self.assertAlmostEqual(stats["motor_temperature_average_c"], 40.05)
        self.assertEqual(stats["motor_temperature_initial_c"], 40.0)
        self.assertEqual(stats["motor_temperature_final_c"], 40.1)
        self.assertEqual(stats["motor_temperature_max_c"], 40.1)
        self.assertEqual(stats["driver_temperature_initial_c"], 42.0)
        self.assertEqual(stats["driver_temperature_final_c"], 42.1)
        self.assertAlmostEqual(stats["driver_temperature_average_c"], 42.05)
        self.assertEqual(stats["driver_temperature_max_c"], 42.1)
        self.assertEqual(stats["assessment"], "normal")
        self.assertEqual(len(report["joint_stats"]), 16)
        self.assertFalse(report["joint_stats"]["L1J2"]["selected_for_motion"])

        required = {
            "run_id",
            "result",
            "reasons",
            "start",
            "end",
            "planned_seconds",
            "actual_seconds",
            "selected_axes",
            "hard_fused_axes",
            "stop_reason",
            "stop_confirmed",
            "joint_stats",
            "events",
            "temperature_log_path",
            "motion_log_path",
            "summary_text_path",
            "json_path",
        }
        self.assertTrue(required.issubset(report))
        self.assertTrue(Path(report["json_path"]).is_file())
        self.assertTrue(Path(report["summary_text_path"]).is_file())
        disk_report = json.loads(Path(report["json_path"]).read_text(encoding="utf-8"))
        self.assertEqual(disk_report["result"], "success")
        self.assertIn(
            "CD1 定时运行稳定性报告",
            Path(report["summary_text_path"]).read_text(encoding="utf-8"),
        )
        summary = Path(report["summary_text_path"]).read_text(encoding="utf-8")
        self.assertIn("一眼结论：\n- 全部成功：本次实际测试的 16 个关节", summary)

    def test_timed_manual_early_stop_and_unconfirmed_stop_fail(self) -> None:
        session = self.make_session(run_id="early")
        self.record_axis_series(session, range(6))
        report = session.finalize(
            stop_reason="manual_stop",
            stop_confirmed=False,
            ended_ns=self.clock.at_seconds(5),
        )
        self.assertEqual(report["result"], "failure")
        self.assertIn("停止未确认", report["reasons"])
        self.assertIn("定时运行提前结束", report["reasons"])

    def test_untimed_manual_stop_can_succeed(self) -> None:
        session = self.make_session(planned_seconds=None, run_id="untimed")
        self.record_axis_series(session, range(11))
        report = session.finalize(
            stop_reason="manual_stop",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(10),
        )
        self.assertEqual(report["result"], "success")

    def test_hard_fused_selected_axis_has_priority_over_missing_data(self) -> None:
        session = self.make_session(
            selected_axes=("L1J1", "L1J2"),
            hard_fused_axes=("L1J2",),
            run_id="fused",
        )
        self.record_axis_series(session, range(11), axis="L1J1")
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(10),
        )
        self.assertEqual(report["result"], "success")
        self.assertEqual(len(report["joint_stats"]), 16)
        self.assertEqual(report["hard_fused_axes"], ["L1J2"])
        records = load_recoverable_records(session.incremental_jsonl_path)
        self.assertTrue(
            any("L1J2" in record.get("samples", {}) for record in records)
        )

    def test_missing_data_is_only_a_final_failure_and_session_keeps_accepting_input(
        self,
    ) -> None:
        session = self.make_session(planned_seconds=40, run_id="read-failure")
        session.record_feedback(
            full_feedback("L1J1", sample(1)), captured_ns=self.clock.at_seconds(0)
        )
        missing = session.record_feedback_missing(
            "historical replay gap", captured_ns=self.clock.at_seconds(31)
        )
        self.assertEqual(missing["record_type"], "feedback_missing")
        self.assertFalse(session.finalized)
        # A later sample is still accepted: feedback problems never interrupt.
        session.record_feedback(
            full_feedback("L1J1", sample(2)), captured_ns=self.clock.at_seconds(32)
        )
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(40),
        )
        self.assertEqual(report["result"], "failure")
        stats = report["joint_stats"]["L1J1"]
        self.assertTrue(stats["long_time_read_failure"])
        self.assertGreater(stats["longest_read_interval_seconds"], 10)
        self.assertTrue(
            any(
                event["event_type"] == "long_read_failure" for event in report["events"]
            )
        )

    def test_sixty_second_low_angle_range_is_final_failure_only(self) -> None:
        session = self.make_session(planned_seconds=61, run_id="stationary")
        self.record_axis_series(session, range(62), constant=True)
        self.assertFalse(session.finalized)
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(61),
        )
        self.assertEqual(report["result"], "failure")
        stats = report["joint_stats"]["L1J1"]
        self.assertTrue(stats["long_time_stationary"])
        self.assertEqual(stats["assessment"], "failed")
        self.assertTrue(any("长时间不动" in reason for reason in stats["reasons"]))

    def test_unselected_static_joints_are_recorded_but_never_fail_stationary(self) -> None:
        session = self.make_session(planned_seconds=61, run_id="unselected-static")
        for elapsed in range(62):
            session.record_feedback(
                full_feedback(
                    "L1J1",
                    sample(float(elapsed % 2)),
                    background_angle=5.0,
                ),
                captured_ns=self.clock.at_seconds(elapsed),
            )
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(61),
        )
        self.assertEqual(report["result"], "success")
        self.assertFalse(report["joint_stats"]["L1J2"]["selected_for_motion"])
        self.assertFalse(report["joint_stats"]["L1J2"]["long_time_stationary"])
        self.assertEqual(report["joint_stats"]["L1J2"]["angle_range_deg"], 0.0)

    def test_motor_or_driver_temperature_at_zero_for_thirty_seconds_fails(
        self,
    ) -> None:
        cases = (
            ("motor", "motor_zero_temperature_failure", "电机温度连续30秒为0°C"),
            ("driver", "driver_zero_temperature_failure", "驱动器温度连续30秒为0°C"),
        )
        for sensor, failure_field, reason_text in cases:
            with self.subTest(sensor=sensor):
                session = self.make_session(
                    planned_seconds=30,
                    run_id=f"zero-temperature-{sensor}",
                )
                for elapsed in range(31):
                    motor = 0.0 if sensor == "motor" else 40.0
                    driver = 0.0 if sensor == "driver" else 42.0
                    session.record_feedback(
                        full_feedback(
                            "L1J1",
                            sample(float(elapsed % 2), motor, driver),
                            background_angle=float(elapsed % 2),
                        ),
                        captured_ns=self.clock.at_seconds(elapsed),
                    )
                report = session.finalize(
                    stop_reason="timer_expired",
                    stop_confirmed=True,
                    ended_ns=self.clock.at_seconds(30),
                )

                stats = report["joint_stats"]["L1J1"]
                self.assertEqual(stats["completeness"], 1.0)
                self.assertTrue(stats[failure_field])
                self.assertEqual(stats["assessment"], "failed")
                self.assertIn(reason_text, stats["reasons"])
                self.assertEqual(report["result"], "failure")
                zero_events = [
                    event
                    for event in report["events"]
                    if event["event_type"] == "zero_temperature"
                ]
                self.assertEqual(len(zero_events), 1)
                self.assertEqual(zero_events[0]["severity"], "error")
                summary = Path(report["summary_text_path"]).read_text(
                    encoding="utf-8"
                )
                self.assertIn(reason_text, summary)

    def test_zero_temperature_shorter_than_thirty_seconds_can_recover(self) -> None:
        session = self.make_session(
            planned_seconds=30,
            run_id="zero-temperature-recovered",
        )
        for elapsed in range(30):
            session.record_feedback(
                full_feedback(
                    "L1J1",
                    sample(float(elapsed % 2), 0.0, 42.0),
                    background_angle=float(elapsed % 2),
                ),
                captured_ns=self.clock.at_seconds(elapsed),
            )
        session.record_feedback(
            full_feedback("L1J1", sample(0.0, 40.0, 42.0)),
            captured_ns=self.clock.at_seconds(30),
        )
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(30),
        )

        stats = report["joint_stats"]["L1J1"]
        self.assertFalse(stats["motor_zero_temperature_failure"])
        self.assertEqual(stats["assessment"], "normal")
        self.assertEqual(report["result"], "success")

    def test_returning_sample_at_exactly_thirty_seconds_preserves_read_failure(
        self,
    ) -> None:
        session = self.make_session(planned_seconds=30, run_id="exact-thirty")
        session.record_feedback(
            full_feedback("L1J1", sample(0)), captured_ns=self.clock.at_seconds(0)
        )
        session.record_feedback(
            full_feedback("L1J1", sample(1)), captured_ns=self.clock.at_seconds(30)
        )
        self.assertFalse(session.finalized)
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(30),
        )
        stats = report["joint_stats"]["L1J1"]
        self.assertTrue(stats["long_time_read_failure"])
        self.assertEqual(stats["longest_read_interval_seconds"], 30.0)
        self.assertEqual(report["result"], "failure")

    def test_all_16_axes_without_data_fail_at_finalize(self) -> None:
        session = self.make_session(run_id="never-data")
        for elapsed in range(11):
            session.record_feedback_missing(
                "offline replay has no sample",
                captured_ns=self.clock.at_seconds(elapsed),
            )
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(10),
        )
        self.assertEqual(report["result"], "failure")
        selected = report["joint_stats"]["L1J1"]
        self.assertEqual(selected["assessment"], "failed")
        self.assertTrue(any("从未获得" in reason for reason in selected["reasons"]))
        self.assertEqual(len(report["joint_stats"]), 16)
        self.assertTrue(
            all(stat["assessment"] == "failed" for stat in report["joint_stats"].values())
        )

    def test_longest_gap_is_informational_when_completeness_is_normal(
        self,
    ) -> None:
        session = self.make_session(planned_seconds=100, run_id="warning")
        # 98 valid + 2 missing opportunities, no gap above three seconds.
        for elapsed in range(100):
            if elapsed in (20, 21):
                session.record_feedback_missing(
                    "replay missing", captured_ns=self.clock.at_seconds(elapsed)
                )
            else:
                session.record_feedback(
                    full_feedback(
                        "L1J1",
                        sample(elapsed % 5),
                        background_angle=float(elapsed % 5),
                    ),
                    captured_ns=self.clock.at_seconds(elapsed),
                )
        session.record_feedback(
            full_feedback("L1J1", sample(0)), captured_ns=self.clock.at_seconds(100)
        )
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(100),
        )
        stats = report["joint_stats"]["L1J1"]
        self.assertEqual(report["result"], "success")
        self.assertEqual(stats["assessment"], "normal")
        self.assertGreaterEqual(stats["completeness"], 0.95)
        self.assertEqual(stats["longest_read_interval_seconds"], 3.0)

    def test_gap_above_ten_seconds_does_not_change_complete_data_verdict(
        self,
    ) -> None:
        session = self.make_session(planned_seconds=11, run_id="gap-report-only")
        session.record_feedback(
            full_feedback("L1J1", sample(0)), captured_ns=self.clock.at_seconds(0)
        )
        session.record_feedback(
            full_feedback("L1J1", sample(1)), captured_ns=self.clock.at_seconds(11)
        )
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(11),
        )

        stats = report["joint_stats"]["L1J1"]
        self.assertEqual(stats["completeness"], 1.0)
        self.assertEqual(stats["longest_read_interval_seconds"], 11.0)
        self.assertEqual(stats["assessment"], "normal")
        self.assertEqual(stats["reasons"], [])
        self.assertEqual(report["result"], "success")

    def test_completeness_thresholds_are_80_normal_and_70_warning(self) -> None:
        cases = (
            (80, "normal", "success"),
            (79, "warning", "success"),
            (70, "warning", "success"),
            (69, "failed", "failure"),
        )
        for valid_count, expected_assessment, expected_result in cases:
            with self.subTest(valid_count=valid_count):
                session = self.make_session(
                    planned_seconds=99,
                    run_id=f"completeness-{valid_count}",
                )
                missing_count = 100 - valid_count
                missing_positions = {
                    (index * 100) // missing_count
                    for index in range(missing_count)
                }
                for elapsed in range(100):
                    if elapsed in missing_positions:
                        session.record_feedback_missing(
                            "distributed offline replay gap",
                            captured_ns=self.clock.at_seconds(elapsed),
                        )
                    else:
                        session.record_feedback(
                            full_feedback(
                                "L1J1",
                                sample(elapsed % 7),
                                background_angle=float(elapsed % 7),
                            ),
                            captured_ns=self.clock.at_seconds(elapsed),
                        )

                report = session.finalize(
                    stop_reason="timer_expired",
                    stop_confirmed=True,
                    ended_ns=self.clock.at_seconds(99),
                )
                stats = report["joint_stats"]["L1J1"]
                self.assertEqual(stats["sample_count"], valid_count)
                self.assertEqual(stats["expected_records"], 100)
                self.assertAlmostEqual(stats["completeness"], valid_count / 100)
                self.assertLessEqual(stats["longest_read_interval_seconds"], 2.0)
                self.assertEqual(stats["assessment"], expected_assessment)
                self.assertEqual(report["result"], expected_result)
                has_low_completeness_reason = any(
                    "记录完整率低于70%" in reason
                    for reason in report["reasons"]
                )
                self.assertEqual(has_low_completeness_reason, valid_count < 70)

    def test_error_event_fails_only_at_finalize(self) -> None:
        session = self.make_session(run_id="event-error")
        self.record_axis_series(session, range(11))
        event = session.record_event(
            "ssh_disconnected",
            message="历史回放：SSH断联",
            captured_ns=self.clock.at_seconds(5),
        )
        self.assertEqual(event["severity"], "error")
        self.assertFalse(session.finalized)
        report = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(10),
        )
        self.assertEqual(report["result"], "failure")
        self.assertTrue(any("SSH断联" in reason for reason in report["reasons"]))

    def test_txt_headline_names_joint_and_measured_failure_values(self) -> None:
        session = self.make_session(
            selected_axes=("L1J2",),
            planned_seconds=10,
            run_id="headline-failure",
        )
        session.record_feedback(
            full_feedback("L1J2", sample(1.0, 111.2, 45.0), background_angle=1.0),
            captured_ns=self.clock.at_seconds(0),
        )
        session.record_feedback_missing(
            "offline gap", captured_ns=self.clock.at_seconds(1)
        )
        session.record_feedback_missing(
            "offline gap", captured_ns=self.clock.at_seconds(2)
        )
        session.record_event(
            "high_temperature",
            severity="error",
            message="左前腿 髋关节 电机最高温度111.2°C，超过100°C硬上限",
            data={
                "axis": "L1J2",
                "sensor": "电机",
                "maximum_celsius": 111.2,
                "hard_limit_celsius": 100.0,
            },
            captured_ns=self.clock.at_seconds(2),
        )
        report = session.finalize(
            stop_reason="high_temperature",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(2),
        )
        summary = Path(report["summary_text_path"]).read_text(encoding="utf-8")
        conclusion = summary.split("运行编号：", 1)[0]
        self.assertIn(
            "左前腿 髋关节 电机温度超过阈值：最高 111.2°C，阈值 100.0°C",
            conclusion,
        )
        self.assertIn(
            "左前腿 髋关节完整率低：完整率 33.33%，低于 70% 失败阈值",
            conclusion,
        )
        self.assertIn("右前腿", summary)

    def test_recoverable_jsonl_ignores_only_truncated_last_record(self) -> None:
        session = self.make_session(run_id="recovery")
        session.record_feedback(
            full_feedback("L1J1", sample(1)), captured_ns=self.clock.at_seconds(0)
        )
        report = session.finalize(
            stop_reason="manual_stop",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(1),
        )
        path = Path(report["incremental_jsonl_path"])
        with path.open("a", encoding="utf-8") as writer:
            writer.write('{"record_type":"partial"')
        records = load_recoverable_records(path)
        self.assertEqual(records[0]["record_type"], "session_start")
        self.assertEqual(records[-1]["record_type"], "session_end")

    def test_finalize_is_idempotent_and_post_finalize_records_are_rejected(
        self,
    ) -> None:
        session = self.make_session(run_id="finalize-idempotent")
        self.record_axis_series(session, range(11))
        first = session.finalize(
            stop_reason="timer_expired",
            stop_confirmed=True,
            ended_ns=self.clock.at_seconds(10),
        )
        second = session.finalize(
            stop_reason="other",
            stop_confirmed=False,
            ended_ns=self.clock.at_seconds(20),
        )
        self.assertEqual(first, second)
        self.assertTrue(session.report_materialized)
        records = load_recoverable_records(session.incremental_jsonl_path)
        self.assertEqual(
            sum(record.get("record_type") == "session_end" for record in records),
            1,
        )
        with self.assertRaises(StabilitySessionError):
            session.record_feedback_missing("late")

    def test_json_materialization_failure_retries_without_touching_jsonl(self) -> None:
        session = self.make_session(planned_seconds=None, run_id="retry-json")
        self.record_axis_series(session, range(2))
        original_write_atomic = session._write_atomic
        attempted_paths: list[Path] = []
        json_failures = 0

        def fail_first_json(path: Path, content: str) -> None:
            nonlocal json_failures
            attempted_paths.append(path)
            if path == session.json_path and json_failures == 0:
                json_failures += 1
                raise OSError("injected JSON write failure")
            original_write_atomic(path, content)

        with patch.object(session, "_write_atomic", side_effect=fail_first_json):
            with self.assertRaisesRegex(OSError, "injected JSON"):
                session.finalize(
                    stop_reason="manual_stop",
                    stop_confirmed=True,
                    ended_ns=self.clock.at_seconds(1),
                )
            self.assertTrue(session.finalized)
            self.assertFalse(session.report_materialized)
            with self.assertRaises(StabilitySessionError):
                session.record_feedback_missing("must remain frozen")

            report = session.finalize(
                stop_reason="runtime_error",
                stop_confirmed=False,
                ended_ns=self.clock.at_seconds(50),
            )

        self.assertEqual(report["stop_reason"], "manual_stop")
        self.assertTrue(report["stop_confirmed"])
        self.assertEqual(report["actual_seconds"], 1.0)
        self.assertTrue(session.report_materialized)
        self.assertEqual(
            attempted_paths,
            [session.json_path, session.json_path, session.summary_text_path],
        )
        records = load_recoverable_records(session.incremental_jsonl_path)
        self.assertEqual(
            sum(record.get("record_type") == "session_end" for record in records),
            1,
        )
        self.assertEqual(
            json.loads(session.json_path.read_text(encoding="utf-8")), report
        )

    def test_txt_materialization_failure_retries_only_missing_txt(self) -> None:
        session = self.make_session(planned_seconds=None, run_id="retry-txt")
        self.record_axis_series(session, range(2))
        original_write_atomic = session._write_atomic
        attempted_paths: list[Path] = []
        txt_failures = 0

        def fail_first_txt(path: Path, content: str) -> None:
            nonlocal txt_failures
            attempted_paths.append(path)
            if path == session.summary_text_path and txt_failures == 0:
                txt_failures += 1
                raise OSError("injected TXT write failure")
            original_write_atomic(path, content)

        with patch.object(session, "_write_atomic", side_effect=fail_first_txt):
            with self.assertRaisesRegex(OSError, "injected TXT"):
                session.finalize(
                    stop_reason="manual_stop",
                    stop_confirmed=True,
                    ended_ns=self.clock.at_seconds(1),
                )
            self.assertTrue(session.json_path.is_file())
            self.assertFalse(session.summary_text_path.is_file())
            self.assertTrue(session.finalized)
            self.assertFalse(session.report_materialized)

            report = session.finalize(
                stop_reason="other",
                stop_confirmed=False,
                ended_ns=self.clock.at_seconds(99),
            )

        self.assertTrue(session.report_materialized)
        self.assertEqual(
            attempted_paths,
            [session.json_path, session.summary_text_path, session.summary_text_path],
        )
        self.assertEqual(report["stop_reason"], "manual_stop")
        self.assertEqual(report["actual_seconds"], 1.0)
        self.assertTrue(session.summary_text_path.is_file())
        records = load_recoverable_records(session.incremental_jsonl_path)
        self.assertEqual(
            sum(record.get("record_type") == "session_end" for record in records),
            1,
        )

    def test_axis_validation(self) -> None:
        self.assertEqual(canonical_axis((4, 3)), "L4J3")
        self.assertEqual(canonical_axis(" l2j4 "), "L2J4")
        for value in ("L0J1", "L1J5", "bad", (1, 2, 3)):
            with self.subTest(value=value), self.assertRaises(ValueError):
                canonical_axis(value)  # type: ignore[arg-type]


class OfflineBoundaryTests(unittest.TestCase):
    def test_backend_modules_have_no_network_or_robot_dependencies(self) -> None:
        # This protects the delegated hard limit: the focused suite must remain
        # local-only and must not acquire IP/SSH/control paths by import.
        from controller import precision_timer, timed_run_power, timed_run_stability

        for module in (precision_timer, timed_run_power, timed_run_stability):
            source = Path(module.__file__).read_text(encoding="utf-8")
            self.assertNotIn("paramiko", source.lower())
            self.assertNotIn("socket.", source.lower())
            self.assertNotIn("controller.robot", source.lower())


if __name__ == "__main__":
    unittest.main()
