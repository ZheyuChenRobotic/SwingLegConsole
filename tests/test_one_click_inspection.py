from __future__ import annotations

import json
import re
import tempfile
import threading
import unittest
import zipfile
from pathlib import Path
from unittest.mock import Mock, patch

from controller.quick_check import (
    ALL_AXES,
    COMPLETE_CHECK_PHASES,
    QUICK_CHECK_PHASES,
    OneClickInspectionSession,
    build_complete_check_phases,
    build_quick_check_phases,
    encode_runtime_schedule,
)
from controller.robot import (
    REMOTE_RUNTIME_DIR,
    SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
    RobotConnection,
    RobotError,
    RuntimeServiceTopology,
    normalise_inspection_schedule,
)


SECOND = 1_000_000_000


def feedback(angle: float, *, motor: float = 32.0, driver: float = 41.0):
    return {
        axis: {
            "angle_deg": angle,
            "motor_celsius": motor,
            "driver_celsius": driver,
        }
        for axis in ALL_AXES
    }


class InspectionPlanTests(unittest.TestCase):
    def test_quick_plan_is_exactly_21_stages_and_300_seconds(self) -> None:
        phases = build_quick_check_phases()
        self.assertEqual(len(phases), 21)
        self.assertEqual(sum(item.duration_seconds for item in phases), 300)
        self.assertEqual([item.duration_seconds for item in phases[:16]], [10] * 16)
        self.assertEqual([item.duration_seconds for item in phases[16:20]], [20] * 4)
        self.assertEqual(phases[-1].duration_seconds, 60)
        self.assertEqual(phases[0].axes, ("L1J1",))
        self.assertEqual(phases[15].axes, ("L4J4",))
        self.assertEqual(phases[-1].axes, ALL_AXES)

    def test_complete_plan_matches_optimized_7_stages_and_780_seconds(self) -> None:
        phases = build_complete_check_phases()
        self.assertEqual(len(phases), 7)
        self.assertEqual(sum(item.duration_seconds for item in phases), 780)
        self.assertEqual(
            [item.duration_seconds for item in phases],
            [60, 60, 60, 60, 120, 120, 300],
        )
        self.assertEqual([len(item.axes) for item in phases], [4, 4, 4, 4, 8, 12, 16])
        self.assertEqual(phases[0].display_name, "四腿侧摆关节联动")
        self.assertEqual(phases[4].display_name, "四腿侧摆与髋关节联动")
        self.assertEqual(phases[-1].display_name, "四腿16关节联动")
        self.assertEqual(phases[-1].duration_seconds, 300)

    def test_runtime_schedule_round_trips_through_robot_validator(self) -> None:
        for phases, expected_seconds in (
            (QUICK_CHECK_PHASES, 300),
            (COMPLETE_CHECK_PHASES, 780),
        ):
            encoded = encode_runtime_schedule(phases)
            normalized, masks, seconds = normalise_inspection_schedule(encoded)
            self.assertEqual(normalized, encoded)
            self.assertEqual(masks, tuple(item.axis_mask for item in phases))
            self.assertEqual(seconds, expected_seconds)

    def test_invalid_runtime_schedules_fail_before_transport(self) -> None:
        for invalid in ("0000:10", "0001:0", "nope", "0001:10,"):
            with self.subTest(invalid=invalid), self.assertRaises(RobotError):
                normalise_inspection_schedule(invalid)

    def test_runtime7_one_process_command_contains_gate_and_full_schedule(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        transport = Mock()
        transport.is_active.return_value = True
        transport.open_session.return_value = channel
        client = Mock()
        client.get_transport.return_value = transport
        robot._client = client  # type: ignore[assignment]
        robot._deployed_dir = REMOTE_RUNTIME_DIR  # type: ignore[attr-defined]
        robot.inspect_runtime_service_topology = Mock(  # type: ignore[method-assign]
            return_value=RuntimeServiceTopology(
                mode=SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
                motion_master_load_state="not-found",
                motion_master_active_state="inactive",
                robot_server_load_state="not-found",
                robot_server_active_state="inactive",
            )
        )

        class ImmediateInspectionThread:
            def __init__(self, *args: object, **kwargs: object) -> None:
                del args, kwargs

            def start(self) -> None:
                robot._vendor_test_started_seen = True  # type: ignore[attr-defined]
                robot._vendor_startup_event.set()  # type: ignore[attr-defined]
                robot._inspection_phase_index = 1  # type: ignore[attr-defined]
                robot._inspection_frame_event.set()  # type: ignore[attr-defined]

        schedule = encode_runtime_schedule(QUICK_CHECK_PHASES)
        with patch("controller.robot.threading.Thread", ImmediateInspectionThread):
            robot.start_vendor_motion(
                REMOTE_RUNTIME_DIR,
                [1, 2, 3, 4],
                "",
                vendor_parameters={"mxx5_runtime_dir": REMOTE_RUNTIME_DIR},
                joints=[1, 2, 3, 4],
                inspection_schedule=schedule,
            )
        command = channel.exec_command.call_args.args[0]
        self.assertIn("CD1_INSPECTION_SCHEDULE=", command)
        self.assertIn("inspection.started", command)
        self.assertIn("后测试开始", command)
        self.assertIn("测试开始", command)
        self.assertIn("CD1_INSPECTION_READY count=21 total_seconds=300", command)
        self.assertIn("enable_leg4_foot 1", command)
        robot._running = False  # type: ignore[attr-defined]

    def test_runtime_reader_rejects_gaps_and_accepts_exact_completion(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._inspection_expected_masks = (0x0001, 0x0002)  # type: ignore[attr-defined]
        robot._running = True  # type: ignore[attr-defined]
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"CD1_INSPECTION_PHASE index=1 count=2 mask=0x0001 elapsed_ns=0\n"
            b"CD1_INSPECTION_FRAME verified=1 inactive_passive=1\n"
            b"CD1_INSPECTION_PHASE index=2 count=2 mask=0x0002 elapsed_ns=10000000000\n"
            b"CD1_INSPECTION_COMPLETE count=2 elapsed_ns=20000000000\n"
        )
        channel.recv_stderr_ready.return_value = False
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 0
        robot._run_channel = channel  # type: ignore[assignment]
        robot._read_vendor_output(channel)  # type: ignore[attr-defined]
        self.assertEqual(robot.inspection_phase_index, 2)
        self.assertTrue(robot.inspection_complete_seen)
        self.assertEqual(robot.inspection_violation, "")

        rejected = RobotConnection(Path("unused-known-hosts"))
        rejected._inspection_expected_masks = (0x0001, 0x0002)  # type: ignore[attr-defined]
        rejected._running = True  # type: ignore[attr-defined]
        bad_channel = Mock()
        bad_channel.recv_ready.side_effect = [True, False]
        bad_channel.recv.return_value = (
            b"CD1_INSPECTION_PHASE index=2 count=2 mask=0x0002 elapsed_ns=0\n"
        )
        bad_channel.recv_stderr_ready.return_value = False
        bad_channel.exit_status_ready.return_value = True
        bad_channel.recv_exit_status.return_value = 0
        rejected._run_channel = bad_channel  # type: ignore[assignment]
        rejected._read_vendor_output(bad_channel)  # type: ignore[attr-defined]
        self.assertIn("顺序不连续", rejected.inspection_violation)
        bad_channel.sendall.assert_called_with(b"\x03")


class InspectionSessionTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.output = Path(self.temporary.name)

    def test_complete_quick_run_is_green_and_keeps_internal_txt(self) -> None:
        start = 10 * SECOND
        session = OneClickInspectionSession(
            self.output,
            start_ns=start,
            run_id="quick-success",
            phases=QUICK_CHECK_PHASES,
            test_mode="quick",
        )
        cursor = start
        for phase in QUICK_CHECK_PHASES:
            session.phase_started(phase.index, captured_ns=cursor)
            session.record_feedback(feedback(0.0), captured_ns=cursor)
            session.record_feedback(feedback(2.0), captured_ns=cursor + SECOND)
            cursor += phase.duration_seconds * SECOND
        temperature_path = self.output / "temperature.txt"
        rows = ["# format=CD1_TEMPERATURE_ANGLE_LOG_V1"]
        for second in (0, 2):
            for leg in range(1, 5):
                for joint in range(1, 5):
                    rows.append(
                        f"2026-08-10T12:00:{second:02d}.000+08:00\thost\t{leg}\t{joint}\t"
                        f"{second + leg + joint:.1f}\t0.0\t32.0\t41.0\t1"
                    )
        temperature_path.write_text("\n".join(rows) + "\n", encoding="utf-8")
        report = session.finalize(
            stop_reason="quick_check_complete",
            stop_confirmed=True,
            ended_ns=cursor,
            temperature_log_path=temperature_path,
        )
        self.assertEqual(report["result"], "success")
        self.assertEqual(len(report["stages"]), 21)
        self.assertEqual(len(report["joint_stats"]), 16)
        self.assertTrue(all(stage["status"] == "success" for stage in report["stages"]))
        for key in ("excel_path", "json_path", "jsonl_path", "summary_text_path"):
            self.assertTrue(Path(str(report[key])).is_file(), key)
        self.assertEqual(Path(str(report["summary_text_path"])), session.summary_text_path)
        self.assertIn(
            "CD1 快速检测（约5分钟）总报告",
            session.summary_text_path.read_text(encoding="utf-8"),
        )
        saved = json.loads(Path(str(report["json_path"])).read_text(encoding="utf-8"))
        self.assertEqual(saved["test_name"], "快速检测（约5分钟）")
        jsonl_rows = [
            json.loads(line)
            for line in Path(str(report["jsonl_path"])).read_text(encoding="utf-8").splitlines()
        ]
        jsonl_types = {str(row.get("type")) for row in jsonl_rows}
        self.assertTrue(
            {"inspection_started", "phase_started", "feedback", "inspection_finished"}
            <= jsonl_types
        )
        with zipfile.ZipFile(str(report["excel_path"])) as archive:
            names = set(archive.namelist())
            workbook_xml = archive.read("xl/workbook.xml").decode("utf-8")
            main_xml = archive.read("xl/worksheets/sheet1.xml").decode("utf-8")
            stage_xml = archive.read("xl/worksheets/sheet2.xml").decode("utf-8")
            temperature_xml = archive.read("xl/worksheets/sheet3.xml").decode("utf-8")
            angle_xml = archive.read("xl/worksheets/sheet4.xml").decode("utf-8")
            workbook_text = "".join(
                archive.read(name).decode("utf-8")
                for name in names
                if name == "xl/sharedStrings.xml"
                or name.startswith("xl/worksheets/sheet")
            )
            temperature_drawing = archive.read("xl/drawings/drawing1.xml").decode("utf-8")
            angle_drawing = archive.read("xl/drawings/drawing2.xml").decode("utf-8")
        self.assertIn("主页面", workbook_xml)
        self.assertIn("流程结果", workbook_xml)
        self.assertIn("关节温度", workbook_xml)
        self.assertIn("关节角度", workbook_xml)
        self.assertNotIn("16关节汇总", workbook_xml)
        self.assertEqual(workbook_xml.count("<sheet "), 4)
        self.assertIn("总结果：成功", workbook_text)
        self.assertIn("流程：成功 21", workbook_text)
        self.assertIn("关节温度：成功 16", workbook_text)
        self.assertIn("关节角度：成功 16", workbook_text)
        self.assertTrue(any(name.startswith("xl/charts/chart") for name in names))
        self.assertIn("<pane", main_xml)
        self.assertNotIn("<pane", stage_xml)
        self.assertNotIn("<pane", temperature_xml)
        self.assertNotIn("<pane", angle_xml)
        drawing_from_pattern = r"<xdr:from>.*?<xdr:col>(\d+)</xdr:col>"
        self.assertEqual(
            [int(value) for value in re.findall(drawing_from_pattern, temperature_drawing)],
            [0, 8, 0, 8],
        )
        self.assertEqual(
            [int(value) for value in re.findall(drawing_from_pattern, angle_drawing)],
            [0, 6, 0, 6],
        )
        # The operator report is intentionally concise: even the 16-axis final
        # stage remains a compact one-line summary instead of a very tall row.
        final_stage_row = re.search(
            r'<row(?=[^>]*\sr="22")(?=[^>]*\sht="([0-9.]+)")[^>]*>',
            stage_xml,
        )
        self.assertIsNotNone(final_stage_row)
        assert final_stage_row is not None
        self.assertLessEqual(float(final_stage_row.group(1)), 40.0)

    def test_excel_materialization_failure_can_be_retried_without_reopening_jsonl(self) -> None:
        session = OneClickInspectionSession(
            self.output,
            start_ns=0,
            run_id="excel-retry",
            phases=QUICK_CHECK_PHASES,
        )
        session.phase_started(1, captured_ns=0)
        session.record_feedback(feedback(0.0), captured_ns=0)
        session.record_feedback(feedback(2.0), captured_ns=SECOND)
        with patch(
            "controller.quick_check.generate_inspection_workbook",
            side_effect=OSError("simulated workbook lock"),
        ):
            with self.assertRaises(OSError):
                session.finalize(
                    stop_reason="manual_stop",
                    stop_confirmed=True,
                    ended_ns=2 * SECOND,
                )
        self.assertFalse(session.finalized)
        report = session.finalize(
            stop_reason="manual_stop",
            stop_confirmed=True,
            ended_ns=2 * SECOND,
        )
        self.assertTrue(Path(str(report["excel_path"])).is_file())

    def test_completeness_threshold_boundaries(self) -> None:
        for valid_samples, expected in (
            (81, "success"),
            (80, "warning"),
            (20, "warning"),
            (19, "failure"),
            (0, "failure"),
        ):
            with self.subTest(valid_samples=valid_samples):
                session = OneClickInspectionSession(
                    self.output / str(valid_samples),
                    start_ns=0,
                    run_id=f"completeness-{valid_samples}",
                    phases=QUICK_CHECK_PHASES,
                )
                session.phase_started(1, captured_ns=0)
                for index in range(100):
                    if index < valid_samples:
                        session.record_feedback(feedback(float(index)), captured_ns=index * SECOND)
                    else:
                        session.record_feedback_missing(captured_ns=index * SECOND)
                session.phase_started(2, captured_ns=100 * SECOND)
                first = session._phase_reports[0]  # focused accounting assertion
                self.assertEqual(first["status"], expected)
                self.assertAlmostEqual(first["joint_results"][0]["completeness"], valid_samples / 100)
                session.finalize(
                    stop_reason="manual_stop",
                    stop_confirmed=True,
                    ended_ns=100 * SECOND,
                )

    def test_partial_completeness_is_warning_despite_sufficient_angle(self) -> None:
        session = OneClickInspectionSession(
            self.output,
            start_ns=0,
            run_id="exact-normal-boundaries",
            phases=(QUICK_CHECK_PHASES[0],),
        )
        session.phase_started(1, captured_ns=0)
        valid_seconds = (0, 1, 2, 3, 4, 5, 6, 9)
        for second in range(10):
            if second in valid_seconds:
                session.record_feedback(
                    feedback(0.0 if second == 0 else 1.0),
                    captured_ns=second * SECOND,
                )
            else:
                session.record_feedback_missing(captured_ns=second * SECOND)
        report = session.finalize(
            stop_reason="inspection_complete",
            stop_confirmed=True,
            ended_ns=10 * SECOND,
        )
        joint = report["stages"][0]["joint_results"][0]
        self.assertAlmostEqual(joint["completeness"], 0.80)
        self.assertAlmostEqual(joint["angle_range_deg"], 1.0)
        self.assertGreater(joint["longest_gap_seconds"], 2.0)
        self.assertEqual(joint["status"], "warning")
        self.assertEqual(report["stages"][0]["status"], "warning")
        self.assertEqual(report["result"], "success")

    def test_stationary_failure_does_not_end_session_or_skip_next_stage(self) -> None:
        session = OneClickInspectionSession(
            self.output,
            start_ns=0,
            run_id="ordinary-failure-continues",
            phases=QUICK_CHECK_PHASES[:2],
        )
        session.phase_started(1, captured_ns=0)
        session.record_feedback(feedback(0.0), captured_ns=0)
        session.record_feedback(feedback(0.999), captured_ns=SECOND)
        session.phase_started(2, captured_ns=10 * SECOND)
        self.assertFalse(session.finalized)
        self.assertEqual(session.active_phase_index, 2)
        self.assertEqual(session._phase_reports[0]["status"], "failure")

        second = feedback(0.0)
        second["L1J2"]["angle_deg"] = 2.0
        session.record_feedback(feedback(0.0), captured_ns=10 * SECOND)
        session.record_feedback(second, captured_ns=11 * SECOND)
        report = session.finalize(
            stop_reason="inspection_complete",
            stop_confirmed=True,
            ended_ns=20 * SECOND,
        )
        self.assertEqual(report["stages"][0]["status"], "failure")
        self.assertEqual(report["stages"][1]["status"], "success")
        self.assertEqual(report["result"], "failure")
        first_joint = next(item for item in report["joint_stats"] if item["axis"] == "L1J1")
        self.assertEqual(first_joint["temperature_status"], "success")
        self.assertEqual(first_joint["angle_status"], "failure")

    def test_only_current_stage_axes_receive_movement_verdict(self) -> None:
        session = OneClickInspectionSession(
            self.output,
            start_ns=0,
            run_id="selected-only",
            phases=QUICK_CHECK_PHASES,
        )
        session.phase_started(1, captured_ns=0)
        first = feedback(0.0)
        second = feedback(0.0)
        second["L1J1"]["angle_deg"] = 2.0
        session.record_feedback(first, captured_ns=0)
        session.record_feedback(second, captured_ns=SECOND)
        session.phase_started(2, captured_ns=10 * SECOND)
        stage = session._phase_reports[0]
        self.assertEqual(stage["status"], "success")
        self.assertEqual([item["axis"] for item in stage["joint_results"]], ["L1J1"])
        session.finalize(
            stop_reason="manual_stop",
            stop_confirmed=True,
            ended_ns=10 * SECOND,
        )

    def test_zero_temperature_for_30_seconds_fails_joint_but_does_not_stop_accounting(self) -> None:
        session = OneClickInspectionSession(
            self.output,
            start_ns=0,
            run_id="zero-temperature",
            phases=QUICK_CHECK_PHASES,
        )
        session.phase_started(21, captured_ns=0)
        for second in range(32):
            values = feedback(float(second % 3) * 2.0)
            values["L2J3"]["motor_celsius"] = 0.0
            session.record_feedback(values, captured_ns=second * SECOND)
        self.assertFalse(session.finalized)
        self.assertEqual(session.active_phase_index, 21)
        report = session.finalize(
            stop_reason="quick_check_complete",
            stop_confirmed=True,
            ended_ns=60 * SECOND,
        )
        target = next(item for item in report["joint_stats"] if item["axis"] == "L2J3")
        self.assertEqual(target["status"], "failure")
        self.assertEqual(target["temperature_status"], "failure")
        self.assertTrue(target["motor_zero_temperature_failure"])

    def test_high_temperature_early_stop_marks_failure_and_keeps_7_rows(self) -> None:
        session = OneClickInspectionSession(
            self.output,
            start_ns=0,
            run_id="complete-hot",
            phases=COMPLETE_CHECK_PHASES,
            test_mode="complete",
        )
        session.phase_started(1, captured_ns=0)
        session.record_feedback(feedback(0.0), captured_ns=0)
        session.mark_high_temperature(
            maximum_celsius=66.0,
            configured_limit_celsius=65.0,
            detail="左前腿侧摆关节驱动器达到66.0°C",
            axis="L1J1",
            captured_ns=2 * SECOND,
        )
        report = session.finalize(
            stop_reason="high_temperature",
            stop_confirmed=True,
            ended_ns=3 * SECOND,
        )
        self.assertEqual(report["result"], "failure")
        self.assertEqual(len(report["stages"]), 7)
        self.assertEqual(report["stages"][0]["status"], "failure")
        self.assertTrue(all(item["status"] == "warning" for item in report["stages"][1:]))
        hottest = next(item for item in report["joint_stats"] if item["axis"] == "L1J1")
        self.assertEqual(hottest["temperature_status"], "failure")
        self.assertIn("达到66.0°C", "；".join(hottest["temperature_reasons"]))
        self.assertEqual(Path(str(report["summary_text_path"])), session.summary_text_path)
        self.assertTrue(session.summary_text_path.is_file())
        with zipfile.ZipFile(str(report["excel_path"])) as archive:
            names = set(archive.namelist())
            workbook_text = "".join(
                archive.read(name).decode("utf-8")
                for name in names
                if name == "xl/sharedStrings.xml"
                or name.startswith("xl/worksheets/sheet")
            )
        self.assertIn("异常与预警前置说明", workbook_text)
        self.assertIn("流程：成功 0　预警 6　失败 1", workbook_text)
        self.assertIn("四腿侧摆关节联动", workbook_text)

    def test_hard_fused_active_axis_is_warning_not_false_stationary_failure(self) -> None:
        session = OneClickInspectionSession(
            self.output,
            start_ns=0,
            run_id="hard-fused-axis",
            phases=QUICK_CHECK_PHASES,
            hard_fused_axes=("L1J1",),
        )
        session.phase_started(1, captured_ns=0)
        session.record_feedback(feedback(0.0), captured_ns=0)
        session.phase_started(2, captured_ns=10 * SECOND)
        first = session._phase_reports[0]
        self.assertEqual(first["status"], "warning")
        self.assertEqual(first["effective_axes"], [])
        self.assertNotIn("活动范围", "；".join(first["reasons"]))
        session.finalize(
            stop_reason="manual_stop",
            stop_confirmed=True,
            ended_ns=10 * SECOND,
        )

    def test_concurrent_event_and_feedback_writes_are_serialized(self) -> None:
        session = OneClickInspectionSession(
            self.output,
            start_ns=0,
            run_id="threaded-accounting",
            phases=QUICK_CHECK_PHASES,
        )
        session.phase_started(1, captured_ns=0)
        failures: list[BaseException] = []

        def feedback_writer() -> None:
            try:
                for index in range(50):
                    session.record_feedback(
                        feedback(float(index % 3)),
                        captured_ns=index * 10_000_000,
                    )
            except BaseException as exc:  # pragma: no cover - asserted below
                failures.append(exc)

        def event_writer() -> None:
            try:
                for index in range(50):
                    session.record_event(
                        "mock_event",
                        message=str(index),
                        captured_ns=index * 10_000_000,
                    )
            except BaseException as exc:  # pragma: no cover - asserted below
                failures.append(exc)

        threads = [threading.Thread(target=feedback_writer), threading.Thread(target=event_writer)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=5.0)

        self.assertFalse(any(thread.is_alive() for thread in threads))
        self.assertEqual(failures, [])
        report = session.finalize(
            stop_reason="manual_stop",
            stop_confirmed=True,
            ended_ns=SECOND,
        )
        self.assertEqual(sum(1 for event in report["events"] if event["event_type"] == "mock_event"), 50)


if __name__ == "__main__":
    unittest.main()
