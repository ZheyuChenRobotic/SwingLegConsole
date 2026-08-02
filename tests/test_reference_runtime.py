from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from controller.reference_runtime import (
    AUTO_ZERO_PROGRAM,
    DebugTraceRecorder,
    FatigueCheckpoint,
    FatigueSession,
    ReferenceRuntimeError,
    create_fatigue_plan,
    evaluate_checkpoint,
    inspect_reference_package,
    parse_auto_zero_log,
)


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"


class ReferenceRuntimeTests(unittest.TestCase):
    def test_reference_package_is_immutable_vendor_anchor(self) -> None:
        evidence = inspect_reference_package(ARCHIVE)
        self.assertTrue(evidence.is_expected_vendor_reference)
        self.assertEqual(evidence.scope, "whole_leg_hipx_only")
        self.assertEqual(evidence.defaults["enable_legs_mask"], "0x1")

    def test_auto_zero_log_is_read_only_evidence_not_a_launcher(self) -> None:
        evidence = parse_auto_zero_log(
            "State ENTER: [auto_set_home]\n"
            "State TRANSITION: [auto_set_home] --> [idle]\n"
            "State EXIT: [idle]\n"
        )
        self.assertEqual(evidence.states, ("auto_set_home", "auto_set_home", "idle"))
        self.assertEqual(len(evidence.transitions), 1)
        self.assertTrue(evidence.completed_cleanly)
        failure = parse_auto_zero_log("State ENTER: [auto_set_home]\nTIMEOUT\n")
        self.assertFalse(failure.completed_cleanly)

    def test_fatigue_plan_segments_long_runs_but_keeps_unknown_route_locked(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE,
            legs=[1, 3],
            joints=[1, 2, 3],
            cycle_count=240,
            cycle_seconds=30,
            segment_cycles=20,
            pause_seconds=5,
            maximum_hours=3,
            route_motion_allowed=False,
        )
        self.assertEqual(plan.selection.mode, "multi_leg")
        self.assertEqual(plan.segment_count, 12)
        self.assertFalse(plan.execution_allowed)
        self.assertIn("verified isolated joint route", plan.blocked_reason)
        self.assertFalse(plan.auto_zero_policy.automatic_execution)
        self.assertEqual(plan.auto_zero_policy.program_name, AUTO_ZERO_PROGRAM)

    def test_fatigue_rejects_duration_over_operator_cap(self) -> None:
        with self.assertRaisesRegex(ReferenceRuntimeError, "exceeds maximum_hours"):
            create_fatigue_plan(
                ARCHIVE,
                legs=[1],
                joints=[1],
                cycle_count=500,
                cycle_seconds=60,
                maximum_hours=1,
            )

    def test_checkpoint_is_fail_closed(self) -> None:
        base = dict(
            segment_index=1,
            completed_cycles=20,
            feedback_fresh=True,
            status_ok_count=16,
            temperature_max_celsius=42.0,
            route_still_allowed=True,
            residual_sender_state="none",
        )
        self.assertEqual(evaluate_checkpoint(FatigueCheckpoint(**base)), "")
        self.assertEqual(
            evaluate_checkpoint(FatigueCheckpoint(**{**base, "feedback_fresh": False})),
            "feedback_stale",
        )
        self.assertEqual(
            evaluate_checkpoint(FatigueCheckpoint(**{**base, "residual_sender_state": "writer=12"})),
            "residual_sender_detected",
        )

    def test_session_requires_a_verified_route_and_stops_on_bad_checkpoint(self) -> None:
        blocked = create_fatigue_plan(
            ARCHIVE, legs=[1], joints=[1], cycle_count=2, cycle_seconds=10
        )
        with self.assertRaisesRegex(ReferenceRuntimeError, "route"):
            FatigueSession(blocked).arm()
        plan = create_fatigue_plan(
            ARCHIVE,
            legs=[1],
            joints=[1],
            cycle_count=2,
            cycle_seconds=10,
            segment_cycles=1,
            route_motion_allowed=True,
            route_name="verified_vendor_route",
        )
        session = FatigueSession(plan)
        session.arm()
        self.assertEqual(session.begin_segment(), 1)
        self.assertFalse(
            session.finish_segment(
                1,
                FatigueCheckpoint(1, 1, False, 16, 40.0, True, "none"),
            )
        )
        self.assertEqual(session.state, "blocked")
        self.assertEqual(session.stop_reason, "feedback_stale")

    def test_session_uses_existing_temperature_setting_without_changing_display(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE,
            legs=[1],
            joints=[1],
            cycle_count=1,
            cycle_seconds=10,
            temperature_limit_celsius=60,
            route_motion_allowed=True,
            route_name="verified_vendor_route",
        )
        session = FatigueSession(plan)
        session.arm()
        session.begin_segment()
        self.assertFalse(
            session.finish_segment(
                1,
                FatigueCheckpoint(1, 1, True, 16, 60.1, True, "none"),
            )
        )
        self.assertIn("temperature_limit_exceeded", session.stop_reason)

    def test_debug_trace_redacts_and_stays_on_pc(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = DebugTraceRecorder(Path(folder), "fatigue-test")
            path = recorder.record("plan.created", password="never-save", route="none")
            row = json.loads(path.read_text(encoding="utf-8").strip())
        self.assertEqual(row["fields"]["password"], "[REDACTED]")
        self.assertEqual(row["fields"]["route"], "none")


if __name__ == "__main__":
    unittest.main()
