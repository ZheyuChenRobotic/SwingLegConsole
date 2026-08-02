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
    LimitExplorationSession,
    LimitObservation,
    ReferenceRuntimeError,
    SegmentResult,
    create_limit_probe_plan,
    create_wheel_low_speed_plan,
    create_fatigue_plan,
    evaluate_limit_observation,
    evaluate_checkpoint,
    inspect_reference_package,
    parse_auto_zero_log,
    run_fatigue_session,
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

    def test_live_profile_alone_cannot_unlock_fatigue_or_limit_adapter(self) -> None:
        fatigue = create_fatigue_plan(
            ARCHIVE,
            legs=[1],
            joints=[1],
            cycle_count=1,
            cycle_seconds=10,
            route_motion_allowed=True,
            route_name="factory_ecan_isolator",
        )
        self.assertFalse(fatigue.execution_allowed)
        self.assertIn("has not been live-verified", fatigue.blocked_reason)
        limit = create_limit_probe_plan(
            legs=[1],
            joints=[1],
            approach_speed=0.05,
            maximum_travel=0.5,
            torque_confirm_nm=2.0,
            stall_speed=0.02,
            tracking_error=0.01,
            backoff_distance=0.04,
            feedback_timeout_seconds=0.75,
            route_motion_allowed=True,
            route_name="factory_ecan_isolator",
        )
        self.assertFalse(limit.execution_allowed)
        self.assertIn("has not been live-verified", limit.blocked_reason)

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
            fatigue_route_verified=True,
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
            fatigue_route_verified=True,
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

    def test_runner_uses_adapter_only_and_records_two_clean_segments(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE,
            legs=[1],
            joints=[1],
            cycle_count=3,
            cycle_seconds=10,
            segment_cycles=2,
            route_motion_allowed=True,
            route_name="verified_vendor_route",
            fatigue_route_verified=True,
        )
        starts: list[tuple[int, int]] = []
        stops: list[str] = []

        def await_segment(index: int, count: int) -> SegmentResult:
            return SegmentResult(
                completed_cycles=count,
                checkpoint=FatigueCheckpoint(index, count, True, 16, 40.0, True, "none"),
                cleanup_confirmed=True,
                output_summary="adapter-clean",
            )

        session = run_fatigue_session(
            plan,
            start_segment=lambda index, count: starts.append((index, count)),
            await_segment=await_segment,
            emergency_stop=stops.append,
        )
        self.assertEqual(starts, [(1, 2), (2, 1)])
        self.assertEqual(session.state, "complete")
        self.assertEqual(stops, [])

    def test_runner_stops_when_adapter_cannot_confirm_cleanup(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE,
            legs=[1],
            joints=[1],
            cycle_count=1,
            cycle_seconds=10,
            route_motion_allowed=True,
            route_name="verified_vendor_route",
            fatigue_route_verified=True,
        )
        stopped: list[str] = []
        session = run_fatigue_session(
            plan,
            start_segment=lambda _index, _count: None,
            await_segment=lambda index, count: SegmentResult(
                count,
                FatigueCheckpoint(index, count, True, 16, 40.0, True, "none"),
                False,
            ),
            emergency_stop=stopped.append,
        )
        self.assertEqual(session.state, "aborted")
        self.assertEqual(stopped, ["segment_cleanup_unconfirmed"])

    def test_runner_preserves_an_emergency_stop_failure_in_the_debug_reason(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE,
            legs=[1],
            joints=[1],
            cycle_count=1,
            cycle_seconds=10,
            route_motion_allowed=True,
            route_name="verified_vendor_route",
            fatigue_route_verified=True,
        )

        def stop(_reason: str) -> None:
            raise RuntimeError("transport gone")

        session = run_fatigue_session(
            plan,
            start_segment=lambda _index, _count: None,
            await_segment=lambda index, count: SegmentResult(
                count,
                FatigueCheckpoint(index, count, True, 16, 40.0, True, "none"),
                False,
            ),
            emergency_stop=stop,
        )
        self.assertEqual(session.state, "aborted")
        self.assertIn("emergency_stop_exception=RuntimeError", session.stop_reason)

    def test_limit_probe_uses_contact_evidence_and_never_zeroes(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1],
            joints=[1],
            approach_speed=0.05,
            maximum_travel=0.5,
            torque_confirm_nm=2.0,
            stall_speed=0.02,
            tracking_error=0.01,
            backoff_distance=0.04,
            feedback_timeout_seconds=0.75,
            route_motion_allowed=False,
        )
        self.assertFalse(plan.execution_allowed)
        self.assertEqual(plan.approach_acceleration, 0.02)
        self.assertEqual(plan.settle_seconds, 0.30)
        observation = LimitObservation(1, 1, 0.1, 0.4, 0.01, 2.1, 0.02)
        self.assertEqual(
            evaluate_limit_observation(plan, observation),
            "limit_contact_confirmed_backoff_required",
        )
        self.assertFalse(plan.auto_zero_policy.automatic_limit_zeroing)

    def test_wheel_low_speed_plan_requires_a_verified_route_and_bounds_manual_speed(self) -> None:
        locked = create_wheel_low_speed_plan(
            legs=[1],
            target_speed_rad_s=0.05,
            route_motion_allowed=True,
            route_name="factory_ecan_isolator",
        )
        self.assertFalse(locked.execution_allowed)
        self.assertIn("has not been live-verified", locked.blocked_reason)
        allowed = create_wheel_low_speed_plan(
            legs=[1, 2],
            target_speed_rad_s=0.12,
            route_motion_allowed=True,
            route_name="verified_j4_route",
            wheel_route_verified=True,
        )
        self.assertTrue(allowed.execution_allowed)
        self.assertEqual(allowed.target_speed_rad_s, 0.12)
        with self.assertRaisesRegex(ReferenceRuntimeError, "target_speed_rad_s"):
            create_wheel_low_speed_plan(legs=[1], target_speed_rad_s=0.26)

    def test_limit_exploration_reverses_after_confirmed_resistance_and_continues(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1, 2, 3], approach_speed=0.03,
            maximum_travel=0.50, torque_confirm_nm=2.0, stall_speed=0.02,
            tracking_error=0.01, backoff_distance=0.04, feedback_timeout_seconds=0.75,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True, contact_confirmation_samples=3,
        )
        session = LimitExplorationSession(
            plan,
            start_positions={(1, 1): 0.0, (1, 2): 0.0, (1, 3): 0.0},
            start_torques={(1, 1): 0.0, (1, 2): 0.0, (1, 3): 0.0},
        )
        sample = LimitObservation(1, 1, 0.10, 0.10, 0.01, 2.2, 0.02)
        self.assertEqual(session.observe(sample).kind, "contact_candidate_continue_slowly")
        self.assertEqual(session.observe(sample).kind, "contact_candidate_continue_slowly")
        action = session.observe(sample)
        self.assertEqual(action.kind, "backoff_reverse_continue")
        self.assertEqual(action.reason, "obstacle_resistance")
        self.assertTrue(action.continue_after_backoff)
        resumed = session.confirm_backoff(1, 1, cleared=True)
        self.assertEqual(resumed.kind, "reverse_continue")
        self.assertEqual(resumed.next_direction, -1)

    def test_limit_exploration_uses_hard_stop_only_for_unsafe_conditions(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.04, feedback_timeout_seconds=0.75,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True, emergency_torque_nm=5.0,
        )
        session = LimitExplorationSession(
            plan, start_positions={(1, 1): 0.0}, start_torques={(1, 1): 0.0}
        )
        emergency = session.observe(LimitObservation(1, 1, 0.1, 0.2, 0.01, 5.1, 0.02))
        self.assertEqual(emergency.kind, "emergency_hold")
        self.assertEqual(emergency.reason, "emergency_torque_exceeded")
        session = LimitExplorationSession(
            plan, start_positions={(1, 1): 0.0}, start_torques={(1, 1): 0.0}
        )
        stale = session.observe(LimitObservation(1, 1, 0.8, 0.2, 0.0, 0.0, 0.0))
        self.assertEqual(stale.kind, "emergency_hold")
        self.assertEqual(stale.reason, "feedback_stale")

    def test_limit_exploration_rejects_static_torque_without_a_resistance_rise(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, torque_rise_nm=0.30, stall_speed=0.02,
            tracking_error=0.01, backoff_distance=0.04, feedback_timeout_seconds=0.75,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True,
        )
        session = LimitExplorationSession(
            plan, start_positions={(1, 1): 0.0}, start_torques={(1, 1): 2.1}
        )
        action = session.observe(LimitObservation(1, 1, 0.1, 0.2, 0.01, 2.15, 0.02))
        self.assertEqual(action.kind, "approach_continue")
        self.assertEqual(action.reason, "torque_rise_below_threshold")

    def test_limit_exploration_distinguishes_terminal_travel_from_obstacle(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.04, feedback_timeout_seconds=0.75,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True, contact_confirmation_samples=2,
        )
        session = LimitExplorationSession(
            plan, start_positions={(1, 1): 0.0}, start_torques={(1, 1): 0.0}
        )
        terminal = LimitObservation(1, 1, 0.1, 0.48, 0.01, 2.2, 0.02)
        session.observe(terminal)
        action = session.observe(terminal)
        self.assertEqual(action.kind, "backoff_reverse_continue")
        self.assertEqual(action.reason, "limit_contact")

    def test_limit_exploration_writes_feedback_and_backoff_debug_evidence(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.04, feedback_timeout_seconds=0.75,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True, contact_confirmation_samples=2,
        )
        with tempfile.TemporaryDirectory() as folder:
            trace = DebugTraceRecorder(Path(folder), "limit-trace")
            session = LimitExplorationSession(
                plan, start_positions={(1, 1): 0.0},
                start_torques={(1, 1): 0.0}, trace=trace
            )
            sample = LimitObservation(1, 1, 0.1, 0.1, 0.01, 2.2, 0.02)
            session.observe(sample)
            session.observe(sample)
            session.confirm_backoff(1, 1, cleared=True)
            events = [json.loads(line)["event"] for line in trace.path.read_text(encoding="utf-8").splitlines()]
        self.assertIn("limit.observation", events)
        self.assertIn("limit.action", events)
        self.assertIn("limit.backoff_confirmation", events)

    def test_debug_trace_redacts_and_stays_on_pc(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = DebugTraceRecorder(Path(folder), "fatigue-test")
            path = recorder.record("plan.created", password="never-save", route="none")
            row = json.loads(path.read_text(encoding="utf-8").strip())
        self.assertEqual(row["fields"]["password"], "[REDACTED]")
        self.assertEqual(row["fields"]["route"], "none")


if __name__ == "__main__":
    unittest.main()
