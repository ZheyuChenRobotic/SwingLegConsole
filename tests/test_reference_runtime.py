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
    WheelLowSpeedSession,
    WheelObservation,
    create_limit_probe_plan,
    create_reference_operation_schedule,
    create_reference_segment_contracts,
    create_wheel_low_speed_plan,
    create_fatigue_plan as _create_fatigue_plan,
    evaluate_limit_observation,
    evaluate_checkpoint,
    inspect_reference_package,
    parse_auto_zero_log,
    run_fatigue_session,
)


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"


def create_fatigue_plan(*args, **kwargs):
    """Existing runtime tests use an explicitly acknowledged full-clearance rig."""
    kwargs.setdefault("test_environment_mode", "full_clearance_fixture")
    kwargs.setdefault("test_environment_acknowledged", True)
    return _create_fatigue_plan(*args, **kwargs)


class ReferenceRuntimeTests(unittest.TestCase):
    def test_fixture_is_fail_closed_until_explicitly_selected(self) -> None:
        blocked = _create_fatigue_plan(
            ARCHIVE,
            legs=[1], joints=[1], cycle_count=1, cycle_seconds=10,
            route_motion_allowed=True, route_name="verified",
            fatigue_route_verified=True,
        )
        self.assertFalse(blocked.execution_allowed)
        self.assertEqual(blocked.test_environment.mode, "unconfirmed")
        self.assertIn("fixture policy blocked", blocked.blocked_reason)

        wrong_fixture = _create_fatigue_plan(
            ARCHIVE,
            legs=[1], joints=[1, 4], cycle_count=1, cycle_seconds=10,
            route_motion_allowed=True, route_name="verified",
            fatigue_route_verified=True,
            test_environment_mode="wheel_fixture",
            test_environment_acknowledged=True,
        )
        self.assertFalse(wrong_fixture.execution_allowed)
        self.assertIn("cannot include J1/J2/J3", wrong_fixture.blocked_reason)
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
        self.assertEqual(
            evidence.states,
            ("auto_set_home", "auto_set_home", "idle", "idle"),
        )
        self.assertEqual(len(evidence.transitions), 1)
        self.assertTrue(evidence.completed_cleanly)
        realistic_order = parse_auto_zero_log(
            "State ENTER: [AutoSetHome]\n"
            "State EXIT: [AutoSetHome]\n"
            "State TRANSITION: [AutoSetHome] --> [idle]\n"
            "State ENTER: [idle]\n"
        )
        self.assertEqual(realistic_order.terminal_state, "idle")
        self.assertTrue(realistic_order.terminal_exit_observed)
        self.assertTrue(realistic_order.completed_cleanly)
        failure = parse_auto_zero_log("State ENTER: [auto_set_home]\nTIMEOUT\n")
        self.assertFalse(failure.completed_cleanly)
        truncated = parse_auto_zero_log("State ENTER: [auto_set_home]\n")
        self.assertFalse(truncated.completed_cleanly)
        no_terminal_exit = parse_auto_zero_log(
            "State ENTER: [auto_set_home]\n"
            "State TRANSITION: [auto_set_home] --> [idle]\n"
        )
        self.assertFalse(no_terminal_exit.completed_cleanly)

    def test_multi_axis_schedule_is_sequential_and_keeps_j23_companion_hold_explicit(self) -> None:
        fatigue = create_fatigue_plan(
            ARCHIVE,
            legs=[1, 2], joints=[1, 2, 4], cycle_count=2, cycle_seconds=8,
            route_motion_allowed=True, route_name="verified",
            fatigue_route_verified=True,
        )
        limit = create_limit_probe_plan(
            legs=[1, 2], joints=[1, 2], approach_speed=0.03,
            maximum_travel=0.5, torque_confirm_nm=2.0, stall_speed=0.02,
            tracking_error=0.01, backoff_distance=0.04,
            feedback_timeout_seconds=0.75, route_motion_allowed=True,
            route_name="verified", limit_route_verified=True,
        )
        wheel = create_wheel_low_speed_plan(
            legs=[1, 2], target_speed_rad_s=0.05,
            route_motion_allowed=True, route_name="verified",
            wheel_route_verified=True,
        )
        schedule = create_reference_operation_schedule(fatigue, limit, wheel)
        self.assertEqual(fatigue.operation_count, 5)
        self.assertEqual(fatigue.estimated_motion_seconds, 80.0)
        self.assertEqual(fatigue.estimated_overhead_seconds, 465.0)
        self.assertEqual(fatigue.estimated_seconds, 545.0)
        self.assertEqual(len(schedule), 5)
        j2 = schedule[1]
        self.assertEqual(j2.acceptance_joints, (2,))
        self.assertEqual(j2.command_joints, (2, 3))
        self.assertTrue(j2.hold_coupled_companion)
        self.assertEqual(schedule[-1].kind, "wheel_low_speed_cycle")
        self.assertEqual(schedule[-1].legs, (1, 2))

        contracts = create_reference_segment_contracts(
            fatigue, limit, wheel, segment_index=1, requested_cycles=2
        )
        self.assertEqual(len(contracts), 5)
        j2_environment = contracts[1].environment_dict()
        self.assertEqual(j2_environment["CD1_LEGS_MASK"], "1")
        self.assertEqual(j2_environment["CD1_JOINTS_MASK"], "6")
        self.assertEqual(j2_environment["CD1_TARGET_JOINT"], "2")
        self.assertEqual(
            j2_environment["CD1_HOLD_SELECTED_LEG_COMPANIONS"], "1"
        )
        self.assertEqual(j2_environment["CD1_LIMIT_MAX_HITS"], "4")
        self.assertEqual(j2_environment["CD1_LIMIT_BOUNCE"], "1")
        self.assertEqual(j2_environment["CD1_LIMIT_ARM_DELAY"], "0")
        self.assertEqual(j2_environment["CD1_REFERENCE_RUNTIME"], "1")
        self.assertEqual(j2_environment["CD1_FIXTURE_MODE"], "3")
        self.assertEqual(j2_environment["CD1_FIXTURE_ACKNOWLEDGED"], "1")
        self.assertEqual(j2_environment["CD1_LIMIT_ACCELERATION"], "0.020")
        self.assertEqual(j2_environment["CD1_LIMIT_BACKOFF_DISTANCE"], "0.0400")
        self.assertGreater(float(j2_environment["CD1_LIMIT_RETURN_SECONDS"]), 1.2)
        self.assertIn("LIMIT_BACKOFF_CONFIRMED", contracts[1].required_log_markers)
        self.assertIn(
            "REFERENCE_NORMAL_COMPLETION_SIGNAL",
            contracts[1].required_log_markers,
        )
        self.assertIn("TEST_ENVIRONMENT_ACCEPTED", contracts[1].required_log_markers)
        wheel_environment = contracts[-1].environment_dict()
        self.assertEqual(wheel_environment["CD1_LEGS_MASK"], "3")
        self.assertEqual(wheel_environment["CD1_JOINTS_MASK"], "8")
        self.assertEqual(wheel_environment["CD1_WHEEL_SPEED"], "0.050")
        self.assertEqual(wheel_environment["CD1_WHEEL_CONTACT_FRAMES"], "3")
        self.assertIn("WHEEL_POSITION_SAMPLE", contracts[-1].required_log_markers)
        self.assertIn(
            "REFERENCE_NORMAL_COMPLETION_SIGNAL",
            contracts[-1].required_log_markers,
        )

    def test_segment_cannot_exceed_the_explicit_limit_reversal_budget(self) -> None:
        fatigue = create_fatigue_plan(
            ARCHIVE,
            legs=[1],
            joints=[1],
            cycle_count=2,
            cycle_seconds=8,
            segment_cycles=2,
            route_motion_allowed=True,
            route_name="verified",
            fatigue_route_verified=True,
        )
        limit = create_limit_probe_plan(
            legs=[1],
            joints=[1],
            approach_speed=0.03,
            maximum_travel=0.5,
            torque_confirm_nm=2.0,
            stall_speed=0.02,
            tracking_error=0.01,
            backoff_distance=0.04,
            feedback_timeout_seconds=0.75,
            maximum_reverse_cycles=2,
            route_motion_allowed=True,
            route_name="verified",
            limit_route_verified=True,
        )
        with self.assertRaisesRegex(
            ReferenceRuntimeError, "exceeds maximum_reverse_cycles"
        ):
            create_reference_segment_contracts(
                fatigue,
                limit,
                None,
                segment_index=1,
                requested_cycles=2,
            )

    def test_fatigue_plan_segments_long_runs_but_keeps_unknown_route_locked(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE,
            legs=[1, 3],
            joints=[1, 2, 3],
            cycle_count=240,
            cycle_seconds=30,
            segment_cycles=20,
            pause_seconds=5,
            maximum_hours=15,
            route_motion_allowed=False,
        )
        self.assertEqual(plan.selection.mode, "multi_leg")
        self.assertEqual(plan.operation_count, 6)
        self.assertEqual(plan.segment_count, 12)
        self.assertFalse(plan.execution_allowed)
        self.assertIn("verified isolated joint route", plan.blocked_reason)
        self.assertFalse(plan.auto_zero_policy.automatic_execution)
        self.assertEqual(plan.auto_zero_policy.program_name, AUTO_ZERO_PROGRAM)

    def test_fatigue_cycle_is_raised_to_cover_a_safe_limit_round_trip(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE,
            legs=[1], joints=[1], cycle_count=2, cycle_seconds=8,
            minimum_cycle_seconds=30.6,
            cycle_seconds_adjustment_reason="safe_limit_round_trip",
            maximum_hours=1,
        )
        self.assertEqual(plan.requested_cycle_seconds, 8.0)
        self.assertEqual(plan.cycle_seconds, 30.6)
        self.assertEqual(
            plan.cycle_seconds_adjustment_reason, "safe_limit_round_trip"
        )
        self.assertEqual(plan.estimated_motion_seconds, 61.2)
        self.assertEqual(plan.estimated_overhead_seconds, 165.0)
        self.assertEqual(plan.estimated_seconds, 226.2)

    def test_fatigue_rejects_a_segment_longer_than_vendor_runtime_limit(self) -> None:
        with self.assertRaisesRegex(ReferenceRuntimeError, "vendor runtime limit"):
            create_fatigue_plan(
                ARCHIVE,
                legs=[1], joints=[1], cycle_count=500, cycle_seconds=60,
                segment_cycles=500, maximum_hours=24,
            )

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
        self.assertEqual(
            evaluate_checkpoint(FatigueCheckpoint(**{**base, "temperature_max_celsius": None})),
            "temperature_unavailable",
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
        preflights: list[tuple[int, int]] = []
        pauses: list[float] = []

        def await_segment(index: int, count: int, _deadline: float) -> SegmentResult:
            return SegmentResult(
                completed_cycles=count,
                checkpoint=FatigueCheckpoint(index, count, True, 16, 40.0, True, "none"),
                cleanup_confirmed=True,
                output_summary="adapter-clean",
            )

        session = run_fatigue_session(
            plan,
            pre_segment_check=lambda index, count: preflights.append((index, count)) or "",
            start_segment=lambda index, count, _deadline: starts.append((index, count)),
            await_segment=await_segment,
            emergency_stop=stops.append,
            pause=pauses.append,
        )
        self.assertEqual(starts, [(1, 2), (2, 1)])
        self.assertEqual(preflights, starts)
        self.assertEqual(pauses, [5.0])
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
            pre_segment_check=lambda _index, _count: "",
            start_segment=lambda _index, _count, _deadline: None,
            await_segment=lambda index, count, _deadline: SegmentResult(
                count,
                FatigueCheckpoint(index, count, True, 16, 40.0, True, "none"),
                False,
            ),
            emergency_stop=stopped.append,
        )
        self.assertEqual(session.state, "aborted")
        self.assertEqual(stopped, ["segment_cleanup_unconfirmed"])

    def test_runner_preserves_adapter_exception_message_for_debugging(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE,
            legs=[1], joints=[1], cycle_count=1, cycle_seconds=10,
            route_motion_allowed=True, route_name="verified_vendor_route",
            fatigue_route_verified=True,
        )
        stopped: list[str] = []

        def fail_start(_index: int, _count: int, _deadline: float) -> None:
            raise RuntimeError("feedback revoked after operation 1")

        session = run_fatigue_session(
            plan,
            pre_segment_check=lambda _index, _count: "",
            start_segment=fail_start,
            await_segment=lambda _index, _count, _deadline: self.fail(
                "await must not run after a start failure"
            ),
            emergency_stop=stopped.append,
        )
        self.assertEqual(session.state, "aborted")
        self.assertIn(
            "adapter_exception=RuntimeError:feedback revoked after operation 1",
            session.stop_reason,
        )
        self.assertEqual(stopped, [session.stop_reason])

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
            pre_segment_check=lambda _index, _count: "",
            start_segment=lambda _index, _count, _deadline: None,
            await_segment=lambda index, count, _deadline: SegmentResult(
                count,
                FatigueCheckpoint(index, count, True, 16, 40.0, True, "none"),
                False,
            ),
            emergency_stop=stop,
        )
        self.assertEqual(session.state, "aborted")
        self.assertIn("emergency_stop_exception=RuntimeError", session.stop_reason)

    def test_terminal_trace_failure_does_not_replace_the_stop_reason(self) -> None:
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
        stops: list[str] = []

        class Trace:
            @staticmethod
            def record(event: str, **_fields: object) -> None:
                if event != "session.armed":
                    raise OSError("debug disk full")

        session = run_fatigue_session(
            plan,
            pre_segment_check=lambda _index, _count: "route_revoked",
            start_segment=lambda _index, _count, _deadline: self.fail(
                "a failed preflight must not start motion"
            ),
            await_segment=lambda _index, _count, _deadline: self.fail(
                "a failed preflight must not await motion"
            ),
            emergency_stop=stops.append,
            trace=Trace(),  # type: ignore[arg-type]
        )

        self.assertEqual(session.state, "aborted")
        self.assertIn("pre_segment_check_failed=route_revoked", session.stop_reason)
        self.assertIn("debug_trace_exception=OSError:debug disk full", session.stop_reason)
        self.assertEqual(stops, ["pre_segment_check_failed=route_revoked"])

    def test_fatigue_rejects_fractional_counts_and_mismatched_checkpoint(self) -> None:
        with self.assertRaisesRegex(ReferenceRuntimeError, "cycle_count must be an integer"):
            create_fatigue_plan(
                ARCHIVE, legs=[1], joints=[1], cycle_count=1.5, cycle_seconds=10
            )
        plan = create_fatigue_plan(
            ARCHIVE, legs=[1], joints=[1], cycle_count=1, cycle_seconds=10,
            route_motion_allowed=True, route_name="verified", fatigue_route_verified=True,
        )
        session = FatigueSession(plan)
        session.arm(now=100.0)
        session.begin_segment()
        self.assertFalse(
            session.finish_segment(
                1, FatigueCheckpoint(99, 1, True, 16, 40.0, True, "none")
            )
        )
        self.assertIn("checkpoint_segment_mismatch", session.stop_reason)

    def test_fatigue_wall_clock_deadline_forces_emergency_stop(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE, legs=[1], joints=[1], cycle_count=1, cycle_seconds=10,
            maximum_hours=0.1, route_motion_allowed=True, route_name="verified",
            fatigue_route_verified=True,
        )
        now = [0.0]
        stops: list[str] = []

        def await_late(index: int, count: int, _deadline: float) -> SegmentResult:
            now[0] = 361.0
            return SegmentResult(
                count,
                FatigueCheckpoint(index, count, True, 16, 40.0, True, "none"),
                True,
            )

        session = run_fatigue_session(
            plan,
            pre_segment_check=lambda _index, _count: "",
            start_segment=lambda _index, _count, _deadline: None,
            await_segment=await_late,
            emergency_stop=stops.append,
            clock=lambda: now[0],
        )
        self.assertEqual(session.state, "aborted")
        self.assertEqual(stops, ["maximum_runtime_exceeded"])

    def test_fatigue_cancel_callback_failure_is_fail_closed(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE, legs=[1], joints=[1], cycle_count=1, cycle_seconds=10,
            route_motion_allowed=True, route_name="verified",
            fatigue_route_verified=True,
        )
        stops: list[str] = []

        def broken_cancel() -> bool:
            raise RuntimeError("cancel transport unavailable")

        session = run_fatigue_session(
            plan,
            pre_segment_check=lambda _index, _count: "",
            start_segment=lambda _index, _count, _deadline: None,
            await_segment=lambda index, count, _deadline: SegmentResult(
                count,
                FatigueCheckpoint(index, count, True, 16, 40.0, True, "none"),
                True,
            ),
            emergency_stop=stops.append,
            cancel_requested=broken_cancel,
        )
        self.assertEqual(session.state, "aborted")
        self.assertEqual(
            stops,
            ["cancel_check_exception=RuntimeError:cancel transport unavailable"],
        )

    def test_fatigue_monotonic_clock_regression_is_fail_closed(self) -> None:
        plan = create_fatigue_plan(
            ARCHIVE, legs=[1], joints=[1], cycle_count=1, cycle_seconds=10,
            route_motion_allowed=True, route_name="verified",
            fatigue_route_verified=True,
        )
        ticks = iter((10.0, 9.0))
        stops: list[str] = []
        session = run_fatigue_session(
            plan,
            pre_segment_check=lambda _index, _count: "",
            start_segment=lambda _index, _count, _deadline: None,
            await_segment=lambda index, count, _deadline: SegmentResult(
                count,
                FatigueCheckpoint(index, count, True, 16, 40.0, True, "none"),
                True,
            ),
            emergency_stop=stops.append,
            clock=lambda: next(ticks),
        )
        self.assertEqual(session.state, "aborted")
        self.assertEqual(stops, ["fatigue monotonic clock regressed"])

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
        self.assertEqual(allowed.stop_speed_threshold_rad_s, 0.005)
        session = WheelLowSpeedSession(allowed)
        with self.assertRaisesRegex(ReferenceRuntimeError, "overspeed limit"):
            session.set_operator_speed(allowed.overspeed_limit_rad_s)
        with self.assertRaisesRegex(ReferenceRuntimeError, "target_speed_rad_s"):
            create_wheel_low_speed_plan(legs=[1], target_speed_rad_s=0.26)
        with self.assertRaisesRegex(
            ReferenceRuntimeError, "feedback_timeout_seconds"
        ):
            create_wheel_low_speed_plan(
                legs=[1],
                target_speed_rad_s=0.05,
                feedback_timeout_seconds=2.01,
            )
        with self.assertRaisesRegex(
            ReferenceRuntimeError, "stop_speed_threshold_rad_s"
        ):
            create_wheel_low_speed_plan(
                legs=[1],
                target_speed_rad_s=0.01,
                stop_speed_threshold_rad_s=0.01,
            )

    def test_wheel_session_ramps_manual_speed_reverses_obstacle_and_confirms_stop(self) -> None:
        plan = create_wheel_low_speed_plan(
            legs=[1, 2], target_speed_rad_s=0.05, acceleration_rad_s2=0.05,
            resistance_torque_nm=2.0, emergency_torque_nm=4.0,
            contact_confirmation_samples=2, feedback_timeout_seconds=2.0,
            route_motion_allowed=True, route_name="verified_wheel",
            wheel_route_verified=True,
        )
        session = WheelLowSpeedSession(plan)
        session.arm(now=10.0)
        session.set_operator_speed(0.12)
        self.assertEqual(
            session.observe(WheelObservation(1, 10.1, 0.1, 0.0, 0.1, 0.0, 16)).kind,
            "feedback_arming_hold",
        )
        session.observe(WheelObservation(2, 10.1, 0.1, 0.0, 0.1, 0.0, 16))
        ramp = session.observe(WheelObservation(1, 11.0, 0.1, 0.02, 0.1, 0.01, 16))
        self.assertEqual(ramp.kind, "speed_ramp")
        self.assertAlmostEqual(ramp.command_speed_rad_s, 0.045)
        candidate = session.observe(WheelObservation(1, 12.0, 0.1, 0.01, 2.2, 0.01, 16))
        self.assertEqual(candidate.kind, "resistance_candidate_hold")
        self.assertEqual(dict(candidate.command_speeds_rad_s), {1: 0.0, 2: 0.0})
        session.observe(WheelObservation(2, 12.1, 0.1, 0.001, 0.1, 0.0, 16))
        stop_for_reverse = session.observe(WheelObservation(1, 13.0, 0.1, 0.01, 2.2, 0.01, 16))
        self.assertEqual(stop_for_reverse.kind, "obstacle_stop_requested")
        self.assertEqual(dict(stop_for_reverse.command_speeds_rad_s), {1: 0.0, 2: 0.0})
        session.observe(WheelObservation(1, 13.1, 0.1, 0.001, 0.1, 0.0, 16))
        session.observe(WheelObservation(2, 13.1, 0.1, 0.001, 0.1, 0.0, 16))
        session.observe(WheelObservation(1, 13.8, 0.1, 0.001, 0.1, 0.0, 16))
        reverse = session.observe(WheelObservation(2, 13.8, 0.1, 0.001, 0.1, 0.0, 16))
        self.assertEqual(reverse.kind, "coordinated_reverse_started")
        self.assertEqual(reverse.direction, -1)
        session.request_stop(now=14.0)
        waiting = session.observe(WheelObservation(1, 14.1, 0.1, 0.04, 0.1, 0.0, 16))
        self.assertEqual(waiting.kind, "coordinated_stop_hold")
        session.observe(WheelObservation(2, 14.1, 0.1, 0.001, 0.1, 0.0, 16))
        session.observe(WheelObservation(1, 14.8, 0.1, 0.001, 0.1, 0.0, 16))
        session.observe(WheelObservation(2, 14.8, 0.1, 0.001, 0.1, 0.0, 16))
        done = session.observe(WheelObservation(1, 15.5, 0.1, 0.001, 0.1, 0.0, 16))
        self.assertEqual(done.kind, "release_confirmed")
        self.assertEqual(session.state, "complete")

    def test_wheel_session_does_not_spend_feedback_arming_time_as_acceleration(self) -> None:
        plan = create_wheel_low_speed_plan(
            legs=[1, 2], target_speed_rad_s=0.05, acceleration_rad_s2=0.03,
            feedback_timeout_seconds=1.0,
            route_motion_allowed=True, route_name="verified_wheel",
            wheel_route_verified=True,
        )
        session = WheelLowSpeedSession(plan)
        session.arm(now=0.0)
        waiting = session.observe(
            WheelObservation(1, 0.60, 0.1, 0.0, 0.1, 0.0, 16)
        )
        self.assertEqual(waiting.kind, "feedback_arming_hold")
        armed = session.observe(
            WheelObservation(2, 0.70, 0.1, 0.0, 0.1, 0.0, 16)
        )
        self.assertEqual(armed.kind, "speed_ramp")
        self.assertAlmostEqual(armed.command_speed_rad_s, 0.003)

    def test_wheel_session_does_not_combine_resistance_samples_from_different_legs(self) -> None:
        plan = create_wheel_low_speed_plan(
            legs=[1, 2], target_speed_rad_s=0.05,
            resistance_torque_nm=2.0, emergency_torque_nm=4.0,
            contact_confirmation_samples=2, feedback_timeout_seconds=2.0,
            route_motion_allowed=True, route_name="verified_wheel",
            wheel_route_verified=True,
        )
        session = WheelLowSpeedSession(plan)
        session.arm(now=0.0)
        session.observe(WheelObservation(1, 0.05, 0.1, 0.0, 0.1, 0.0, 16))
        session.observe(WheelObservation(2, 0.05, 0.1, 0.0, 0.1, 0.0, 16))
        first = session.observe(WheelObservation(1, 0.1, 0.1, 0.0, 2.2, 0.0, 16))
        second = session.observe(WheelObservation(2, 0.1, 0.1, 0.0, 2.2, 0.0, 16))
        self.assertEqual(first.kind, "resistance_candidate_hold")
        self.assertEqual(second.kind, "resistance_candidate_hold")
        self.assertEqual(session.state, "running")

    def test_wheel_session_blocks_when_one_selected_wheel_never_reports(self) -> None:
        plan = create_wheel_low_speed_plan(
            legs=[1, 2], target_speed_rad_s=0.05,
            feedback_timeout_seconds=0.5,
            route_motion_allowed=True, route_name="verified_wheel",
            wheel_route_verified=True,
        )
        session = WheelLowSpeedSession(plan)
        session.arm(now=10.0)
        waiting = session.observe(
            WheelObservation(1, 10.1, 0.1, 0.0, 0.1, 0.0, 16)
        )
        self.assertEqual(waiting.kind, "feedback_arming_hold")
        blocked = session.observe(
            WheelObservation(1, 10.6, 0.1, 0.0, 0.1, 0.0, 16)
        )
        self.assertEqual(blocked.kind, "emergency_hold")
        self.assertEqual(blocked.reason, "wheel_selected_feedback_missing=2")
        self.assertEqual(dict(blocked.command_speeds_rad_s), {1: 0.0, 2: 0.0})

    def test_wheel_session_fails_closed_on_stale_feedback_or_position_lead(self) -> None:
        plan = create_wheel_low_speed_plan(
            legs=[1], target_speed_rad_s=0.05,
            route_motion_allowed=True, route_name="verified_wheel",
            wheel_route_verified=True,
        )
        stale_session = WheelLowSpeedSession(plan)
        stale_session.arm(now=0.0)
        stale = stale_session.observe(WheelObservation(1, 0.1, 0.8, 0.0, 0.0, 0.0, 16))
        self.assertEqual(stale.kind, "emergency_hold")
        self.assertEqual(stale.reason, "wheel_feedback_stale")
        lead_session = WheelLowSpeedSession(plan)
        lead_session.arm(now=0.0)
        lead = lead_session.observe(WheelObservation(1, 0.1, 0.1, 0.0, 0.0, 0.06, 16))
        self.assertEqual(lead.reason, "wheel_position_lead_exceeded")
        negative_age_session = WheelLowSpeedSession(plan)
        negative_age_session.arm(now=0.0)
        negative_age = negative_age_session.observe(
            WheelObservation(1, 0.1, -0.01, 0.0, 0.0, 0.0, 16)
        )
        self.assertEqual(negative_age.reason, "wheel_feedback_stale")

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
        self.assertEqual(session.observe(sample).kind, "contact_candidate_hold")
        self.assertEqual(session.observe(sample).kind, "contact_candidate_hold")
        action = session.observe(sample)
        self.assertEqual(action.kind, "backoff_reverse")
        self.assertEqual(action.reason, "obstacle_resistance")
        self.assertFalse(action.continue_after_backoff)
        resumed = session.confirm_backoff(
            LimitObservation(1, 1, 0.10, 0.06, -0.01, 0.1, 0.0)
        )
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

    def test_limit_emergency_blocks_every_selected_axis(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1, 2], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.04, feedback_timeout_seconds=0.75,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True, emergency_torque_nm=5.0,
        )
        session = LimitExplorationSession(
            plan,
            start_positions={(1, 1): 0.0, (1, 2): 0.0},
            start_torques={(1, 1): 0.0, (1, 2): 0.0},
        )
        session.observe(LimitObservation(1, 1, 0.1, 0.1, 0.0, 5.1, 0.02))
        other = session.observe(LimitObservation(1, 2, 0.1, 0.1, 0.02, 0.1, 0.0))
        self.assertEqual(other.kind, "emergency_hold")
        self.assertEqual(other.reason, "emergency_torque_exceeded")
        self.assertTrue(session.blocked)
        self.assertFalse(session.complete)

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

    def test_limit_exploration_does_not_treat_a_torque_drop_as_resistance_rise(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, torque_rise_nm=0.30, stall_speed=0.02,
            tracking_error=0.01, backoff_distance=0.04, feedback_timeout_seconds=0.75,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True, emergency_torque_nm=10.0,
        )
        session = LimitExplorationSession(
            plan, start_positions={(1, 1): 0.0}, start_torques={(1, 1): 5.0}
        )
        action = session.observe(LimitObservation(1, 1, 0.1, 0.2, 0.01, 4.0, 0.02))
        self.assertEqual(action.kind, "approach_continue")
        self.assertEqual(action.reason, "torque_rise_below_threshold")

    def test_software_travel_ceiling_reverses_without_claiming_mechanical_limit(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.04, feedback_timeout_seconds=0.75,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True,
        )
        session = LimitExplorationSession(
            plan, start_positions={(1, 1): 0.0}, start_torques={(1, 1): 0.0}
        )
        action = session.observe(LimitObservation(1, 1, 0.1, 0.51, 0.03, 0.1, 0.0))
        self.assertEqual(action.kind, "search_reverse")
        self.assertEqual(action.reason, "software_travel_ceiling_not_mechanical_limit")
        self.assertEqual(action.next_direction, -1)
        self.assertTrue(action.continue_after_backoff)
        self.assertFalse(session.complete)
        followup = session.observe(
            LimitObservation(1, 1, 0.1, 0.49, -0.03, 0.1, 0.0)
        )
        self.assertEqual(followup.kind, "approach_continue")
        self.assertEqual(followup.next_direction, -1)
        self.assertFalse(session.complete)

    def test_requested_limit_cycle_finishes_cleanly_after_feedback_proven_backoff(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.04, feedback_timeout_seconds=0.75,
            maximum_reverse_cycles=1, contact_confirmation_samples=2,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True,
        )
        session = LimitExplorationSession(
            plan, start_positions={(1, 1): 0.0}, start_torques={(1, 1): 0.0}
        )
        contact = LimitObservation(1, 1, 0.1, 0.48, 0.01, 2.2, 0.02)
        session.observe(contact)
        session.observe(contact)
        completed = session.confirm_backoff(
            LimitObservation(1, 1, 0.1, 0.44, -0.01, 0.1, 0.0)
        )
        self.assertEqual(completed.kind, "axis_complete_hold")
        self.assertTrue(session.complete)

    def test_obstacle_backoff_does_not_consume_a_limit_completion_cycle(self) -> None:
        plan = create_limit_probe_plan(
            legs=[1], joints=[1], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.04, feedback_timeout_seconds=0.75,
            maximum_reverse_cycles=1, contact_confirmation_samples=2,
            route_motion_allowed=True, route_name="verified_isolated_route",
            limit_route_verified=True,
        )
        session = LimitExplorationSession(
            plan, start_positions={(1, 1): 0.0}, start_torques={(1, 1): 0.0}
        )
        obstacle = LimitObservation(1, 1, 0.1, 0.10, 0.01, 2.2, 0.02)
        session.observe(obstacle)
        action = session.observe(obstacle)
        self.assertEqual(action.reason, "obstacle_resistance")
        resumed = session.confirm_backoff(
            LimitObservation(1, 1, 0.1, 0.06, -0.01, 0.1, 0.0)
        )
        self.assertEqual(resumed.kind, "reverse_continue")
        self.assertFalse(session.complete)

    def test_limit_probe_rejects_j4_and_fractional_confirmation_counts(self) -> None:
        common = dict(
            legs=[1], approach_speed=0.03, maximum_travel=0.50,
            torque_confirm_nm=2.0, stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.04, feedback_timeout_seconds=0.75,
        )
        with self.assertRaisesRegex(ReferenceRuntimeError, "J4 is a wheel"):
            create_limit_probe_plan(joints=[4], **common)
        with self.assertRaisesRegex(ReferenceRuntimeError, "contact_confirmation_samples must be an integer"):
            create_limit_probe_plan(
                joints=[1], contact_confirmation_samples=2.5, **common
            )
        with self.assertRaisesRegex(ReferenceRuntimeError, "legs identifier must be an integer"):
            create_limit_probe_plan(joints=[1], legs=[1.5], **{k: v for k, v in common.items() if k != "legs"})
        with self.assertRaisesRegex(ReferenceRuntimeError, "legs must be a list"):
            create_limit_probe_plan(joints=[1], legs="12", **{k: v for k, v in common.items() if k != "legs"})

    def test_limit_plan_bounds_match_the_bottom_layer_environment_contract(self) -> None:
        common = dict(
            legs=[1],
            joints=[1],
            approach_speed=0.03,
            maximum_travel=0.50,
            torque_confirm_nm=2.0,
            stall_speed=0.02,
            tracking_error=0.01,
            backoff_distance=0.04,
            feedback_timeout_seconds=0.75,
        )
        for field, value in (
            ("approach_speed", 0.009),
            ("maximum_travel", 1.501),
            ("stall_speed", 0.101),
            ("feedback_timeout_seconds", 3.001),
        ):
            values = dict(common)
            values[field] = value
            with self.subTest(field=field), self.assertRaisesRegex(
                ReferenceRuntimeError, field
            ):
                create_limit_probe_plan(**values)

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
        self.assertEqual(action.kind, "backoff_reverse")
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
            session.confirm_backoff(
                LimitObservation(1, 1, 0.1, 0.06, -0.01, 0.1, 0.0)
            )
            events = [json.loads(line)["event"] for line in trace.path.read_text(encoding="utf-8").splitlines()]
        self.assertIn("limit.observation", events)
        self.assertIn("limit.action", events)
        self.assertIn("limit.backoff_confirmation", events)

    def test_debug_trace_redacts_and_stays_on_pc(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = DebugTraceRecorder(Path(folder), "fatigue-test")
            path = recorder.record(
                "plan.created",
                password="never-save",
                route="none",
                command="ssh --token=abc123 --mode readonly",
            )
            row = json.loads(path.read_text(encoding="utf-8").strip())
        self.assertEqual(row["fields"]["password"], "[REDACTED]")
        self.assertNotIn("abc123", row["fields"]["command"])
        self.assertEqual(row["fields"]["route"], "none")

    def test_debug_trace_rejects_path_like_run_ids_and_throttles_samples(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(ReferenceRuntimeError, "run_id"):
                DebugTraceRecorder(Path(folder), "../outside")
            recorder = DebugTraceRecorder(Path(folder), "bounded-trace")
            recorder.record_throttled(
                "wheel.observation", throttle_key="1", minimum_interval_seconds=60,
                sample=1,
            )
            recorder.record_throttled(
                "wheel.observation", throttle_key="1", minimum_interval_seconds=60,
                sample=2,
            )
            rows = recorder.path.read_text(encoding="utf-8").splitlines()
        self.assertEqual(len(rows), 1)

    def test_debug_trace_rotates_but_preserves_plan_terminal_status_and_sequence(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = DebugTraceRecorder(
                Path(folder), "long-fatigue", maximum_bytes=512, maximum_parts=2
            )
            recorder.record("plan.created", plan={"cycles": 2000, "token": "hidden"})
            for sample in range(20):
                recorder.record("limit.action", sample=sample, note="x" * 80)
            recorder.record("session.complete", completed_cycles=2000)

            self.assertTrue(recorder.part_path(1).is_file())
            self.assertTrue(recorder.plan_path.is_file())
            self.assertTrue(recorder.status_path.is_file())
            plan = json.loads(recorder.plan_path.read_text(encoding="utf-8"))
            status = json.loads(recorder.status_path.read_text(encoding="utf-8"))
            self.assertEqual(plan["event"], "plan.created")
            self.assertEqual(plan["fields"]["plan"]["token"], "[REDACTED]")
            self.assertEqual(status["event"], "session.complete")

            retained = []
            for path in (
                recorder.part_path(2),
                recorder.part_path(1),
                recorder.path,
            ):
                if path.is_file():
                    retained.extend(
                        json.loads(line)["sequence"]
                        for line in path.read_text(encoding="utf-8").splitlines()
                    )
            self.assertEqual(retained, sorted(retained))
            self.assertEqual(len(retained), len(set(retained)))
            resumed = DebugTraceRecorder(
                Path(folder), "long-fatigue", maximum_bytes=512, maximum_parts=2
            )
            resumed.record("runtime.adapter_finished")
            latest = json.loads(resumed.path.read_text(encoding="utf-8").splitlines()[-1])
            self.assertGreater(latest["sequence"], status["sequence"])

    def test_debug_trace_refuses_to_reuse_an_existing_plan_anchor(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = DebugTraceRecorder(Path(folder), "one-authorization")
            recorder.record("plan.created", plan={"cycles": 1})
            with self.assertRaisesRegex(
                ReferenceRuntimeError, "plan anchor already exists"
            ):
                recorder.record("plan.created", plan={"cycles": 2})
            self.assertEqual(
                len(recorder.path.read_text(encoding="utf-8").splitlines()),
                1,
            )

    def test_one_oversized_fatigue_event_is_truncated_to_the_part_bound(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = DebugTraceRecorder(
                Path(folder), "oversized-event", maximum_bytes=512, maximum_parts=2
            )
            recorder.record(
                "session.aborted",
                output="长时调试" * 20_000,
                token="must-not-survive",
            )
            row = json.loads(recorder.path.read_text(encoding="utf-8"))
            size = recorder.path.stat().st_size
            status_size = recorder.status_path.stat().st_size
            status = json.loads(recorder.status_path.read_text(encoding="utf-8"))
        self.assertLessEqual(size, 512)
        self.assertLessEqual(status_size, 512)
        self.assertTrue(row["fields"]["record_truncated"])
        self.assertTrue(status["fields"]["record_truncated"])
        self.assertGreater(row["fields"]["original_record_utf8_bytes"], 512)
        self.assertNotIn("must-not-survive", json.dumps(row, ensure_ascii=False))

    def test_debug_trace_rejects_unbounded_retention_configuration(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(ReferenceRuntimeError, "maximum_bytes"):
                DebugTraceRecorder(Path(folder), "bad-size", maximum_bytes=511)
            with self.assertRaisesRegex(ReferenceRuntimeError, "maximum_parts"):
                DebugTraceRecorder(Path(folder), "bad-parts", maximum_parts=0)


if __name__ == "__main__":
    unittest.main()
