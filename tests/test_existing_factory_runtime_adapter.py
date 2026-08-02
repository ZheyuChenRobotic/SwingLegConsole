from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from controller.compatibility import (
    FACTORY_ECAN_ROUTE,
    FATIGUE_RUNTIME_OPERATION,
    LIMIT_EXPLORATION_OPERATION,
    REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES,
    WHEEL_LOW_SPEED_OPERATION,
)
from controller.existing_factory_runtime import ExistingFactoryReferenceAdapter
from controller.reference_runtime import (
    DebugTraceRecorder,
    create_fatigue_plan,
    create_limit_probe_plan,
    create_reference_operation_schedule,
)
from controller.robot import FactoryRunResult, RobotError


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"


def complete_joint_stats(
    targets: set[tuple[int, int]],
    *,
    target_range: float = 0.12,
    unselected_range: float = 0.001,
) -> tuple[tuple[int, int, float, float], ...]:
    return tuple(
        (
            leg,
            joint,
            target_range if (leg, joint) in targets else unselected_range,
            1.0,
        )
        for leg in range(1, 5)
        for joint in range(1, 5)
    )


def completed_cycle_evidence(contract) -> dict[str, int]:
    cycles = int(contract.requested_cycles)
    if contract.target.kind == "body_limit_cycle":
        contacts = cycles * 2
        return {
            "limit_contact_count": contacts,
            "limit_backoff_confirmed_count": contacts - 1,
            "limit_scan_complete_hits": contacts,
        }
    scheduled = cycles * 2 - 1
    return {
        "wheel_scheduled_reverse_count": scheduled,
        "wheel_completed_reverse_count": scheduled,
    }


def unselected_guard_environment() -> dict[str, str]:
    return {
        "CD1_J1_LIMIT_MAX_TRAVEL": "0.100",
        "CD1_J23_LIMIT_MAX_TRAVEL": "0.100",
        "CD1_UNSELECTED_HOLD_MAX_EXCURSION": "0.010",
        "CD1_UNSELECTED_HOLD_BODY_HARD_NM": "25.000",
        "CD1_UNSELECTED_HOLD_WHEEL_HARD_NM": "8.000",
    }


class ExistingFactoryReferenceAdapterTests(unittest.TestCase):
    @staticmethod
    def _profile() -> SimpleNamespace:
        operations = (
            FATIGUE_RUNTIME_OPERATION,
            LIMIT_EXPLORATION_OPERATION,
            WHEEL_LOW_SPEED_OPERATION,
        )
        assessment = SimpleNamespace(
            status="supported", verified_operations=operations
        )
        return SimpleNamespace(
            schema_version=2,
            generated_at="2026-08-02T12:00:00+08:00",
            device_class="test_verified_cd1",
            model_evidence="fixture-profile",
            motion_allowed=True,
            selected_motion_route=FACTORY_ECAN_ROUTE,
            block_reason="",
            feedback_state="healthy_16_of_16",
            residual_sender_state="none_detected",
            shared_motion_lock_state="free",
            factory_hashes_match=True,
            factory_capabilities_match=True,
            identity=SimpleNamespace(
                host="10.21.33.103",
                reachable=True,
                authenticated=True,
                services={
                    "motion_master.service": "active",
                    "robot_server.service": "active",
                },
                ecan_link="lower_up",
                cpu_idle_percent=82.0,
                memory_available_mb=13_200,
                conflicts=(),
                feedback_status_ok_count=16,
                capabilities=REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES,
                file_hashes={"swing_leg_run": "abc123"},
                health_alerts=(),
            ),
            companion=SimpleNamespace(
                host="10.21.33.106",
                cpu_idle_percent=94.0,
                memory_available_mb=13_000,
                conflicts=(),
                feedback_status_ok_count=16,
            ),
            route=lambda name: assessment if name == FACTORY_ECAN_ROUTE else None,
        )

    def test_profile_trace_retains_hash_capability_and_route_provenance(self) -> None:
        evidence = ExistingFactoryReferenceAdapter._profile_trace_evidence(
            self._profile()
        )

        self.assertEqual(evidence["schema_version"], 2)
        self.assertEqual(evidence["device_class"], "test_verified_cd1")
        self.assertEqual(
            evidence["identity_file_hashes"], {"swing_leg_run": "abc123"}
        )
        self.assertEqual(
            set(evidence["identity_capabilities"]),
            set(REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES),
        )
        self.assertIn(
            FATIGUE_RUNTIME_OPERATION, evidence["verified_operations"]
        )

    def test_adapter_runs_one_body_contract_and_rechecks_clean_state(self) -> None:
        fatigue = create_fatigue_plan(
            ARCHIVE,
            legs=[1], joints=[1], cycle_count=1, cycle_seconds=10,
            route_motion_allowed=True, route_name=FACTORY_ECAN_ROUTE,
            fatigue_route_verified=True,
            test_environment_mode="body_joint_fixture",
            test_environment_acknowledged=True,
        )
        limit = create_limit_probe_plan(
            legs=[1], joints=[1], approach_speed=0.05,
            maximum_travel=0.10, torque_confirm_nm=2.0,
            stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.02, feedback_timeout_seconds=0.75,
            maximum_reverse_cycles=2,
            route_motion_allowed=True, route_name=FACTORY_ECAN_ROUTE,
            limit_route_verified=True,
        )
        schedule = create_reference_operation_schedule(fatigue, limit, None)

        class FakeConnection:
            def __init__(self, profile: SimpleNamespace) -> None:
                self.profile = profile
                self.contracts = []
                self.refresh_count = 0
                self.stop_count = 0
                self.wait_deadlines = []

            def refresh_reference_runtime_profile(self, _remote_dir: str) -> SimpleNamespace:
                self.refresh_count += 1
                return self.profile

            @staticmethod
            def preflight() -> list[dict[str, object]]:
                raise AssertionError(
                    "the split-node adapter must not run identity-local ROS preflight"
                )

            @staticmethod
            def reference_temperature(*, maximum_age_seconds: float) -> float:
                assert maximum_age_seconds == 15.0
                return 40.0

            def start_reference_factory_segment(self, contract, _parameters, **_kwargs) -> None:
                self.contracts.append(contract)

            def wait_reference_factory_segment(self, **_kwargs) -> FactoryRunResult:
                self.wait_deadlines.append(_kwargs["deadline_monotonic"])
                contract = self.contracts[-1]
                markers = contract.required_log_markers
                targets = {
                    (leg, joint)
                    for leg in contract.target.legs
                    for joint in contract.target.acceptance_joints
                }
                return FactoryRunResult(
                    0,
                    markers,
                    True,
                    True,
                    True,
                    False,
                    "clean mocked route",
                    joint_motion_stats=complete_joint_stats(targets),
                    sniffer_result_line_count=16,
                    **completed_cycle_evidence(contract),
                )

            def stop_reference_factory_segment(
                self, _remote_dir: str, _sudo_password: str
            ) -> str:
                self.stop_count += 1
                return "reference_segment_inactive remote_cleanup=0"

        connection = FakeConnection(self._profile())
        with tempfile.TemporaryDirectory() as folder, patch(
            "controller.existing_factory_runtime.time.monotonic", return_value=100.0
        ):
            ExistingFactoryReferenceAdapter().start(
                connection,  # type: ignore[arg-type]
                remote_dir="/home/user/swing-leg-test",
                fatigue_plan=fatigue,
                limit_plan=limit,
                wheel_plan=None,
                operation_schedule=schedule,
                parameters={},
                sudo_password="",
                trace=DebugTraceRecorder(Path(folder), "adapter-complete"),
                cancel_requested=lambda: False,
            )
        self.assertEqual(len(connection.contracts), 1)
        self.assertGreaterEqual(connection.refresh_count, 2)
        self.assertEqual(connection.stop_count, 0)
        self.assertEqual(connection.wait_deadlines, [140.0])

    def test_split_node_preflight_uses_companion_feedback_and_accepts_clean_profile_wording(self) -> None:
        checks = ExistingFactoryReferenceAdapter._profile_preflight(self._profile())
        self.assertEqual(len(checks), 6)
        self.assertTrue(all(bool(item["ok"]) for item in checks))
        feedback = next(
            item for item in checks if item["name"] == "cross_node_feedback_healthy"
        )
        self.assertIn("companion_status=16", str(feedback["detail"]))

    def test_postflight_route_revocation_blocks_the_next_operation_and_cleans_up(self) -> None:
        fatigue = create_fatigue_plan(
            ARCHIVE,
            legs=[1, 2], joints=[1], cycle_count=1, cycle_seconds=10,
            route_motion_allowed=True, route_name=FACTORY_ECAN_ROUTE,
            fatigue_route_verified=True,
            test_environment_mode="body_joint_fixture",
            test_environment_acknowledged=True,
        )
        limit = create_limit_probe_plan(
            legs=[1, 2], joints=[1], approach_speed=0.05,
            maximum_travel=0.10, torque_confirm_nm=2.0,
            stall_speed=0.02, tracking_error=0.01,
            backoff_distance=0.02, feedback_timeout_seconds=0.75,
            maximum_reverse_cycles=2,
            route_motion_allowed=True, route_name=FACTORY_ECAN_ROUTE,
            limit_route_verified=True,
        )
        schedule = create_reference_operation_schedule(fatigue, limit, None)
        healthy = self._profile()
        revoked = self._profile()
        revoked.motion_allowed = False
        revoked.block_reason = "runtime_capability_revoked"

        class RevokingConnection:
            def __init__(self) -> None:
                self.contracts = []
                self.refresh_count = 0
                self.stop_count = 0

            def refresh_reference_runtime_profile(self, _remote_dir: str) -> SimpleNamespace:
                self.refresh_count += 1
                return healthy if self.refresh_count == 1 else revoked

            @staticmethod
            def reference_temperature(*, maximum_age_seconds: float) -> float:
                assert maximum_age_seconds == 15.0
                return 40.0

            def start_reference_factory_segment(self, contract, _parameters, **_kwargs) -> None:
                self.contracts.append(contract)

            def wait_reference_factory_segment(self, **_kwargs) -> FactoryRunResult:
                contract = self.contracts[-1]
                markers = contract.required_log_markers
                targets = {
                    (leg, joint)
                    for leg in contract.target.legs
                    for joint in contract.target.acceptance_joints
                }
                return FactoryRunResult(
                    0,
                    markers,
                    True,
                    True,
                    True,
                    False,
                    "first operation clean",
                    joint_motion_stats=complete_joint_stats(targets),
                    sniffer_result_line_count=16,
                    **completed_cycle_evidence(contract),
                )

            def stop_reference_factory_segment(
                self, _remote_dir: str, _sudo_password: str
            ) -> str:
                self.stop_count += 1
                return "reference_segment_inactive remote_cleanup=0"

        connection = RevokingConnection()
        with tempfile.TemporaryDirectory() as folder, patch(
            "controller.existing_factory_runtime.time.monotonic", return_value=100.0
        ):
            with self.assertRaisesRegex(
                RobotError,
                "compatibility_route_revoked=runtime_capability_revoked",
            ):
                ExistingFactoryReferenceAdapter().start(
                    connection,  # type: ignore[arg-type]
                    remote_dir="/home/user/swing-leg-test",
                    fatigue_plan=fatigue,
                    limit_plan=limit,
                    wheel_plan=None,
                    operation_schedule=schedule,
                    parameters={},
                    sudo_password="",
                    trace=DebugTraceRecorder(Path(folder), "adapter-revoked"),
                    cancel_requested=lambda: False,
                )
        self.assertEqual(len(connection.contracts), 1)
        self.assertEqual(connection.refresh_count, 2)
        self.assertEqual(connection.stop_count, 1)

    def test_emergency_cleanup_runs_even_when_debug_trace_is_unwritable(self) -> None:
        fatigue = create_fatigue_plan(
            ARCHIVE,
            legs=[1],
            joints=[1],
            cycle_count=1,
            cycle_seconds=8,
            route_motion_allowed=True,
            route_name=FACTORY_ECAN_ROUTE,
            fatigue_route_verified=True,
            test_environment_mode="body_joint_fixture",
            test_environment_acknowledged=True,
        )
        limit = create_limit_probe_plan(
            legs=[1],
            joints=[1],
            approach_speed=0.05,
            maximum_travel=0.10,
            torque_confirm_nm=2.0,
            stall_speed=0.02,
            tracking_error=0.01,
            backoff_distance=0.02,
            feedback_timeout_seconds=0.75,
            maximum_reverse_cycles=2,
            route_motion_allowed=True,
            route_name=FACTORY_ECAN_ROUTE,
            limit_route_verified=True,
        )
        schedule = create_reference_operation_schedule(fatigue, limit, None)

        class CleanupOnlyConnection:
            def __init__(self) -> None:
                self.stop_count = 0

            def stop_reference_factory_segment(
                self, _remote_dir: str, _sudo_password: str
            ) -> str:
                self.stop_count += 1
                return "reference_segment_inactive remote_cleanup=0"

        trace = Mock()

        def record(event: str, **_fields: object) -> None:
            if event.startswith("runtime.emergency_cleanup_"):
                raise OSError("debug disk full")

        trace.record.side_effect = record
        connection = CleanupOnlyConnection()

        with self.assertRaisesRegex(RobotError, "operator_cancel_requested"):
            ExistingFactoryReferenceAdapter().start(
                connection,  # type: ignore[arg-type]
                remote_dir="/home/user/swing-leg-test",
                fatigue_plan=fatigue,
                limit_plan=limit,
                wheel_plan=None,
                operation_schedule=schedule,
                parameters={},
                sudo_password="",
                trace=trace,
                cancel_requested=lambda: True,
            )

        self.assertEqual(connection.stop_count, 1)

    def test_missing_release_marker_is_a_hard_failure(self) -> None:
        contract = SimpleNamespace(
            requested_cycles=1,
            required_log_markers=(
                "ISOLATED_MOTION_BEGIN",
                "WHEEL_GROUP_RELEASE_CONFIRMED",
                "ISOLATED_MOTION_END",
            ),
            target=SimpleNamespace(
                kind="wheel_low_speed_cycle",
                legs=(1,),
                acceptance_joints=(4,),
            ),
            environment_dict=lambda: {
                **unselected_guard_environment(),
                "CD1_WHEEL_SPEED": "0.05",
                "CD1_WHEEL_EMERGENCY_TORQUE": "4.0",
            },
        )
        outcome = FactoryRunResult(
            exit_code=0,
            markers=("ISOLATED_MOTION_BEGIN", "ISOLATED_MOTION_END"),
            reached_motion=True,
            reached_end=True,
            exclusive_ok=True,
            feedback_lost=False,
            output_summary="release marker absent",
            joint_motion_stats=complete_joint_stats({(1, 4)}),
            sniffer_result_line_count=16,
            wheel_scheduled_reverse_count=1,
            wheel_completed_reverse_count=1,
        )
        with self.assertRaisesRegex(RobotError, "markers_missing"):
            ExistingFactoryReferenceAdapter._validate_operation_result(
                contract,
                outcome,
            )

    def test_owned_sigint_exit_is_accepted_only_with_normal_completion_proof(self) -> None:
        contract = SimpleNamespace(
            requested_cycles=1,
            required_log_markers=(
                "ISOLATED_MOTION_BEGIN",
                "LIMIT_CONTACT",
                "LIMIT_BACKOFF_CONFIRMED",
                "LIMIT_SCAN_COMPLETE",
                "ISOLATED_MOTION_END",
                "REFERENCE_NORMAL_COMPLETION_SIGNAL",
                "NO_DEPLOY_RUNTIME_CLEAN",
            ),
            target=SimpleNamespace(
                kind="body_limit_cycle",
                legs=(1,),
                acceptance_joints=(1,),
                primary_joint=1,
            ),
            environment_dict=lambda: {
                **unselected_guard_environment(),
                "CD1_LIMIT_BACKOFF_DISTANCE": "0.015",
                "CD1_TORQUE_GUARD_HARD_NM": "4.0",
            },
        )
        outcome = FactoryRunResult(
            exit_code=130,
            markers=contract.required_log_markers,
            reached_motion=True,
            reached_end=True,
            exclusive_ok=True,
            feedback_lost=False,
            output_summary="normal passive frame followed by owned SIGINT",
            joint_motion_stats=complete_joint_stats({(1, 1)}),
            sniffer_result_line_count=16,
            limit_contact_count=2,
            limit_backoff_confirmed_count=1,
            limit_scan_complete_hits=2,
        )

        ExistingFactoryReferenceAdapter._validate_operation_result(
            contract, outcome
        )

        missing_signal = FactoryRunResult(
            **{
                **outcome.__dict__,
                "exit_code": 124,
                "markers": tuple(
                    marker
                    for marker in outcome.markers
                    if marker != "REFERENCE_NORMAL_COMPLETION_SIGNAL"
                ),
            }
        )
        with self.assertRaisesRegex(RobotError, "exit=124"):
            ExistingFactoryReferenceAdapter._validate_operation_result(
                contract, missing_signal
            )

    def test_complete_markers_cannot_hide_target_pseudomotion(self) -> None:
        contract = SimpleNamespace(
            requested_cycles=1,
            required_log_markers=("ISOLATED_MOTION_BEGIN",),
            target=SimpleNamespace(
                kind="body_limit_cycle",
                legs=(1,),
                acceptance_joints=(1,),
            ),
            environment_dict=lambda: {
                **unselected_guard_environment(),
                "CD1_LIMIT_BACKOFF_DISTANCE": "0.015",
                "CD1_TORQUE_GUARD_HARD_NM": "4.0",
            },
        )
        outcome = FactoryRunResult(
            0,
            contract.required_log_markers,
            True,
            True,
            True,
            False,
            "markers complete but no motion",
            joint_motion_stats=complete_joint_stats(
                {(1, 1)}, target_range=0.002
            ),
            sniffer_result_line_count=16,
            limit_contact_count=2,
            limit_backoff_confirmed_count=1,
            limit_scan_complete_hits=2,
        )
        with self.assertRaisesRegex(
            RobotError,
            r"target_no_effective_motion=L1J1:0\.002000<0\.100000",
        ):
            ExistingFactoryReferenceAdapter._validate_operation_result(
                contract, outcome
            )

    def test_complete_target_motion_cannot_hide_unselected_sag(self) -> None:
        contract = SimpleNamespace(
            requested_cycles=1,
            required_log_markers=("ISOLATED_MOTION_BEGIN",),
            target=SimpleNamespace(
                kind="body_limit_cycle",
                legs=(1,),
                acceptance_joints=(1,),
            ),
            environment_dict=lambda: {
                **unselected_guard_environment(),
                "CD1_LIMIT_BACKOFF_DISTANCE": "0.015",
                "CD1_TORQUE_GUARD_HARD_NM": "4.0",
            },
        )
        rows = list(complete_joint_stats({(1, 1)}))
        rows = [
            (leg, joint, 0.05 if (leg, joint) == (2, 1) else travel, torque)
            for leg, joint, travel, torque in rows
        ]
        outcome = FactoryRunResult(
            0,
            contract.required_log_markers,
            True,
            True,
            True,
            False,
            "target moved but another leg sagged",
            joint_motion_stats=tuple(rows),
            sniffer_result_line_count=16,
            limit_contact_count=2,
            limit_backoff_confirmed_count=1,
            limit_scan_complete_hits=2,
        )
        with self.assertRaisesRegex(RobotError, "unselected_isolation_failed=L2J1"):
            ExistingFactoryReferenceAdapter._validate_operation_result(
                contract, outcome
            )

    def test_complete_markers_cannot_hide_a_shortened_limit_cycle(self) -> None:
        contract = SimpleNamespace(
            requested_cycles=3,
            required_log_markers=("LIMIT_SCAN_COMPLETE",),
            target=SimpleNamespace(
                kind="body_limit_cycle",
                legs=(1,),
                acceptance_joints=(1,),
            ),
            environment_dict=lambda: {
                **unselected_guard_environment(),
                "CD1_LIMIT_BACKOFF_DISTANCE": "0.015",
                "CD1_TORQUE_GUARD_HARD_NM": "4.0",
            },
        )
        outcome = FactoryRunResult(
            0,
            contract.required_log_markers,
            True,
            True,
            True,
            False,
            "only one of three cycles ran",
            joint_motion_stats=complete_joint_stats({(1, 1)}),
            sniffer_result_line_count=16,
            limit_contact_count=2,
            limit_backoff_confirmed_count=1,
            limit_scan_complete_hits=2,
        )
        with self.assertRaisesRegex(RobotError, "limit_contact_count_mismatch=2/6"):
            ExistingFactoryReferenceAdapter._validate_operation_result(
                contract, outcome
            )

    def test_external_feedback_rows_must_be_the_exact_sixteen_cd1_slots(self) -> None:
        contract = SimpleNamespace(
            requested_cycles=1,
            required_log_markers=("ISOLATED_MOTION_BEGIN",),
            target=SimpleNamespace(
                kind="body_limit_cycle",
                legs=(1,),
                acceptance_joints=(1,),
            ),
            environment_dict=lambda: {
                **unselected_guard_environment(),
                "CD1_LIMIT_BACKOFF_DISTANCE": "0.015",
                "CD1_TORQUE_GUARD_HARD_NM": "4.0",
            },
        )
        rows = list(complete_joint_stats({(1, 1)}))
        rows[-1] = (5, 4, 0.001, 1.0)
        outcome = FactoryRunResult(
            0,
            contract.required_log_markers,
            True,
            True,
            True,
            False,
            "sixteen rows but one invalid address",
            joint_motion_stats=tuple(rows),
            sniffer_result_line_count=16,
            limit_contact_count=2,
            limit_backoff_confirmed_count=1,
            limit_scan_complete_hits=2,
        )
        with self.assertRaisesRegex(RobotError, "unexpected=L5J4"):
            ExistingFactoryReferenceAdapter._validate_operation_result(
                contract, outcome
            )

    def test_unselected_peak_torque_is_checked_even_without_visible_sag(self) -> None:
        contract = SimpleNamespace(
            requested_cycles=1,
            required_log_markers=("LIMIT_SCAN_COMPLETE",),
            target=SimpleNamespace(
                kind="body_limit_cycle",
                legs=(1,),
                acceptance_joints=(1,),
            ),
            environment_dict=lambda: {
                **unselected_guard_environment(),
                "CD1_LIMIT_BACKOFF_DISTANCE": "0.015",
                "CD1_TORQUE_GUARD_HARD_NM": "4.0",
            },
        )
        rows = [
            (leg, joint, travel, 8.1 if (leg, joint) == (2, 4) else torque)
            for leg, joint, travel, torque in complete_joint_stats({(1, 1)})
        ]
        outcome = FactoryRunResult(
            0,
            contract.required_log_markers,
            True,
            True,
            True,
            False,
            "unselected wheel torque exceeded hard guard",
            joint_motion_stats=tuple(rows),
            sniffer_result_line_count=16,
            limit_contact_count=2,
            limit_backoff_confirmed_count=1,
            limit_scan_complete_hits=2,
        )
        with self.assertRaisesRegex(
            RobotError, "unselected_emergency_torque=L2J4"
        ):
            ExistingFactoryReferenceAdapter._validate_operation_result(
                contract, outcome
            )

    def test_duplicate_sniffer_rows_cannot_masquerade_as_clean_16_slots(self) -> None:
        contract = SimpleNamespace(
            requested_cycles=1,
            required_log_markers=("LIMIT_SCAN_COMPLETE",),
            target=SimpleNamespace(
                kind="body_limit_cycle",
                legs=(1,),
                acceptance_joints=(1,),
            ),
            environment_dict=lambda: {
                **unselected_guard_environment(),
                "CD1_LIMIT_BACKOFF_DISTANCE": "0.015",
                "CD1_TORQUE_GUARD_HARD_NM": "4.0",
            },
        )
        outcome = FactoryRunResult(
            0,
            contract.required_log_markers,
            True,
            True,
            True,
            False,
            "duplicate raw sniffer line",
            joint_motion_stats=complete_joint_stats({(1, 1)}),
            sniffer_result_line_count=17,
            sniffer_duplicate_slot_count=1,
            limit_contact_count=2,
            limit_backoff_confirmed_count=1,
            limit_scan_complete_hits=2,
        )
        with self.assertRaisesRegex(
            RobotError, "external_feedback_line_count=17/16.*duplicate_slots=1"
        ):
            ExistingFactoryReferenceAdapter._validate_operation_result(
                contract, outcome
            )

    def test_obstacle_reverse_cannot_replace_a_scheduled_wheel_reverse(self) -> None:
        contract = SimpleNamespace(
            requested_cycles=2,
            required_log_markers=("WHEEL_GROUP_RELEASE_CONFIRMED",),
            target=SimpleNamespace(
                kind="wheel_low_speed_cycle",
                legs=(1,),
                acceptance_joints=(4,),
            ),
            environment_dict=lambda: {
                **unselected_guard_environment(),
                "CD1_WHEEL_SPEED": "0.05",
                "CD1_WHEEL_EMERGENCY_TORQUE": "4.0",
            },
        )
        outcome = FactoryRunResult(
            0,
            contract.required_log_markers,
            True,
            True,
            True,
            False,
            "three scheduled requests but only two scheduled handoffs",
            joint_motion_stats=complete_joint_stats({(1, 4)}),
            sniffer_result_line_count=16,
            wheel_scheduled_reverse_count=3,
            wheel_completed_reverse_count=2,
        )
        with self.assertRaisesRegex(
            RobotError, "wheel_completed_reverse_count_insufficient=2/3"
        ):
            ExistingFactoryReferenceAdapter._validate_operation_result(
                contract, outcome
            )


if __name__ == "__main__":
    unittest.main()
