"""Segmented fatigue adapter for an already-installed immutable vendor route.

The adapter contains no deployment path.  It can become callable only when a
fresh CompatibilityProfile explicitly verifies every requested operation for
``factory_ecan_isolator``.  Current unverified CD1 profiles therefore remain
locked even though the complete PC-side execution path is installed.
"""
from __future__ import annotations

import math
import time
from typing import Any, Callable

from .compatibility import (
    FACTORY_ECAN_ROUTE,
    FATIGUE_RUNTIME_OPERATION,
    LIMIT_EXPLORATION_OPERATION,
    REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES,
    WHEEL_LOW_SPEED_OPERATION,
)
from .reference_runtime import (
    CLEAN_RESIDUAL_SENDER_STATES,
    DebugTraceRecorder,
    FatigueCheckpoint,
    FatiguePlan,
    LimitProbePlan,
    ReferenceOperationTarget,
    ReferenceSegmentContract,
    SegmentResult,
    WheelLowSpeedPlan,
    create_reference_segment_contracts,
    run_fatigue_session,
)
from .robot import FactoryRunResult, RobotConnection, RobotError


REFERENCE_OPERATION_TIMEOUT_MARGIN_SECONDS = 30.0


class ExistingFactoryReferenceAdapter:
    """Use the existing swing_leg_run + isolator route without remote writes."""

    route_name = FACTORY_ECAN_ROUTE
    verified_operations = frozenset(
        {
            FATIGUE_RUNTIME_OPERATION,
            LIMIT_EXPLORATION_OPERATION,
            WHEEL_LOW_SPEED_OPERATION,
        }
    )

    @staticmethod
    def _required_operations(
        limit_plan: LimitProbePlan | None,
        wheel_plan: WheelLowSpeedPlan | None,
    ) -> set[str]:
        result = {FATIGUE_RUNTIME_OPERATION}
        if limit_plan is not None:
            result.add(LIMIT_EXPLORATION_OPERATION)
        if wheel_plan is not None:
            result.add(WHEEL_LOW_SPEED_OPERATION)
        return result

    @classmethod
    def _profile_reason(
        cls,
        connection: RobotConnection,
        *,
        remote_dir: str,
        required_operations: set[str],
    ) -> tuple[str, Any]:
        profile = connection.refresh_reference_runtime_profile(remote_dir)
        if not profile.motion_allowed:
            return "compatibility_route_revoked=" + profile.block_reason, profile
        if profile.selected_motion_route != cls.route_name:
            return "compatibility_route_changed", profile
        assessment = profile.route(cls.route_name)
        if assessment is None or assessment.status != "supported":
            return "factory_route_not_supported", profile
        missing = sorted(required_operations - set(assessment.verified_operations))
        if missing:
            return "verified_operations_revoked=" + ",".join(missing), profile
        missing_capabilities = sorted(
            set(REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES)
            - set(profile.identity.capabilities)
        )
        if missing_capabilities:
            return (
                "reference_runtime_capabilities_missing="
                + ",".join(missing_capabilities)
            ), profile
        if profile.feedback_state != "healthy_16_of_16":
            return "feedback_state=" + profile.feedback_state, profile
        if (
            profile.residual_sender_state.strip().lower()
            not in CLEAN_RESIDUAL_SENDER_STATES
        ):
            return "residual_sender=" + profile.residual_sender_state, profile
        return "", profile

    @staticmethod
    def _profile_preflight(profile: Any) -> list[dict[str, object]]:
        """Build six route-specific checks from one freshly sampled profile.

        The generic UI preflight runs ROS checks on the identity SSH session and
        is therefore wrong for split-node CD1s whose ECAN owner is 103 while
        feedback lives on 106.  These checks consume the full cross-node probe
        that `_profile_reason` just refreshed and do not produce another remote
        command or accidentally assume ROS is local to the control node.
        """
        identity = profile.identity
        companion = profile.companion
        unique_nodes = [identity]
        if companion.host and companion.host != identity.host:
            unique_nodes.append(companion)
        capability_set = set(identity.capabilities)
        residual_state = profile.residual_sender_state.strip().lower()
        checks = [
            {
                "name": "identity_authenticated",
                "ok": bool(identity.reachable and identity.authenticated),
                "detail": f"host={identity.host or 'unverified'}",
            },
            {
                "name": "factory_artifacts_and_reference_capabilities",
                "ok": bool(
                    profile.factory_hashes_match
                    and profile.factory_capabilities_match
                    and set(REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES)
                    <= capability_set
                ),
                "detail": (
                    f"hashes={int(bool(profile.factory_hashes_match))} "
                    f"base_caps={int(bool(profile.factory_capabilities_match))} "
                    "reference_caps="
                    + str(
                        int(
                            set(REFERENCE_RUNTIME_ISOLATOR_CAPABILITIES)
                            <= capability_set
                        )
                    )
                ),
            },
            {
                "name": "identity_core_services_and_ecan",
                "ok": bool(
                    identity.services.get("motion_master.service") == "active"
                    and identity.services.get("robot_server.service") == "active"
                    and identity.ecan_link == "lower_up"
                ),
                "detail": (
                    f"motion_master={identity.services.get('motion_master.service', 'unknown')} "
                    f"robot_server={identity.services.get('robot_server.service', 'unknown')} "
                    f"ecan={identity.ecan_link}"
                ),
            },
            {
                "name": "cross_node_feedback_healthy",
                "ok": bool(
                    profile.feedback_state == "healthy_16_of_16"
                    and max(
                        identity.feedback_status_ok_count or 0,
                        companion.feedback_status_ok_count or 0,
                    ) == 16
                ),
                "detail": (
                    f"state={profile.feedback_state} "
                    f"identity_status={identity.feedback_status_ok_count} "
                    f"companion_status={companion.feedback_status_ok_count}"
                ),
            },
            {
                "name": "cross_node_resource_headroom",
                "ok": all(
                    node.cpu_idle_percent is not None
                    and node.cpu_idle_percent >= 25.0
                    and node.memory_available_mb is not None
                    and node.memory_available_mb >= 2048
                    for node in unique_nodes
                ),
                "detail": ";".join(
                    f"{node.host}:idle={node.cpu_idle_percent},mem={node.memory_available_mb}"
                    for node in unique_nodes
                ),
            },
            {
                "name": "sender_channel_clear",
                "ok": bool(
                    not identity.conflicts
                    and not companion.conflicts
                    and residual_state in CLEAN_RESIDUAL_SENDER_STATES
                ),
                "detail": (
                    f"identity_conflicts={len(identity.conflicts)} "
                    f"companion_conflicts={len(companion.conflicts)} "
                    f"residual={profile.residual_sender_state or 'none'}; "
                    "shared lock is acquired atomically by the launcher"
                ),
            },
        ]
        return checks

    @classmethod
    def _profile_trace_evidence(cls, profile: Any) -> dict[str, object]:
        """Retain route provenance needed to diagnose a later long-run stop."""
        identity = profile.identity
        companion = profile.companion
        assessment = profile.route(cls.route_name)
        return {
            "schema_version": getattr(profile, "schema_version", None),
            "generated_at": getattr(profile, "generated_at", ""),
            "device_class": getattr(profile, "device_class", ""),
            "model_evidence": getattr(profile, "model_evidence", ""),
            "selected_motion_route": profile.selected_motion_route,
            "route_status": getattr(assessment, "status", "missing"),
            "verified_operations": tuple(
                getattr(assessment, "verified_operations", ())
            ),
            "factory_hashes_match": bool(profile.factory_hashes_match),
            "factory_capabilities_match": bool(
                profile.factory_capabilities_match
            ),
            "identity_host": getattr(identity, "host", ""),
            "identity_file_hashes": dict(
                getattr(identity, "file_hashes", {})
            ),
            "identity_capabilities": tuple(
                getattr(identity, "capabilities", ())
            ),
            "identity_services": dict(getattr(identity, "services", {})),
            "identity_ecan_link": getattr(identity, "ecan_link", ""),
            "identity_health_alerts": tuple(
                getattr(identity, "health_alerts", ())
            ),
            "companion_host": getattr(companion, "host", ""),
            "feedback_state": profile.feedback_state,
            "residual_sender_state": profile.residual_sender_state,
            "shared_motion_lock_state": profile.shared_motion_lock_state,
        }

    def start(
        self,
        connection: RobotConnection,
        *,
        remote_dir: str,
        fatigue_plan: FatiguePlan,
        limit_plan: LimitProbePlan | None,
        wheel_plan: WheelLowSpeedPlan | None,
        operation_schedule: tuple[ReferenceOperationTarget, ...],
        parameters: dict[str, Any],
        sudo_password: str,
        trace: DebugTraceRecorder,
        cancel_requested: Callable[[], bool],
    ) -> None:
        required_operations = self._required_operations(limit_plan, wheel_plan)
        pending_results: dict[int, SegmentResult] = {}

        def pre_segment_check(index: int, cycles: int) -> str:
            if cancel_requested():
                return "operator_cancel_requested"
            reason, profile = self._profile_reason(
                connection,
                remote_dir=remote_dir,
                required_operations=required_operations,
            )
            if reason:
                return reason
            checks = self._profile_preflight(profile)
            failed = [
                str(item.get("name", "unknown"))
                for item in checks
                if not bool(item.get("ok"))
            ]
            if failed:
                return "device_preflight_failed=" + ",".join(failed)
            temperature = connection.reference_temperature(
                maximum_age_seconds=15.0
            )
            if temperature is None:
                return "temperature_checkpoint_unavailable_or_stale"
            if temperature > fatigue_plan.temperature_limit_celsius:
                return (
                    f"temperature_limit_exceeded max={temperature:.1f} "
                    f"limit={fatigue_plan.temperature_limit_celsius:.1f}"
                )
            trace.record(
                "runtime.segment_preflight_passed",
                segment_index=index,
                requested_cycles=cycles,
                route=profile.selected_motion_route,
                feedback_state=profile.feedback_state,
                temperature_max_celsius=temperature,
                residual_sender_state=profile.residual_sender_state,
                shared_motion_lock_state=profile.shared_motion_lock_state,
                preflight_checks=checks,
                profile_evidence=self._profile_trace_evidence(profile),
                remote_write=0,
            )
            return ""

        def start_segment(index: int, cycles: int, deadline: float) -> None:
            contracts = create_reference_segment_contracts(
                fatigue_plan,
                limit_plan,
                wheel_plan,
                segment_index=index,
                requested_cycles=cycles,
            )
            if tuple(contract.target for contract in contracts) != operation_schedule:
                raise RobotError("segment contracts changed after runtime authorization")
            summaries: list[str] = []
            latest_profile: Any | None = None
            latest_temperature: float | None = None
            for contract in contracts:
                if cancel_requested():
                    raise RobotError("operator_cancel_requested")
                connection.start_reference_factory_segment(
                    contract,
                    parameters,
                    remote_dir=remote_dir,
                    sudo_password=sudo_password,
                    trace=trace,
                )
                timeout_margin = REFERENCE_OPERATION_TIMEOUT_MARGIN_SECONDS
                if contract.target.kind == "wheel_low_speed_cycle":
                    environment = contract.environment_dict()
                    timeout_margin += (
                        float(environment["CD1_WHEEL_SPEED"])
                        / float(environment["CD1_WHEEL_ACCELERATION"])
                        + float(environment["CD1_WHEEL_STOP_CONFIRM_SECONDS"])
                        + 5.0
                    )
                operation_deadline = min(
                    deadline,
                    time.monotonic()
                    + contract.maximum_seconds
                    + timeout_margin,
                )
                outcome = connection.wait_reference_factory_segment(
                    deadline_monotonic=operation_deadline,
                    cancel_requested=cancel_requested,
                    temperature_limit_celsius=(
                        fatigue_plan.temperature_limit_celsius
                    ),
                )
                evidence = {
                    "segment_index": index,
                    "operation_index": contract.operation_index,
                    "target": contract.target.to_dict(),
                    "result": outcome.output_summary,
                    "target_position_range_rad": outcome.target_position_range_rad,
                    "target_peak_torque_nm": outcome.target_peak_torque_nm,
                    "target_min_position_range_rad": (
                        outcome.target_min_position_range_rad
                    ),
                    "target_feedback_complete": outcome.target_feedback_complete,
                    "unselected_max_position_range_rad": (
                        outcome.unselected_max_position_range_rad
                    ),
                    "unselected_max_position_joint": (
                        outcome.unselected_max_position_joint
                    ),
                    "joint_motion_stats": outcome.joint_motion_stats,
                    "limit_contact_count": outcome.limit_contact_count,
                    "limit_backoff_confirmed_count": (
                        outcome.limit_backoff_confirmed_count
                    ),
                    "limit_scan_complete_hits": (
                        outcome.limit_scan_complete_hits
                    ),
                    "wheel_scheduled_reverse_count": (
                        outcome.wheel_scheduled_reverse_count
                    ),
                    "wheel_completed_reverse_count": (
                        outcome.wheel_completed_reverse_count
                    ),
                    "observed_markers": outcome.markers,
                    "feedback_lost": outcome.feedback_lost,
                    "exclusive_ok": outcome.exclusive_ok,
                }
                trace.record("runtime.contract_observed", **evidence)
                try:
                    self._validate_operation_result(contract, outcome)
                except RobotError as exc:
                    trace.record(
                        "runtime.contract_rejected",
                        **evidence,
                        reason=str(exc),
                    )
                    raise
                summaries.append(
                    f"operation={contract.operation_index} {outcome.output_summary}"
                )
                trace.record(
                    "runtime.contract_finished",
                    **evidence,
                    validation="accepted",
                )
                # Every operation is bracketed by a full profile refresh.  A
                # multi-leg segment can contain many sequential vendor runs;
                # never carry one early health sample across all of them.
                reason, profile = self._profile_reason(
                    connection,
                    remote_dir=remote_dir,
                    required_operations=required_operations,
                )
                checks = self._profile_preflight(profile)
                failed = [
                    str(item.get("name", "unknown"))
                    for item in checks
                    if not bool(item.get("ok"))
                ]
                if reason or failed:
                    detail = reason or (
                        "operation_postflight_failed=" + ",".join(failed)
                    )
                    raise RobotError(detail)
                temperature = connection.reference_temperature(
                    maximum_age_seconds=15.0
                )
                if temperature is None:
                    raise RobotError(
                        "operation_postflight_temperature_unavailable_or_stale"
                    )
                if temperature > fatigue_plan.temperature_limit_celsius:
                    raise RobotError(
                        f"operation_postflight_temperature_limit_exceeded "
                        f"max={temperature:.1f} "
                        f"limit={fatigue_plan.temperature_limit_celsius:.1f}"
                    )
                trace.record(
                    "runtime.contract_postflight_passed",
                    segment_index=index,
                    operation_index=contract.operation_index,
                    route=profile.selected_motion_route,
                    feedback_state=profile.feedback_state,
                    temperature_max_celsius=temperature,
                    residual_sender_state=profile.residual_sender_state,
                    shared_motion_lock_state=profile.shared_motion_lock_state,
                    preflight_checks=checks,
                    profile_evidence=self._profile_trace_evidence(profile),
                    remote_write=0,
                )
                latest_profile = profile
                latest_temperature = temperature

            if latest_profile is None or latest_temperature is None:
                raise RobotError("segment completed without a postflight profile")
            profile = latest_profile
            temperature = latest_temperature
            status_ok_count = max(
                profile.identity.feedback_status_ok_count or 0,
                profile.companion.feedback_status_ok_count or 0,
            )
            pending_results[index] = SegmentResult(
                completed_cycles=cycles,
                checkpoint=FatigueCheckpoint(
                    segment_index=index,
                    completed_cycles=cycles,
                    feedback_fresh=(
                        profile.feedback_state == "healthy_16_of_16"
                    ),
                    status_ok_count=status_ok_count,
                    temperature_max_celsius=temperature,
                    route_still_allowed=not bool(reason),
                    residual_sender_state=profile.residual_sender_state,
                    note=reason,
                ),
                cleanup_confirmed=True,
                output_summary=" | ".join(summaries) + " | postcheck=clean",
            )

        def await_segment(index: int, _cycles: int, _deadline: float) -> SegmentResult:
            try:
                return pending_results.pop(index)
            except KeyError as exc:
                raise RobotError("segment executor returned no result") from exc

        def emergency_stop(reason: str) -> None:
            # Diagnostics are subordinate to physical cleanup.  A full or
            # damaged PC log volume must never skip the exact remote stop.
            try:
                trace.record("runtime.emergency_cleanup_started", reason=reason)
            except Exception:
                pass
            output = connection.stop_reference_factory_segment(
                remote_dir, sudo_password
            )
            try:
                trace.record(
                    "runtime.emergency_cleanup_finished",
                    reason=reason,
                    output=output,
                )
            except Exception:
                pass

        session = run_fatigue_session(
            fatigue_plan,
            pre_segment_check=pre_segment_check,
            start_segment=start_segment,
            await_segment=await_segment,
            emergency_stop=emergency_stop,
            trace=trace,
            cancel_requested=cancel_requested,
        )
        if session.state != "complete":
            raise RobotError(
                f"reference fatigue session ended state={session.state} "
                f"reason={session.stop_reason}"
            )

    @staticmethod
    def _validate_operation_result(
        contract: ReferenceSegmentContract,
        outcome: FactoryRunResult,
    ) -> None:
        """Require controller markers *and* complete external isolation proof.

        Internal state-machine markers are necessary but cannot distinguish a
        real target move from pseudo-motion or passive sag elsewhere.  The
        independently started raw sniffer must therefore report all 16 slots;
        every accepted target must move by a conservative minimum, remain
        below its emergency torque, and every non-target slot must stay within
        a small noise/passive-motion envelope.
        """
        missing = sorted(
            set(contract.required_log_markers) - set(outcome.markers)
        )
        reasons: list[str] = []
        normal_completion_signal = (
            "REFERENCE_NORMAL_COMPLETION_SIGNAL" in set(outcome.markers)
        )
        acceptable_exit = outcome.exit_code == 0 or (
            outcome.exit_code in {124, 130} and normal_completion_signal
        )
        if not acceptable_exit:
            reasons.append(f"exit={outcome.exit_code}")
        if not outcome.reached_motion:
            reasons.append("motion_begin_missing")
        if not outcome.reached_end:
            reasons.append("motion_end_missing")
        if not outcome.exclusive_ok:
            reasons.append("exclusive_cleanup_unconfirmed")
        if outcome.feedback_lost:
            reasons.append("feedback_lost")
        if missing:
            reasons.append("markers_missing=" + ",".join(missing))
        stats: dict[tuple[int, int], tuple[float, float]] = {}
        tuple_duplicate_slots = 0
        malformed_rows = 0
        for row in outcome.joint_motion_stats:
            try:
                leg, joint, position_range, peak_torque = row
                key = (int(leg), int(joint))
                values = (float(position_range), float(peak_torque))
            except (TypeError, ValueError):
                malformed_rows += 1
                continue
            if key in stats:
                tuple_duplicate_slots += 1
            stats[key] = values
        if malformed_rows:
            reasons.append(f"external_feedback_malformed_rows={malformed_rows}")
        if outcome.sniffer_result_line_count != 16:
            reasons.append(
                "external_feedback_line_count="
                f"{outcome.sniffer_result_line_count}/16"
            )
        duplicate_slots = (
            int(outcome.sniffer_duplicate_slot_count) + tuple_duplicate_slots
        )
        if duplicate_slots:
            reasons.append(f"external_feedback_duplicate_slots={duplicate_slots}")
        complete_slot_set = {
            (leg, joint) for leg in range(1, 5) for joint in range(1, 5)
        }
        observed_slots = set(stats)
        if observed_slots != complete_slot_set:
            missing_slots = sorted(complete_slot_set - observed_slots)
            unexpected_slots = sorted(observed_slots - complete_slot_set)
            detail = f"external_feedback_incomplete={len(observed_slots & complete_slot_set)}/16"
            if missing_slots:
                detail += ":missing=" + ",".join(
                    f"L{leg}J{joint}" for leg, joint in missing_slots
                )
            if unexpected_slots:
                detail += ":unexpected=" + ",".join(
                    f"L{leg}J{joint}" for leg, joint in unexpected_slots
                )
            reasons.append(detail)
        expected_targets = {
            (leg, joint)
            for leg in contract.target.legs
            for joint in contract.target.acceptance_joints
        }
        missing_targets = sorted(expected_targets - set(stats))
        if missing_targets:
            reasons.append(
                "target_feedback_missing="
                + ",".join(f"L{leg}J{joint}" for leg, joint in missing_targets)
            )
        environment = contract.environment_dict()
        if contract.target.kind == "body_limit_cycle":
            backoff = float(environment["CD1_LIMIT_BACKOFF_DISTANCE"])
            planned_half_travel = float(
                environment[
                    "CD1_J1_LIMIT_MAX_TRAVEL"
                    if getattr(contract.target, "primary_joint", 1) == 1
                    else "CD1_J23_LIMIT_MAX_TRAVEL"
                ]
            )
            # Markers prove controller state, not physical motion.  Require
            # independent feedback to span at least one planned half-travel,
            # capped at the established 0.30 rad acceptance threshold.  The
            # backoff floor prevents tiny plans from accepting noise.
            minimum_target_range = max(
                backoff * 2.0,
                min(0.30, max(0.05, planned_half_travel)),
            )
            emergency_torque = float(environment["CD1_TORQUE_GUARD_HARD_NM"])
            expected_contacts = int(contract.requested_cycles) * 2
            expected_backoffs = expected_contacts - 1
            if outcome.limit_contact_count != expected_contacts:
                reasons.append(
                    "limit_contact_count_mismatch="
                    f"{outcome.limit_contact_count}/{expected_contacts}"
                )
            if outcome.limit_backoff_confirmed_count != expected_backoffs:
                reasons.append(
                    "limit_backoff_count_mismatch="
                    f"{outcome.limit_backoff_confirmed_count}/{expected_backoffs}"
                )
            if outcome.limit_scan_complete_hits != expected_contacts:
                reasons.append(
                    "limit_complete_hits_mismatch="
                    f"{outcome.limit_scan_complete_hits}/{expected_contacts}"
                )
        elif contract.target.kind == "wheel_low_speed_cycle":
            speed = float(environment["CD1_WHEEL_SPEED"])
            minimum_target_range = max(0.005, min(0.02, speed * 0.5))
            emergency_torque = float(environment["CD1_WHEEL_EMERGENCY_TORQUE"])
            expected_scheduled_reverses = int(contract.requested_cycles) * 2 - 1
            if outcome.wheel_scheduled_reverse_count != expected_scheduled_reverses:
                reasons.append(
                    "wheel_scheduled_reverse_count_mismatch="
                    f"{outcome.wheel_scheduled_reverse_count}/"
                    f"{expected_scheduled_reverses}"
                )
            if outcome.wheel_completed_reverse_count < expected_scheduled_reverses:
                reasons.append(
                    "wheel_completed_reverse_count_insufficient="
                    f"{outcome.wheel_completed_reverse_count}/"
                    f"{expected_scheduled_reverses}"
                )
        else:
            reasons.append(f"unsupported_target_kind={contract.target.kind}")
            minimum_target_range = math.inf
            emergency_torque = 0.0
        for key in sorted(expected_targets & set(stats)):
            position_range, peak_torque = stats[key]
            label = f"L{key[0]}J{key[1]}"
            if (
                not math.isfinite(position_range)
                or not math.isfinite(peak_torque)
                or position_range < 0.0
                or peak_torque < 0.0
            ):
                reasons.append(f"target_feedback_non_finite_or_negative={label}")
                continue
            if position_range < minimum_target_range:
                reasons.append(
                    f"target_no_effective_motion={label}:"
                    f"{position_range:.6f}<{minimum_target_range:.6f}"
                )
            if peak_torque >= emergency_torque:
                reasons.append(
                    f"target_emergency_torque={label}:"
                    f"{peak_torque:.6f}>={emergency_torque:.6f}"
                )
        for key, (position_range, peak_torque) in sorted(stats.items()):
            if key in expected_targets:
                continue
            label = f"L{key[0]}J{key[1]}"
            if (
                not math.isfinite(position_range)
                or not math.isfinite(peak_torque)
                or position_range < 0.0
                or peak_torque < 0.0
            ):
                reasons.append(f"unselected_feedback_non_finite_or_negative={label}")
                continue
            configured_excursion_limit = float(
                environment["CD1_UNSELECTED_HOLD_MAX_EXCURSION"]
            )
            isolation_limit = min(
                configured_excursion_limit,
                0.006 if key[1] == 4 else 0.010,
            )
            if position_range > isolation_limit:
                reasons.append(
                    f"unselected_isolation_failed={label}:"
                    f"{position_range:.6f}>{isolation_limit:.6f}"
                )
            unselected_torque_limit = float(
                environment[
                    "CD1_UNSELECTED_HOLD_WHEEL_HARD_NM"
                    if key[1] == 4
                    else "CD1_UNSELECTED_HOLD_BODY_HARD_NM"
                ]
            )
            if peak_torque >= unselected_torque_limit:
                reasons.append(
                    f"unselected_emergency_torque={label}:"
                    f"{peak_torque:.6f}>={unselected_torque_limit:.6f}"
                )
        if reasons:
            raise RobotError(
                "reference operation failed closed: " + ";".join(reasons)
            )
