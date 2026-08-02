"""PC-side planning and diagnostics for the immutable vendor reference package.

This module deliberately does *not* open an SSH session or generate a motion
command.  It turns an operator selection into a bounded, inspectable run plan
which a separately verified motion route may execute later.  Keeping the plan
on the PC means that an unverified CD1 can never become movable merely because
the GUI has a selection or an old package is present on the robot.
"""
from __future__ import annotations

import hashlib
import json
import math
import re
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping
from uuid import uuid4

from .archive import ArchiveError, inspect_archive


REFERENCE_BINARY_SHA256 = "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d"
REFERENCE_INI_KEYS = ("kp", "kd", "kp1", "kd1", "swing_freq", "hipx_pos_list", "enable_legs_mask")
REFERENCE_SCOPE = "whole_leg_hipx_only"
AUTO_ZERO_PROGRAM = "AutoSetHome2"


class ReferenceRuntimeError(ValueError):
    """Raised before an unsafe or ambiguous plan can be created."""


@dataclass(frozen=True)
class ReferencePackageEvidence:
    archive: str
    archive_sha256: str
    binary_sha256: str
    architecture: str
    defaults: dict[str, str]
    scope: str = REFERENCE_SCOPE

    @property
    def is_expected_vendor_reference(self) -> bool:
        return self.binary_sha256 == REFERENCE_BINARY_SHA256


@dataclass(frozen=True)
class AutoZeroPolicy:
    """Document the real AutoSetHome2 boundary without creating a launcher."""

    program_name: str = AUTO_ZERO_PROGRAM
    whole_robot_only: bool = True
    automatic_execution: bool = False
    automatic_limit_zeroing: bool = False
    requires_explicit_operator_approval: bool = True
    requires_robot_unloaded: bool = True
    requires_no_motion_sender: bool = True
    requires_pre_and_post_feedback_capture: bool = True

    def blockers(self) -> tuple[str, ...]:
        return (
            "AutoSetHome2 is a whole-robot calibration action, not a per-joint limit action.",
            "It is never run automatically after a limit contact, fault, reconnect, or fatigue segment.",
            "A later live invocation requires an explicit, separately audited operator workflow.",
        )


@dataclass(frozen=True)
class AutoZeroLogEvidence:
    """Read-only interpretation of an already captured AutoSetHome2 log."""

    states: tuple[str, ...]
    transitions: tuple[str, ...]
    terminal_state: str
    failure_markers: tuple[str, ...]

    @property
    def completed_cleanly(self) -> bool:
        return bool(self.terminal_state) and not self.failure_markers


_AUTO_ZERO_STATE = re.compile(
    r"(?:State\s+(?:ENTER|EXIT|TRANSITION)\s*:\s*\[?)([A-Za-z0-9_-]+)",
    re.IGNORECASE,
)
_AUTO_ZERO_FAILURE = re.compile(
    r"\b(?:fatal|fault|timeout|critical|emergency|failed?|abort(?:ed)?)\b",
    re.IGNORECASE,
)


def parse_auto_zero_log(text: str) -> AutoZeroLogEvidence:
    """Parse captured text only; this function never starts AutoSetHome2.

    The original tool's useful contribution to this project is its observable
    state progression.  Its whole-robot motion must remain outside the normal
    joint/fatigue workflow, so an operator may attach an old log for diagnosis
    without turning log parsing into a hidden control path.
    """
    states = tuple(match.group(1).lower() for match in _AUTO_ZERO_STATE.finditer(text))
    transitions = tuple(
        line.strip()
        for line in text.splitlines()
        if "state transition" in line.lower()
    )
    failures = tuple(match.group(0).lower() for match in _AUTO_ZERO_FAILURE.finditer(text))
    terminal = states[-1] if states else ""
    return AutoZeroLogEvidence(
        states=states,
        transitions=transitions,
        terminal_state=terminal,
        failure_markers=failures,
    )


@dataclass(frozen=True)
class MotionSelection:
    legs: tuple[int, ...]
    joints: tuple[int, ...]

    @property
    def mode(self) -> str:
        if len(self.legs) > 1:
            return "multi_leg"
        if len(self.joints) > 1:
            return "multi_joint"
        return "single_joint"

    @property
    def label(self) -> str:
        return f"{self.mode}: legs={','.join(map(str, self.legs))} joints={','.join(map(str, self.joints))}"


@dataclass(frozen=True)
class WheelLowSpeedPlan:
    """PC-side contract for the J4 feedback-clamped position-ramp route."""

    legs: tuple[int, ...]
    target_speed_rad_s: float
    acceleration_rad_s2: float
    maximum_position_lead_rad: float
    feedback_timeout_seconds: float
    execution_allowed: bool
    blocked_reason: str

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def create_wheel_low_speed_plan(
    *,
    legs: Any,
    target_speed_rad_s: Any,
    acceleration_rad_s2: Any = 0.03,
    maximum_position_lead_rad: Any = 0.05,
    feedback_timeout_seconds: Any = 0.75,
    route_motion_allowed: bool = False,
    route_name: str = "none",
    wheel_route_verified: bool = False,
) -> WheelLowSpeedPlan:
    """Validate a human-selected low J4 speed without producing a command."""
    selected_legs = _normalise_ids(legs, name="legs")
    try:
        speed = float(target_speed_rad_s)
        acceleration = float(acceleration_rad_s2)
        lead = float(maximum_position_lead_rad)
        timeout = float(feedback_timeout_seconds)
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError("wheel low-speed values must be numeric") from exc
    limits = (
        ("target_speed_rad_s", speed, 0.01, 0.25),
        ("acceleration_rad_s2", acceleration, 0.005, 0.20),
        ("maximum_position_lead_rad", lead, 0.005, 0.10),
        ("feedback_timeout_seconds", timeout, 0.10, 5.0),
    )
    for name, value, lower, upper in limits:
        if not math.isfinite(value) or not lower <= value <= upper:
            raise ReferenceRuntimeError(f"{name} must be between {lower:g} and {upper:g}")
    allowed = (
        bool(route_motion_allowed)
        and route_name not in {"", "none"}
        and bool(wheel_route_verified)
    )
    reason = ""
    if not allowed:
        reason = f"verified low-speed J4 route required; route={route_name or 'none'}"
        if route_motion_allowed and not wheel_route_verified:
            reason += "; wheel route has not been live-verified"
    return WheelLowSpeedPlan(
        legs=selected_legs,
        target_speed_rad_s=speed,
        acceleration_rad_s2=acceleration,
        maximum_position_lead_rad=lead,
        feedback_timeout_seconds=timeout,
        execution_allowed=allowed,
        blocked_reason=reason,
    )


@dataclass(frozen=True)
class FatiguePlan:
    run_id: str
    selection: MotionSelection
    requested_cycles: int
    segment_cycles: int
    segment_count: int
    estimated_seconds: float
    pause_seconds: float
    max_hours: float
    temperature_limit_celsius: float
    requires_live_route: bool
    execution_allowed: bool
    blocked_reason: str
    reference: ReferencePackageEvidence
    auto_zero_policy: AutoZeroPolicy = field(default_factory=AutoZeroPolicy)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class FatigueCheckpoint:
    segment_index: int
    completed_cycles: int
    feedback_fresh: bool
    status_ok_count: int
    temperature_max_celsius: float | None
    route_still_allowed: bool
    residual_sender_state: str
    note: str = ""


@dataclass(frozen=True)
class SegmentResult:
    """The sole input a hardware-specific segment adapter returns to the PC."""

    completed_cycles: int
    checkpoint: FatigueCheckpoint
    cleanup_confirmed: bool
    output_summary: str = ""


def run_fatigue_session(
    plan: FatiguePlan,
    *,
    start_segment: Callable[[int, int], None],
    await_segment: Callable[[int, int], SegmentResult],
    emergency_stop: Callable[[str], None],
    trace: "DebugTraceRecorder | None" = None,
    pause: Callable[[float], None] | None = None,
) -> FatigueSession:
    """Run a verified adapter through the PC-side segmented safety contract.

    This generic runner deliberately does not know SSH, ROS, ECAN, or a
    package-specific command line.  A route adapter must supply its own start,
    observation and cleanup implementation.  The runner owns the sequencing
    and error contract so every route receives the same fail-closed long-run
    behavior and structured diagnostics.
    """
    session = FatigueSession(plan)
    session.arm()
    if trace is not None:
        trace.record("session.armed", plan=plan.to_dict())

    def request_emergency_stop(reason: str) -> str:
        """Return an augmented reason instead of losing a stop failure."""
        try:
            emergency_stop(reason)
        except Exception as exc:
            augmented = f"{reason}; emergency_stop_exception={exc.__class__.__name__}"
            if trace is not None:
                trace.record("emergency_stop.failed", reason=augmented)
            return augmented
        if trace is not None:
            trace.record("emergency_stop.requested", reason=reason)
        return reason

    while True:
        segment_cycles = session.begin_segment()
        if segment_cycles == 0:
            break
        index = session.current_segment
        if trace is not None:
            trace.record(
                "segment.start_requested",
                segment_index=index,
                requested_cycles=segment_cycles,
                completed_cycles=session.completed_cycles,
            )
        try:
            start_segment(index, segment_cycles)
            result = await_segment(index, segment_cycles)
        except Exception as exc:
            reason = f"adapter_exception={exc.__class__.__name__}"
            session.abort(request_emergency_stop(reason))
            if trace is not None:
                trace.record("session.aborted", reason=reason)
            return session
        if not result.cleanup_confirmed:
            reason = "segment_cleanup_unconfirmed"
            session.abort(request_emergency_stop(reason))
            if trace is not None:
                trace.record(
                    "segment.cleanup_failed",
                    segment_index=index,
                    output_summary=result.output_summary,
                )
            return session
        healthy = session.finish_segment(result.completed_cycles, result.checkpoint)
        if trace is not None:
            trace.record(
                "segment.finished",
                segment_index=index,
                completed_cycles=result.completed_cycles,
                session_state=session.state,
                stop_reason=session.stop_reason,
                checkpoint=asdict(result.checkpoint),
                output_summary=result.output_summary,
            )
        if not healthy:
            session.stop_reason = request_emergency_stop(session.stop_reason)
            if trace is not None:
                trace.record("session.blocked", reason=session.stop_reason)
            return session
        if session.state == "complete":
            if trace is not None:
                trace.record("session.complete", completed_cycles=session.completed_cycles)
            return session
        if plan.pause_seconds and pause is not None:
            if trace is not None:
                trace.record("segment.pause", seconds=plan.pause_seconds)
            pause(plan.pause_seconds)


@dataclass(frozen=True)
class LimitProbePlan:
    """A per-selected-joint approach/confirm/backoff/return contract.

    This is derived from the useful state-machine shape of the vendor homing
    logs.  It is not AutoSetHome2, does not zero a joint, and does not create a
    remote command.
    """

    selection: MotionSelection
    approach_speed: float
    approach_acceleration: float
    settle_seconds: float
    maximum_travel: float
    torque_confirm_nm: float
    torque_rise_nm: float
    stall_speed: float
    tracking_error: float
    backoff_distance: float
    feedback_timeout_seconds: float
    contact_confirmation_samples: int
    emergency_torque_nm: float
    maximum_reverse_cycles: int
    execution_allowed: bool
    blocked_reason: str
    auto_zero_policy: AutoZeroPolicy = field(default_factory=AutoZeroPolicy)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class LimitObservation:
    leg: int
    joint: int
    feedback_age_seconds: float
    position: float
    velocity: float
    torque: float
    tracking_error: float


@dataclass(frozen=True)
class LimitAction:
    """One PC-side decision for a selected joint; never a transport command.

    A confirmed contact does not mean "stop forever".  A verified hardware
    adapter must first reverse by ``backoff_distance`` and may then continue
    its exploration in the new direction.  Stale feedback, excessive torque,
    or a failed backoff are the deliberately smaller set of hard-stop cases.
    """

    kind: str
    leg: int
    joint: int
    reason: str
    reverse_distance: float = 0.0
    next_direction: int = 0
    continue_after_backoff: bool = False


@dataclass
class _LimitAxisState:
    direction: int = 1
    candidate_samples: int = 0
    reverse_cycles: int = 0
    awaiting_backoff_confirmation: bool = False
    blocked: bool = False
    torque_baseline_nm: float = 0.0


class LimitExplorationSession:
    """Per-axis torque-resistance confirmer for J1/J2/J3 exploration.

    This PC-only state machine deliberately requires *several* matching
    samples: elevated torque, a nearly stalled joint, and meaningful tracking
    error.  That reduces false positives from a transient torque spike while
    still detecting a physical limit or an obstacle.  It is agnostic to the
    source of resistance: both are handled by a bounded reverse/backoff and
    an optional continued search in the opposite direction.
    """

    def __init__(
        self,
        plan: LimitProbePlan,
        *,
        start_positions: Mapping[tuple[int, int], float],
        start_torques: Mapping[tuple[int, int], float],
        trace: "DebugTraceRecorder | None" = None,
    ) -> None:
        if not plan.execution_allowed:
            raise ReferenceRuntimeError(plan.blocked_reason or "limit route is not allowed")
        self.plan = plan
        self.start_positions = {
            (int(leg), int(joint)): float(position)
            for (leg, joint), position in start_positions.items()
        }
        expected = {
            (leg, joint) for leg in plan.selection.legs for joint in plan.selection.joints
        }
        if set(self.start_positions) != expected or not all(
            math.isfinite(position) for position in self.start_positions.values()
        ):
            raise ReferenceRuntimeError("fresh finite start position is required for every selected axis")
        self.start_torques = {
            (int(leg), int(joint)): abs(float(torque))
            for (leg, joint), torque in start_torques.items()
        }
        if set(self.start_torques) != expected or not all(
            math.isfinite(torque) for torque in self.start_torques.values()
        ):
            raise ReferenceRuntimeError("fresh finite start torque is required for every selected axis")
        self.trace = trace
        self._axes = {
            axis: _LimitAxisState(torque_baseline_nm=self.start_torques[axis])
            for axis in expected
        }

    def observe(self, observation: LimitObservation) -> LimitAction:
        """Classify one feedback sample and retain independent axis state."""
        if self.trace is not None:
            self.trace.record(
                "limit.observation",
                leg=observation.leg,
                joint=observation.joint,
                feedback_age_seconds=observation.feedback_age_seconds,
                position=observation.position,
                velocity=observation.velocity,
                torque=observation.torque,
                tracking_error=observation.tracking_error,
            )
        basic = evaluate_limit_observation(self.plan, observation)
        axis = (observation.leg, observation.joint)
        if axis not in self._axes:
            return self._stop(observation, "unselected_joint_feedback")
        state = self._axes[axis]
        if state.blocked:
            return self._stop(observation, "axis_already_blocked")
        if state.awaiting_backoff_confirmation:
            state.blocked = True
            return self._stop(observation, "backoff_confirmation_missing")
        if basic in {"feedback_stale", "feedback_non_finite", "unselected_joint_feedback"}:
            state.blocked = True
            return self._stop(observation, basic)
        if abs(observation.torque) >= self.plan.emergency_torque_nm:
            state.blocked = True
            return self._stop(observation, "emergency_torque_exceeded")
        torque_magnitude = abs(observation.torque)
        torque_rise = abs(torque_magnitude - state.torque_baseline_nm)
        if basic != "limit_contact_confirmed_backoff_required" or torque_rise < self.plan.torque_rise_nm:
            state.candidate_samples = 0
            # A slow baseline follows normal gravity/load variation but not an
            # abrupt resistance spike.  The current sample is already known
            # to be finite because evaluate_limit_observation checked it.
            state.torque_baseline_nm = 0.9 * state.torque_baseline_nm + 0.1 * torque_magnitude
            return self._record(
                LimitAction(
                    "approach_continue",
                    *axis,
                    reason=(
                        "torque_rise_below_threshold"
                        if basic == "limit_contact_confirmed_backoff_required"
                        else "resistance_not_confirmed"
                    ),
                    next_direction=state.direction,
                )
            )
        state.candidate_samples += 1
        if state.candidate_samples < self.plan.contact_confirmation_samples:
            return self._record(
                LimitAction(
                    "contact_candidate_continue_slowly",
                    *axis,
                    reason=f"multi_signal_candidate sample={state.candidate_samples}/{self.plan.contact_confirmation_samples}",
                    next_direction=state.direction,
                )
            )
        state.candidate_samples = 0
        state.reverse_cycles += 1
        if state.reverse_cycles > self.plan.maximum_reverse_cycles:
            state.blocked = True
            return self._stop(observation, "maximum_reverse_cycles_exceeded")
        travel = abs(observation.position - self.start_positions[axis])
        classification = "limit_contact" if travel >= self.plan.maximum_travel - self.plan.backoff_distance else "obstacle_resistance"
        state.direction *= -1
        state.awaiting_backoff_confirmation = True
        return self._record(
            LimitAction(
                "backoff_reverse_continue",
                *axis,
                reason=classification,
                reverse_distance=self.plan.backoff_distance,
                next_direction=state.direction,
                continue_after_backoff=True,
            )
        )

    def confirm_backoff(self, leg: int, joint: int, *, cleared: bool) -> LimitAction:
        """Require the adapter to prove the reverse move cleared resistance."""
        axis = (int(leg), int(joint))
        state = self._axes.get(axis)
        if state is None:
            raise ReferenceRuntimeError("cannot confirm backoff for an unselected axis")
        if not state.awaiting_backoff_confirmation:
            raise ReferenceRuntimeError("no backoff is awaiting confirmation")
        state.awaiting_backoff_confirmation = False
        if self.trace is not None:
            self.trace.record(
                "limit.backoff_confirmation",
                leg=axis[0],
                joint=axis[1],
                cleared=bool(cleared),
                reverse_cycles=state.reverse_cycles,
            )
        if not cleared:
            state.blocked = True
            return self._record(LimitAction("emergency_hold", *axis, reason="backoff_not_cleared"))
        return self._record(
            LimitAction(
                "reverse_continue",
                *axis,
                reason="backoff_cleared",
                next_direction=state.direction,
                continue_after_backoff=True,
            )
        )

    def _stop(self, observation: LimitObservation, reason: str) -> LimitAction:
        return self._record(LimitAction("emergency_hold", observation.leg, observation.joint, reason=reason))

    def _record(self, action: LimitAction) -> LimitAction:
        if self.trace is not None:
            self.trace.record("limit.action", action=asdict(action))
        return action


def create_limit_probe_plan(
    *,
    legs: Any,
    joints: Any,
    approach_speed: Any,
    approach_acceleration: Any = 0.02,
    settle_seconds: Any = 0.30,
    maximum_travel: Any,
    torque_confirm_nm: Any,
    torque_rise_nm: Any = 0.20,
    stall_speed: Any,
    tracking_error: Any,
    backoff_distance: Any,
    feedback_timeout_seconds: Any,
    contact_confirmation_samples: Any = 3,
    emergency_torque_nm: Any | None = None,
    maximum_reverse_cycles: Any = 12,
    route_motion_allowed: bool = False,
    route_name: str = "none",
    limit_route_verified: bool = False,
) -> LimitProbePlan:
    selection = MotionSelection(
        legs=_normalise_ids(legs, name="legs"),
        joints=_normalise_ids(joints, name="joints"),
    )
    try:
        values = {
            "approach_speed": float(approach_speed),
            "approach_acceleration": float(approach_acceleration),
            "settle_seconds": float(settle_seconds),
            "maximum_travel": float(maximum_travel),
            "torque_confirm_nm": float(torque_confirm_nm),
            "torque_rise_nm": float(torque_rise_nm),
            "stall_speed": float(stall_speed),
            "tracking_error": float(tracking_error),
            "backoff_distance": float(backoff_distance),
            "feedback_timeout_seconds": float(feedback_timeout_seconds),
        }
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError("limit probe values must be numeric") from exc
    bounds = {
        "approach_speed": (0.001, 0.25),
        "approach_acceleration": (0.001, 0.20),
        "settle_seconds": (0.10, 10.0),
        "maximum_travel": (0.005, 2.5),
        "torque_confirm_nm": (0.05, 30.0),
        "torque_rise_nm": (0.02, 10.0),
        "stall_speed": (0.001, 0.25),
        "tracking_error": (0.001, 0.30),
        "backoff_distance": (0.002, 0.20),
        "feedback_timeout_seconds": (0.10, 5.0),
    }
    for key, value in values.items():
        lower, upper = bounds[key]
        if not math.isfinite(value) or not lower <= value <= upper:
            raise ReferenceRuntimeError(f"{key} must be between {lower:g} and {upper:g}")
    if values["backoff_distance"] >= values["maximum_travel"]:
        raise ReferenceRuntimeError("backoff_distance must be smaller than maximum_travel")
    try:
        confirmation_samples = int(contact_confirmation_samples)
        reverse_cycles = int(maximum_reverse_cycles)
        emergency_torque = (
            float(emergency_torque_nm)
            if emergency_torque_nm is not None
            else values["torque_confirm_nm"] * 1.5
        )
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError("limit resistance values must be numeric") from exc
    if not 2 <= confirmation_samples <= 10:
        raise ReferenceRuntimeError("contact_confirmation_samples must be between 2 and 10")
    if not 1 <= reverse_cycles <= 100:
        raise ReferenceRuntimeError("maximum_reverse_cycles must be between 1 and 100")
    if not math.isfinite(emergency_torque) or not values["torque_confirm_nm"] < emergency_torque <= 40.0:
        raise ReferenceRuntimeError("emergency_torque_nm must exceed torque_confirm_nm and be at most 40")
    allowed = (
        bool(route_motion_allowed)
        and route_name not in {"", "none"}
        and bool(limit_route_verified)
    )
    return LimitProbePlan(
        selection=selection,
        execution_allowed=allowed,
        blocked_reason=(
            ""
            if allowed
            else (
                f"verified isolated limit route required; route={route_name or 'none'}"
                + (
                    "; limit adapter route has not been live-verified"
                    if route_motion_allowed and not limit_route_verified
                    else ""
                )
            )
        ),
        contact_confirmation_samples=confirmation_samples,
        emergency_torque_nm=emergency_torque,
        maximum_reverse_cycles=reverse_cycles,
        **values,
    )


def evaluate_limit_observation(plan: LimitProbePlan, observation: LimitObservation) -> str:
    """Classify an adapter observation without treating it as a zero event."""
    if (observation.leg not in plan.selection.legs or observation.joint not in plan.selection.joints):
        return "unselected_joint_feedback"
    if not math.isfinite(observation.feedback_age_seconds) or observation.feedback_age_seconds > plan.feedback_timeout_seconds:
        return "feedback_stale"
    values = (observation.position, observation.velocity, observation.torque, observation.tracking_error)
    if not all(math.isfinite(value) for value in values):
        return "feedback_non_finite"
    if abs(observation.torque) >= plan.torque_confirm_nm and abs(observation.velocity) <= plan.stall_speed and abs(observation.tracking_error) >= plan.tracking_error:
        return "limit_contact_confirmed_backoff_required"
    return "approach_continue"


@dataclass
class FatigueSession:
    """Fail-closed state machine for a future verified segment executor.

    It intentionally accepts observations rather than reading a robot itself.
    That makes the stopping rules deterministic and unit-testable on a PC,
    while the only code allowed to acquire feedback remains the selected,
    compatibility-verified route.
    """

    plan: FatiguePlan
    state: str = "planned"
    completed_cycles: int = 0
    current_segment: int = 0
    stop_reason: str = ""

    def arm(self) -> None:
        if not self.plan.execution_allowed:
            raise ReferenceRuntimeError(self.plan.blocked_reason or "motion route is not allowed")
        if self.state != "planned":
            raise ReferenceRuntimeError(f"cannot arm from state={self.state}")
        self.state = "armed"

    def begin_segment(self) -> int:
        if self.state not in {"armed", "checkpointed"}:
            raise ReferenceRuntimeError(f"cannot begin segment from state={self.state}")
        if self.completed_cycles >= self.plan.requested_cycles:
            self.state = "complete"
            return 0
        self.current_segment += 1
        self.state = "running"
        return min(self.plan.segment_cycles, self.plan.requested_cycles - self.completed_cycles)

    def finish_segment(self, completed_cycles: int, checkpoint: FatigueCheckpoint) -> bool:
        if self.state != "running":
            raise ReferenceRuntimeError(f"cannot finish segment from state={self.state}")
        expected = min(self.plan.segment_cycles, self.plan.requested_cycles - self.completed_cycles)
        if completed_cycles != expected:
            self.stop_reason = f"segment_incomplete expected={expected} actual={completed_cycles}"
            self.state = "blocked"
            return False
        reason = evaluate_checkpoint(checkpoint)
        if not reason and checkpoint.temperature_max_celsius is not None:
            if checkpoint.temperature_max_celsius > self.plan.temperature_limit_celsius:
                reason = (
                    f"temperature_limit_exceeded max={checkpoint.temperature_max_celsius:.1f} "
                    f"limit={self.plan.temperature_limit_celsius:.1f}"
                )
        if reason:
            self.stop_reason = reason
            self.state = "blocked"
            return False
        self.completed_cycles += completed_cycles
        self.state = "complete" if self.completed_cycles >= self.plan.requested_cycles else "checkpointed"
        return True

    def abort(self, reason: str) -> None:
        self.stop_reason = reason.strip() or "operator_abort"
        self.state = "aborted"


def _normalise_ids(values: Any, *, name: str) -> tuple[int, ...]:
    try:
        result = tuple(sorted({int(value) for value in values}))
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError(f"{name} must be a list of identifiers") from exc
    if not result or any(value not in (1, 2, 3, 4) for value in result):
        raise ReferenceRuntimeError(f"{name} must select values from 1..4")
    return result


def inspect_reference_package(archive_path: Path) -> ReferencePackageEvidence:
    """Validate the bundled original zip without extracting or changing it."""
    try:
        info = inspect_archive(archive_path)
    except ArchiveError as exc:
        raise ReferenceRuntimeError(str(exc)) from exc
    defaults = {str(key): str(value) for key, value in dict(info["defaults"]).items()}
    missing = [key for key in REFERENCE_INI_KEYS if key not in defaults]
    if missing:
        raise ReferenceRuntimeError("reference INI missing keys: " + ", ".join(missing))
    archive_sha256 = hashlib.sha256(archive_path.read_bytes()).hexdigest()
    return ReferencePackageEvidence(
        archive=str(archive_path),
        archive_sha256=archive_sha256,
        binary_sha256=str(info["binary_sha256"]),
        architecture=str(info["architecture"]),
        defaults=defaults,
    )


def create_fatigue_plan(
    archive_path: Path,
    *,
    legs: Any,
    joints: Any,
    cycle_count: Any,
    cycle_seconds: Any,
    segment_cycles: Any = 20,
    pause_seconds: Any = 5.0,
    maximum_hours: Any = 8.0,
    temperature_limit_celsius: Any = 65.0,
    route_motion_allowed: bool = False,
    route_name: str = "none",
    fatigue_route_verified: bool = False,
) -> FatiguePlan:
    """Create a conservative PC-only fatigue schedule.

    Segmentation is intentional: every segment must obtain a fresh feedback,
    temperature and route-health checkpoint before an executor may continue.
    The schedule never treats a package hash or a zero result as authorization
    to move the hardware.
    """
    selection = MotionSelection(
        legs=_normalise_ids(legs, name="legs"),
        joints=_normalise_ids(joints, name="joints"),
    )
    try:
        requested_cycles = int(cycle_count)
        per_cycle_seconds = float(cycle_seconds)
        per_segment = int(segment_cycles)
        pause = float(pause_seconds)
        hours = float(maximum_hours)
        temperature_limit = float(temperature_limit_celsius)
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError("fatigue values must be numeric") from exc
    if not 1 <= requested_cycles <= 200_000:
        raise ReferenceRuntimeError("cycle_count must be between 1 and 200000")
    if not 1.0 <= per_cycle_seconds <= 600.0:
        raise ReferenceRuntimeError("cycle_seconds must be between 1 and 600")
    if not 1 <= per_segment <= 500:
        raise ReferenceRuntimeError("segment_cycles must be between 1 and 500")
    if not 0.0 <= pause <= 600.0:
        raise ReferenceRuntimeError("pause_seconds must be between 0 and 600")
    if not 0.1 <= hours <= 24.0:
        raise ReferenceRuntimeError("maximum_hours must be between 0.1 and 24")
    if not 45.0 <= temperature_limit <= 75.0:
        raise ReferenceRuntimeError("temperature_limit_celsius must be between 45 and 75")
    segment_count = math.ceil(requested_cycles / per_segment)
    estimated_seconds = requested_cycles * per_cycle_seconds + max(0, segment_count - 1) * pause
    if estimated_seconds > hours * 3600:
        raise ReferenceRuntimeError(
            f"planned duration {estimated_seconds / 3600:.2f}h exceeds maximum_hours={hours:g}"
        )
    reference = inspect_reference_package(archive_path)
    if not reference.is_expected_vendor_reference:
        raise ReferenceRuntimeError(
            "reference swing_leg_run hash is not the verified vendor package; execution remains locked"
        )
    # The vendor INI only documents an enable_legs_mask and hip-x list.  It
    # cannot prove that a requested joint mask is isolated or even understood.
    package_scope_block = (
        "vendor reference declares whole-leg hip-x configuration only; "
        "a verified isolated joint route is still required"
    )
    execution_allowed = (
        bool(route_motion_allowed)
        and route_name not in ("", "none")
        and bool(fatigue_route_verified)
    )
    blocked_reason = ""
    if not execution_allowed:
        blocked_reason = package_scope_block + f"; route={route_name or 'none'}"
        if route_motion_allowed and not fatigue_route_verified:
            blocked_reason += "; fatigue adapter route has not been live-verified"
    return FatiguePlan(
        run_id=f"fatigue-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{uuid4().hex[:8]}",
        selection=selection,
        requested_cycles=requested_cycles,
        segment_cycles=per_segment,
        segment_count=segment_count,
        estimated_seconds=estimated_seconds,
        pause_seconds=pause,
        max_hours=hours,
        temperature_limit_celsius=temperature_limit,
        requires_live_route=True,
        execution_allowed=execution_allowed,
        blocked_reason=blocked_reason,
        reference=reference,
    )


def evaluate_checkpoint(checkpoint: FatigueCheckpoint) -> str:
    """Return the first fail-closed reason, or an empty string when healthy."""
    if not checkpoint.feedback_fresh:
        return "feedback_stale"
    if checkpoint.status_ok_count != 16:
        return f"feedback_status={checkpoint.status_ok_count}/16"
    if not checkpoint.route_still_allowed:
        return "compatibility_route_revoked"
    if checkpoint.residual_sender_state.strip().lower() not in {"", "none", "empty", "clean"}:
        return "residual_sender_detected"
    return ""


class DebugTraceRecorder:
    """Append compact, redacted JSONL diagnostics under the PC data directory."""

    _SECRET_KEY = re.compile(r"(password|passphrase|token|secret|private[_-]?key)", re.I)

    def __init__(self, directory: Path, run_id: str) -> None:
        self.directory = directory
        self.run_id = run_id
        self.path = directory / f"{run_id}.jsonl"
        self._sequence = 0

    @classmethod
    def _redact(cls, value: Any, *, key: str = "") -> Any:
        if cls._SECRET_KEY.search(key):
            return "[REDACTED]"
        if isinstance(value, Mapping):
            return {str(item_key): cls._redact(item, key=str(item_key)) for item_key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [cls._redact(item) for item in value]
        return value

    def record(self, event: str, **fields: Any) -> Path:
        if not re.fullmatch(r"[a-z0-9_.-]{1,80}", event):
            raise ReferenceRuntimeError("debug event must use lowercase letters, digits, dot, dash or underscore")
        self.directory.mkdir(parents=True, exist_ok=True)
        self._sequence += 1
        row = {
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "monotonic_seconds": round(time.monotonic(), 6),
            "run_id": self.run_id,
            "sequence": self._sequence,
            "event": event,
            "fields": self._redact(fields),
        }
        with self.path.open("a", encoding="utf-8", newline="\n") as handle:
            handle.write(json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n")
        return self.path
