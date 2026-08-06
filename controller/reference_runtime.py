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
import threading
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
# Each operation includes a two-second command snapshot, shared-feedback and
# exclusive-service handoff, final zero-speed/passive proof, and restoration.
# A worst-case allowed J4 acceleration can add nearly 50 seconds of release
# ramp, so duration authorization reserves a conservative 75 seconds rather
# than assuming the active motion interval is the entire wall-clock cost.
REFERENCE_OPERATION_OVERHEAD_SECONDS = 75.0
REFERENCE_SEGMENT_CHECKPOINT_OVERHEAD_SECONDS = 90.0
CLEAN_RESIDUAL_SENDER_STATES = frozenset(
    {"", "none", "none_detected", "empty", "clean"}
)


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
    terminal_exit_observed: bool = False

    @property
    def completed_cleanly(self) -> bool:
        return (
            self.terminal_exit_observed
            and bool(self.transitions)
            and self.terminal_state
            in {"idle", "ready", "complete", "completed", "success", "succeeded"}
            and not self.failure_markers
        )


_AUTO_ZERO_EVENT = re.compile(
    r"State\s+(ENTER|EXIT)\s*:\s*\[?([A-Za-z0-9_-]+)",
    re.IGNORECASE,
)
_AUTO_ZERO_TRANSITION = re.compile(
    r"State\s+TRANSITION\s*:\s*\[?([A-Za-z0-9_-]+)\]?\s*"
    r"-->\s*\[?([A-Za-z0-9_-]+)",
    re.IGNORECASE,
)
_AUTO_ZERO_FAILURE = re.compile(
    r"\b(?:fatal|fault|timeout|critical|emergency|failed?|abort(?:ed)?)\b",
    re.IGNORECASE,
)


def _is_auto_zero_state(value: str) -> bool:
    normalized = re.sub(r"[^a-z0-9]", "", value.lower())
    return normalized in {"autosethome", "autosethome2", "autosethomestate"}


def parse_auto_zero_log(text: str) -> AutoZeroLogEvidence:
    """Parse captured text only; this function never starts AutoSetHome2.

    The original tool's useful contribution to this project is its observable
    state progression.  Its whole-robot motion must remain outside the normal
    joint/fatigue workflow, so an operator may attach an old log for diagnosis
    without turning log parsing into a hidden control path.
    """
    states: list[str] = []
    transitions: list[str] = []
    transition_targets: list[str] = []
    exited_states: list[str] = []
    event_states: list[str] = []
    for line in text.splitlines():
        transition = _AUTO_ZERO_TRANSITION.search(line)
        if transition:
            source = transition.group(1).lower()
            target = transition.group(2).lower()
            states.extend((source, target))
            transition_targets.append(target)
            transitions.append(line.strip())
            continue
        event = _AUTO_ZERO_EVENT.search(line)
        if event:
            action = event.group(1).lower()
            state = event.group(2).lower()
            states.append(state)
            event_states.append(state)
            if action == "exit":
                exited_states.append(state)
    failures = tuple(match.group(0).lower() for match in _AUTO_ZERO_FAILURE.finditer(text))
    # A transition target is the most useful terminal state even when a real
    # log prints the source state's EXIT line after the transition line.
    terminal = (
        transition_targets[-1]
        if transition_targets
        else (event_states[-1] if event_states else "")
    )
    routine_exit_observed = any(
        state == terminal or _is_auto_zero_state(state)
        for state in exited_states
    )
    return AutoZeroLogEvidence(
        states=tuple(states),
        transitions=tuple(transitions),
        terminal_state=terminal,
        failure_markers=failures,
        terminal_exit_observed=routine_exit_observed,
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


TEST_ENVIRONMENT_CODES = {
    "unconfirmed": 0,
    "body_joint_fixture": 1,
    "wheel_fixture": 2,
    "full_clearance_fixture": 3,
}


@dataclass(frozen=True)
class TestEnvironmentPolicy:
    """Explicit physical setup contract for a long-running reference test.

    A fixture cannot be detected reliably from SSH or joint feedback.  The PC
    therefore records the operator-selected setup, rejects incompatible joint
    selections, and passes only a small numeric mode to the route adapter.  It
    never silently retunes resistance thresholds merely because a stand is in
    use; baseline torque and live contact evidence remain authoritative.
    """

    mode: str
    mode_code: int
    acknowledged: bool
    body_supported: bool
    body_joint_clearance: bool
    wheel_clearance: bool
    execution_allowed: bool
    blocked_reason: str
    requirements: tuple[str, ...]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def create_test_environment_policy(
    *,
    mode: Any,
    selection: MotionSelection,
    acknowledged: Any = False,
) -> TestEnvironmentPolicy:
    """Validate one explicit fixture mode without observing or moving a robot."""
    normalized = str(mode or "unconfirmed").strip().lower()
    if normalized not in TEST_ENVIRONMENT_CODES:
        raise ReferenceRuntimeError(
            "test_environment_mode must be unconfirmed, body_joint_fixture, "
            "wheel_fixture, or full_clearance_fixture"
        )
    accepted = acknowledged is True
    has_body = any(joint in (1, 2, 3) for joint in selection.joints)
    has_wheel = 4 in selection.joints
    requirements_by_mode = {
        "unconfirmed": (
            "select and physically verify a supported fixture before arming",
        ),
        "body_joint_fixture": (
            "the torso is rigidly supported independently of every selected leg",
            "the full selected J1/J2/J3 sweep and backoff volume is unobstructed",
            "J4 wheel fatigue is not included in this fixture mode",
        ),
        "wheel_fixture": (
            "the torso is rigidly supported and every selected J4 is fully suspended",
            "no J1/J2/J3 limit exploration is included in this fixture mode",
            "wheel guards, cables, and stand members remain outside the swept volume",
        ),
        "full_clearance_fixture": (
            "the torso is rigidly supported independently of all selected legs",
            "every selected body joint and wheel has full travel and backoff clearance",
            "fixture contact is treated as an obstacle and causes coordinated unloading",
        ),
    }
    issues: list[str] = []
    if normalized == "unconfirmed":
        issues.append("test environment is unconfirmed")
    if not accepted:
        issues.append("fixture requirements have not been acknowledged")
    if normalized == "body_joint_fixture" and has_wheel:
        issues.append("body_joint_fixture cannot include J4")
    if normalized == "wheel_fixture" and has_body:
        issues.append("wheel_fixture cannot include J1/J2/J3")
    body_supported = normalized in {
        "body_joint_fixture",
        "wheel_fixture",
        "full_clearance_fixture",
    }
    body_clearance = normalized in {
        "body_joint_fixture",
        "full_clearance_fixture",
    }
    wheel_clearance = normalized in {
        "wheel_fixture",
        "full_clearance_fixture",
    }
    return TestEnvironmentPolicy(
        mode=normalized,
        mode_code=TEST_ENVIRONMENT_CODES[normalized],
        acknowledged=accepted,
        body_supported=body_supported,
        body_joint_clearance=body_clearance,
        wheel_clearance=wheel_clearance,
        execution_allowed=not issues,
        blocked_reason="; ".join(issues),
        requirements=requirements_by_mode[normalized],
    )


@dataclass(frozen=True)
class WheelLowSpeedPlan:
    """PC-side contract for the J4 feedback-clamped position-ramp route."""

    legs: tuple[int, ...]
    target_speed_rad_s: float
    acceleration_rad_s2: float
    maximum_position_lead_rad: float
    feedback_timeout_seconds: float
    resistance_torque_nm: float
    emergency_torque_nm: float
    stall_speed_rad_s: float
    overspeed_limit_rad_s: float
    stop_speed_threshold_rad_s: float
    stop_confirmation_seconds: float
    contact_confirmation_samples: int
    route_name: str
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
    resistance_torque_nm: Any = 2.0,
    emergency_torque_nm: Any | None = None,
    stall_speed_rad_s: Any = 0.02,
    overspeed_limit_rad_s: Any | None = None,
    stop_speed_threshold_rad_s: Any = 0.005,
    stop_confirmation_seconds: Any = 0.60,
    contact_confirmation_samples: Any = 3,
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
        resistance_torque = float(resistance_torque_nm)
        emergency_torque = (
            float(emergency_torque_nm)
            if emergency_torque_nm is not None
            else min(40.0, max(resistance_torque + 0.05, resistance_torque * 1.5))
        )
        stall_speed = float(stall_speed_rad_s)
        overspeed = (
            float(overspeed_limit_rad_s)
            if overspeed_limit_rad_s is not None
            else min(0.50, max(0.15, speed * 2.0))
        )
        stop_speed = float(stop_speed_threshold_rad_s)
        stop_seconds = float(stop_confirmation_seconds)
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError("wheel low-speed values must be numeric") from exc
    limits = (
        ("target_speed_rad_s", speed, 0.01, 0.25),
        ("acceleration_rad_s2", acceleration, 0.005, 0.20),
        ("maximum_position_lead_rad", lead, 0.005, 0.10),
        ("feedback_timeout_seconds", timeout, 0.10, 2.0),
        ("resistance_torque_nm", resistance_torque, 0.05, 30.0),
        ("emergency_torque_nm", emergency_torque, 0.10, 40.0),
        ("stall_speed_rad_s", stall_speed, 0.001, 0.10),
        ("overspeed_limit_rad_s", overspeed, 0.02, 0.50),
        ("stop_speed_threshold_rad_s", stop_speed, 0.001, 0.10),
        ("stop_confirmation_seconds", stop_seconds, 0.20, 5.0),
    )
    for name, value, lower, upper in limits:
        if not math.isfinite(value) or not lower <= value <= upper:
            raise ReferenceRuntimeError(f"{name} must be between {lower:g} and {upper:g}")
    samples = _strict_int(
        contact_confirmation_samples, name="contact_confirmation_samples"
    )
    if not 2 <= samples <= 10:
        raise ReferenceRuntimeError("contact_confirmation_samples must be between 2 and 10")
    if emergency_torque <= resistance_torque:
        raise ReferenceRuntimeError("emergency_torque_nm must exceed resistance_torque_nm")
    if overspeed <= speed:
        raise ReferenceRuntimeError("overspeed_limit_rad_s must exceed target_speed_rad_s")
    if stop_speed >= speed:
        raise ReferenceRuntimeError(
            "stop_speed_threshold_rad_s must be below target_speed_rad_s"
        )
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
        resistance_torque_nm=resistance_torque,
        emergency_torque_nm=emergency_torque,
        stall_speed_rad_s=stall_speed,
        overspeed_limit_rad_s=overspeed,
        stop_speed_threshold_rad_s=stop_speed,
        stop_confirmation_seconds=stop_seconds,
        contact_confirmation_samples=samples,
        route_name=route_name or "none",
        execution_allowed=allowed,
        blocked_reason=reason,
    )


@dataclass(frozen=True)
class WheelObservation:
    leg: int
    monotonic_seconds: float
    feedback_age_seconds: float
    speed_rad_s: float
    torque_nm: float
    position_lead_rad: float
    status_ok_count: int


@dataclass(frozen=True)
class WheelAction:
    kind: str
    reason: str
    leg: int
    command_speed_rad_s: float
    direction: int
    command_speeds_rad_s: tuple[tuple[int, float], ...]


@dataclass
class _WheelLegState:
    command_speed_rad_s: float = 0.0
    last_observation_time: float | None = None
    feedback_seen: bool = False
    contact_samples: int = 0
    stop_below_since: float | None = None
    stop_confirmed: bool = False


class WheelLowSpeedSession:
    """Feedback-clamped J4 ramp with operator speed changes and obstacle reverse."""

    def __init__(
        self,
        plan: WheelLowSpeedPlan,
        *,
        trace: "DebugTraceRecorder | None" = None,
    ) -> None:
        self.plan = plan
        self.trace = trace
        self.state = "planned"
        self.direction = 1
        self.operator_speed_rad_s = plan.target_speed_rad_s
        self._legs = {leg: _WheelLegState() for leg in plan.legs}
        self._armed_monotonic: float | None = None
        self._last_group_command_time: float | None = None
        self.stop_reason = ""

    def arm(self, *, now: float) -> None:
        if not self.plan.execution_allowed:
            raise ReferenceRuntimeError(self.plan.blocked_reason or "wheel route is not allowed")
        timestamp = float(now)
        if self.state != "planned" or not math.isfinite(timestamp):
            raise ReferenceRuntimeError("wheel session cannot be armed")
        self._armed_monotonic = timestamp
        self._last_group_command_time = timestamp
        self.state = "running"
        self._record("wheel.armed", target_speed_rad_s=self.operator_speed_rad_s)

    def set_operator_speed(self, speed_rad_s: Any) -> None:
        try:
            speed = float(speed_rad_s)
        except (TypeError, ValueError) as exc:
            raise ReferenceRuntimeError(
                "operator wheel speed must be between 0.01 and 0.25"
            ) from exc
        if (
            not math.isfinite(speed)
            or not 0.01 <= speed <= 0.25
            or speed <= self.plan.stop_speed_threshold_rad_s
            or speed >= self.plan.overspeed_limit_rad_s
        ):
            raise ReferenceRuntimeError(
                "operator wheel speed must stay below the immutable overspeed limit"
            )
        if self.state not in {"running", "planned"}:
            raise ReferenceRuntimeError(f"cannot change wheel speed from state={self.state}")
        previous = self.operator_speed_rad_s
        self.operator_speed_rad_s = speed
        self._record("wheel.operator_speed_changed", previous=previous, requested=speed)

    @property
    def command_speeds_rad_s(self) -> tuple[tuple[int, float], ...]:
        """Return the complete per-wheel command snapshot for an adapter."""
        return tuple(
            (leg, self._legs[leg].command_speed_rad_s)
            for leg in sorted(self._legs)
        )

    def request_stop(self, *, now: float) -> WheelAction:
        if self.state not in {"running", "reversing_stop", "stopping"}:
            raise ReferenceRuntimeError(f"cannot stop wheel session from state={self.state}")
        timestamp = float(now)
        if not math.isfinite(timestamp):
            raise ReferenceRuntimeError("wheel stop time must be finite")
        self.state = "stopping"
        self._set_group_command_speed(0.0)
        for leg_state in self._legs.values():
            leg_state.stop_below_since = None
            leg_state.stop_confirmed = False
        return self._action("stop_zero_requested", "operator_or_session_stop", 0)

    def observe(self, observation: WheelObservation) -> WheelAction:
        if self.state not in {"running", "reversing_stop", "stopping"}:
            raise ReferenceRuntimeError(f"cannot observe wheel from state={self.state}")
        if observation.leg not in self.plan.legs:
            return self._block("unselected_wheel_feedback", observation.leg)
        values = (
            observation.monotonic_seconds,
            observation.feedback_age_seconds,
            observation.speed_rad_s,
            observation.torque_nm,
            observation.position_lead_rad,
        )
        if not all(math.isfinite(value) for value in values):
            return self._block("wheel_feedback_non_finite", observation.leg)
        if (
            observation.feedback_age_seconds < 0.0
            or observation.feedback_age_seconds > self.plan.feedback_timeout_seconds
        ):
            return self._block("wheel_feedback_stale", observation.leg)
        if observation.status_ok_count != 16:
            return self._block(
                f"wheel_feedback_status={observation.status_ok_count}/16",
                observation.leg,
            )
        if abs(observation.speed_rad_s) > self.plan.overspeed_limit_rad_s:
            return self._block("wheel_overspeed", observation.leg)
        if abs(observation.torque_nm) >= self.plan.emergency_torque_nm:
            return self._block("wheel_emergency_torque", observation.leg)
        if abs(observation.position_lead_rad) > self.plan.maximum_position_lead_rad:
            return self._block("wheel_position_lead_exceeded", observation.leg)
        self._record_throttled(
            "wheel.observation",
            key=str(observation.leg),
            leg=observation.leg,
            speed_rad_s=observation.speed_rad_s,
            torque_nm=observation.torque_nm,
            position_lead_rad=observation.position_lead_rad,
            feedback_age_seconds=observation.feedback_age_seconds,
        )
        now = observation.monotonic_seconds
        leg_state = self._legs[observation.leg]
        previous = leg_state.last_observation_time
        if previous is not None and now < previous:
            return self._block("wheel_monotonic_time_regressed", observation.leg)
        if (
            self._last_group_command_time is None
            or now < self._last_group_command_time
        ):
            return self._block("wheel_monotonic_time_regressed", observation.leg)
        leg_state.last_observation_time = now
        leg_state.feedback_seen = True

        unseen = [leg for leg, item in self._legs.items() if not item.feedback_seen]
        if unseen:
            self._set_group_command_speed(0.0)
            # The group has deliberately remained at zero while feedback was
            # incomplete.  Advance the command clock as well, otherwise the
            # first complete sample can spend the entire arming delay as one
            # acceleration interval and jump straight to a much higher speed.
            self._last_group_command_time = now
            armed = self._armed_monotonic
            if armed is None or now - armed > self.plan.feedback_timeout_seconds:
                return self._block(
                    "wheel_selected_feedback_missing=" + ",".join(map(str, unseen)),
                    observation.leg,
                )
            return self._action(
                "feedback_arming_hold",
                "awaiting_fresh_feedback_for_wheels=" + ",".join(map(str, unseen)),
                observation.leg,
            )
        stale_legs = [
            leg
            for leg, item in self._legs.items()
            if item.last_observation_time is None
            or now - item.last_observation_time > self.plan.feedback_timeout_seconds
        ]
        if stale_legs:
            return self._block(
                "wheel_selected_feedback_stale=" + ",".join(map(str, stale_legs)),
                observation.leg,
            )
        if self.state in {"stopping", "reversing_stop"}:
            # A confirmed obstacle or an operator stop is a coordinated zero:
            # no wheel is allowed to keep driving while another wheel waits.
            self._set_group_command_speed(0.0)
            if abs(observation.speed_rad_s) <= self.plan.stop_speed_threshold_rad_s:
                if leg_state.stop_below_since is None:
                    leg_state.stop_below_since = now
                if now - leg_state.stop_below_since >= self.plan.stop_confirmation_seconds:
                    leg_state.stop_confirmed = True
            else:
                leg_state.stop_below_since = None
                leg_state.stop_confirmed = False
            all_stopped = all(item.stop_confirmed for item in self._legs.values())
            if all_stopped and self.state == "stopping":
                self.state = "complete"
                return self._action(
                    "release_confirmed", "all_wheel_speeds_zero_confirmed", observation.leg
                )
            if all_stopped:
                self.direction *= -1
                self.state = "running"
                for item in self._legs.values():
                    item.contact_samples = 0
                    item.stop_below_since = None
                    item.stop_confirmed = False
                return self._action(
                    "coordinated_reverse_started",
                    "all_wheels_stopped_before_reverse",
                    observation.leg,
                )
            return self._action(
                "coordinated_stop_hold",
                "awaiting_all_wheel_zero_speed_confirmation",
                observation.leg,
            )

        resistance = (
            abs(observation.torque_nm) >= self.plan.resistance_torque_nm
            and abs(observation.speed_rad_s) <= self.plan.stall_speed_rad_s
        )
        if resistance:
            leg_state.contact_samples += 1
            if leg_state.contact_samples >= self.plan.contact_confirmation_samples:
                self._set_group_command_speed(0.0)
                for item in self._legs.values():
                    item.contact_samples = 0
                    item.stop_below_since = None
                    item.stop_confirmed = False
                self.state = "reversing_stop"
                return self._action(
                    "obstacle_stop_requested",
                    f"wheel_resistance_confirmed leg={observation.leg}",
                    observation.leg,
                )
        else:
            leg_state.contact_samples = 0

        active_candidates = [
            (leg, item.contact_samples)
            for leg, item in self._legs.items()
            if item.contact_samples > 0
        ]
        if active_candidates:
            self._ramp_group_toward(0.0, now)
            candidate_leg, samples = active_candidates[0]
            return self._action(
                "resistance_candidate_hold",
                f"leg={candidate_leg} sample={samples}/"
                f"{self.plan.contact_confirmation_samples}",
                observation.leg,
            )

        target = self.direction * self.operator_speed_rad_s
        self._ramp_group_toward(target, now)
        return self._action(
            "speed_ramp", "feedback_within_limits", observation.leg
        )

    def _set_group_command_speed(self, speed: float) -> None:
        for item in self._legs.values():
            item.command_speed_rad_s = speed

    def _ramp_group_toward(self, target: float, now: float) -> None:
        previous_time = self._last_group_command_time
        if previous_time is None:
            raise ReferenceRuntimeError("wheel group command clock is not armed")
        delta = min(1.0, max(0.0, now - previous_time))
        current = next(iter(self._legs.values())).command_speed_rad_s
        command = self._ramp_toward(current, target, delta)
        self._set_group_command_speed(command)
        self._last_group_command_time = now

    def _ramp_toward(
        self, current: float, target: float, delta_seconds: float
    ) -> float:
        maximum_delta = self.plan.acceleration_rad_s2 * max(0.0, delta_seconds)
        difference = target - current
        if abs(difference) <= maximum_delta:
            return target
        return current + math.copysign(maximum_delta, difference)

    def _block(self, reason: str, leg: int) -> WheelAction:
        self.state = "blocked"
        self.stop_reason = reason
        for item in self._legs.values():
            item.command_speed_rad_s = 0.0
        return self._action("emergency_hold", reason, leg)

    def _action(self, kind: str, reason: str, leg: int) -> WheelAction:
        speed = self._legs[leg].command_speed_rad_s if leg in self._legs else 0.0
        action = WheelAction(
            kind,
            reason,
            leg,
            speed,
            self.direction,
            self.command_speeds_rad_s,
        )
        self._record("wheel.action", action=asdict(action), state=self.state)
        return action

    def _record(self, event: str, **fields: Any) -> None:
        if self.trace is not None:
            self.trace.record(event, **fields)

    def _record_throttled(self, event: str, *, key: str, **fields: Any) -> None:
        if self.trace is not None:
            self.trace.record_throttled(
                event,
                throttle_key=key,
                minimum_interval_seconds=1.0,
                **fields,
            )


@dataclass(frozen=True)
class FatiguePlan:
    run_id: str
    selection: MotionSelection
    requested_cycles: int
    operation_count: int
    requested_cycle_seconds: float
    cycle_seconds: float
    cycle_seconds_adjustment_reason: str
    segment_cycles: int
    segment_count: int
    estimated_motion_seconds: float
    estimated_overhead_seconds: float
    estimated_seconds: float
    pause_seconds: float
    max_hours: float
    temperature_limit_celsius: float
    requires_live_route: bool
    route_name: str
    execution_allowed: bool
    blocked_reason: str
    test_environment: TestEnvironmentPolicy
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
    pre_segment_check: Callable[[int, int], str],
    start_segment: Callable[[int, int, float], None],
    await_segment: Callable[[int, int, float], SegmentResult],
    emergency_stop: Callable[[str], None],
    trace: "DebugTraceRecorder | None" = None,
    pause: Callable[[float], None] | None = None,
    cancel_requested: Callable[[], bool] | None = None,
    clock: Callable[[], float] = time.monotonic,
) -> FatigueSession:
    """Run a verified adapter through the PC-side segmented safety contract.

    This generic runner deliberately does not know SSH, ROS, ECAN, or a
    package-specific command line.  A route adapter must supply its own start,
    observation and cleanup implementation.  The runner owns the sequencing
    and error contract so every route receives the same fail-closed long-run
    behavior and structured diagnostics.
    """
    last_clock_value: float | None = None

    def exception_detail(exc: Exception) -> str:
        """Keep adapter failures actionable without allowing unbounded log lines."""
        name = exc.__class__.__name__
        message = " ".join(str(exc).split())
        if not message:
            return name
        if len(message) > 240:
            message = message[:237] + "..."
        return f"{name}:{message}"

    def read_clock() -> float:
        nonlocal last_clock_value
        try:
            now = float(clock())
        except Exception as exc:
            raise ReferenceRuntimeError(
                f"fatigue clock failed: {exc.__class__.__name__}"
            ) from exc
        if not math.isfinite(now):
            raise ReferenceRuntimeError("fatigue clock returned a non-finite value")
        if last_clock_value is not None and now < last_clock_value:
            raise ReferenceRuntimeError("fatigue monotonic clock regressed")
        last_clock_value = now
        return now

    session = FatigueSession(plan)
    session.arm(now=read_clock())
    pause_fn = pause or time.sleep
    if trace is not None:
        trace.record("session.armed", plan=plan.to_dict())

    def record_after_cleanup(event: str, **fields: Any) -> str:
        """Never let a terminal trace failure replace the physical stop reason."""
        if trace is None:
            return ""
        try:
            trace.record(event, **fields)
        except Exception as exc:
            return "debug_trace_exception=" + exception_detail(exc)
        return ""

    def append_terminal_detail(detail: str) -> None:
        if not detail or detail in session.stop_reason:
            return
        session.stop_reason = (
            f"{session.stop_reason}; {detail}"
            if session.stop_reason
            else detail
        )

    def request_emergency_stop(reason: str) -> str:
        """Return an augmented reason instead of losing a stop failure."""
        try:
            emergency_stop(reason)
        except Exception as exc:
            augmented = (
                f"{reason}; emergency_stop_exception={exception_detail(exc)}"
            )
            trace_failure = record_after_cleanup(
                "emergency_stop.failed", reason=augmented
            )
            if trace_failure:
                augmented += "; " + trace_failure
            return augmented
        trace_failure = record_after_cleanup(
            "emergency_stop.requested", reason=reason
        )
        return reason + ("; " + trace_failure if trace_failure else "")

    def cancellation_reason() -> str:
        if cancel_requested is None:
            return ""
        try:
            return "operator_cancel_requested" if cancel_requested() else ""
        except Exception as exc:
            return f"cancel_check_exception={exception_detail(exc)}"

    def abort_for_runtime_check(reason: str) -> FatigueSession:
        session.abort(request_emergency_stop(reason))
        append_terminal_detail(
            record_after_cleanup(
                "session.aborted", reason=session.stop_reason
            )
        )
        return session

    while True:
        reason = cancellation_reason()
        if reason:
            return abort_for_runtime_check(reason)
        try:
            now = read_clock()
        except ReferenceRuntimeError as exc:
            return abort_for_runtime_check(str(exc))
        if session.deadline_monotonic is None or now >= session.deadline_monotonic:
            return abort_for_runtime_check("maximum_runtime_exceeded")
        segment_cycles = session.begin_segment()
        if segment_cycles == 0:
            break
        index = session.current_segment
        try:
            preflight_reason = pre_segment_check(index, segment_cycles).strip()
        except Exception as exc:
            reason = f"pre_segment_check_exception={exception_detail(exc)}"
            session.abort(request_emergency_stop(reason))
            append_terminal_detail(
                record_after_cleanup(
                    "segment.preflight_failed",
                    segment_index=index,
                    reason=session.stop_reason,
                )
            )
            return session
        if preflight_reason:
            reason = f"pre_segment_check_failed={preflight_reason}"
            session.abort(request_emergency_stop(reason))
            append_terminal_detail(
                record_after_cleanup(
                    "segment.preflight_failed",
                    segment_index=index,
                    reason=session.stop_reason,
                )
            )
            return session
        if trace is not None:
            trace.record(
                "segment.start_requested",
                segment_index=index,
                requested_cycles=segment_cycles,
                completed_cycles=session.completed_cycles,
            )
        try:
            deadline = session.deadline_monotonic
            if deadline is None:
                raise ReferenceRuntimeError("fatigue deadline is not initialized")
            start_segment(index, segment_cycles, deadline)
            result = await_segment(index, segment_cycles, deadline)
        except Exception as exc:
            reason = f"adapter_exception={exception_detail(exc)}"
            session.abort(request_emergency_stop(reason))
            append_terminal_detail(
                record_after_cleanup(
                    "session.aborted", reason=session.stop_reason
                )
            )
            return session
        try:
            now = read_clock()
        except ReferenceRuntimeError as exc:
            return abort_for_runtime_check(str(exc))
        if now >= (session.deadline_monotonic or 0.0):
            return abort_for_runtime_check("maximum_runtime_exceeded")
        if not result.cleanup_confirmed:
            reason = "segment_cleanup_unconfirmed"
            session.abort(request_emergency_stop(reason))
            append_terminal_detail(
                record_after_cleanup(
                    "segment.cleanup_failed",
                    segment_index=index,
                    output_summary=result.output_summary,
                )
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
            append_terminal_detail(
                record_after_cleanup(
                    "session.blocked", reason=session.stop_reason
                )
            )
            return session
        if session.state == "complete":
            if trace is not None:
                trace.record("session.complete", completed_cycles=session.completed_cycles)
            return session
        if plan.pause_seconds:
            if trace is not None:
                trace.record("segment.pause", seconds=plan.pause_seconds)
            try:
                remaining = (session.deadline_monotonic or 0.0) - read_clock()
            except ReferenceRuntimeError as exc:
                return abort_for_runtime_check(str(exc))
            if remaining <= plan.pause_seconds:
                return abort_for_runtime_check(
                    "maximum_runtime_would_expire_during_pause"
                )
            try:
                if pause is not None:
                    pause_fn(plan.pause_seconds)
                else:
                    pause_until = read_clock() + plan.pause_seconds
                    while True:
                        reason = cancellation_reason()
                        if reason:
                            return abort_for_runtime_check(reason)
                        now = read_clock()
                        if now >= pause_until:
                            break
                        if now >= (session.deadline_monotonic or 0.0):
                            return abort_for_runtime_check(
                                "maximum_runtime_exceeded"
                            )
                        time.sleep(min(0.25, pause_until - now))
            except Exception as exc:
                reason = f"pause_exception={exception_detail(exc)}"
                session.abort(request_emergency_stop(reason))
                append_terminal_detail(
                    record_after_cleanup(
                        "segment.pause_failed", reason=session.stop_reason
                    )
                )
                return session

    # ``finish_segment`` normally returns from the complete branch above.  The
    # explicit return keeps this function total if a future state transition
    # legitimately reaches ``begin_segment() == 0``.
    return session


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
    route_name: str
    execution_allowed: bool
    blocked_reason: str
    auto_zero_policy: AutoZeroPolicy = field(default_factory=AutoZeroPolicy)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class ReferenceOperationTarget:
    """One route-adapter unit, kept sequential for verifiable isolation.

    J2 and J3 are exposed to the operator as individual acceptance targets,
    but the vendor mechanism requires the coupled peer to be actively held.
    The schedule therefore records both the accepted target and the command
    mask instead of pretending the mechanism is independent.
    """

    kind: str
    legs: tuple[int, ...]
    command_joints: tuple[int, ...]
    acceptance_joints: tuple[int, ...]
    primary_joint: int
    hold_coupled_companion: bool

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class ReferenceSegmentContract:
    """Exact environment and evidence contract for one adapter operation."""

    segment_index: int
    operation_index: int
    requested_cycles: int
    maximum_seconds: float
    target: ReferenceOperationTarget
    environment: tuple[tuple[str, str], ...]
    required_log_markers: tuple[str, ...]

    def environment_dict(self) -> dict[str, str]:
        return dict(self.environment)

    def to_dict(self) -> dict[str, Any]:
        result = asdict(self)
        result["environment"] = self.environment_dict()
        return result


def create_reference_operation_schedule(
    fatigue_plan: FatiguePlan,
    limit_plan: LimitProbePlan | None,
    wheel_plan: WheelLowSpeedPlan | None,
) -> tuple[ReferenceOperationTarget, ...]:
    """Expand a GUI selection into auditable, sequential adapter targets."""
    route_names = {
        plan.route_name
        for plan in (fatigue_plan, limit_plan, wheel_plan)
        if plan is not None
    }
    if len(route_names) != 1:
        raise ReferenceRuntimeError("all runtime plans must use the same route")
    selected_legs = fatigue_plan.selection.legs
    selected_joints = fatigue_plan.selection.joints
    body_joints = tuple(joint for joint in selected_joints if joint in (1, 2, 3))
    if body_joints:
        if limit_plan is None:
            raise ReferenceRuntimeError("body-joint fatigue requires a limit exploration plan")
        if (
            limit_plan.selection.legs != selected_legs
            or limit_plan.selection.joints != body_joints
        ):
            raise ReferenceRuntimeError("limit plan selection does not match fatigue selection")
    elif limit_plan is not None:
        raise ReferenceRuntimeError("limit plan contains axes absent from fatigue selection")
    if 4 in selected_joints:
        if wheel_plan is None or wheel_plan.legs != selected_legs:
            raise ReferenceRuntimeError("J4 fatigue requires a matching wheel plan")
    elif wheel_plan is not None:
        raise ReferenceRuntimeError("wheel plan is present but J4 is not selected")

    operations: list[ReferenceOperationTarget] = []
    for leg in selected_legs:
        for joint in body_joints:
            coupled = joint in (2, 3)
            operations.append(
                ReferenceOperationTarget(
                    kind="body_limit_cycle",
                    legs=(leg,),
                    command_joints=(2, 3) if coupled else (joint,),
                    acceptance_joints=(joint,),
                    primary_joint=joint,
                    hold_coupled_companion=coupled,
                )
            )
    if wheel_plan is not None:
        operations.append(
            ReferenceOperationTarget(
                kind="wheel_low_speed_cycle",
                legs=selected_legs,
                command_joints=(4,),
                acceptance_joints=(4,),
                primary_joint=4,
                hold_coupled_companion=False,
            )
        )
    if not operations:
        raise ReferenceRuntimeError("runtime schedule contains no operations")
    if len(operations) != fatigue_plan.operation_count:
        raise ReferenceRuntimeError(
            "fatigue operation count does not match the expanded schedule"
        )
    return tuple(operations)


def create_reference_segment_contracts(
    fatigue_plan: FatiguePlan,
    limit_plan: LimitProbePlan | None,
    wheel_plan: WheelLowSpeedPlan | None,
    *,
    segment_index: Any,
    requested_cycles: Any,
) -> tuple[ReferenceSegmentContract, ...]:
    """Map a segment to the existing vendor+isolator environment surface.

    This is still PC-only data.  It gives a future live adapter one canonical
    mapping and prevents its SSH launcher from silently inventing different
    limits than the plan audited by the UI.
    """
    index = _strict_int(segment_index, name="segment_index")
    cycles = _strict_int(requested_cycles, name="requested_cycles")
    if index < 1:
        raise ReferenceRuntimeError("segment_index must be positive")
    if not 1 <= cycles <= fatigue_plan.segment_cycles:
        raise ReferenceRuntimeError("requested_cycles exceeds the fatigue segment")
    if not fatigue_plan.test_environment.execution_allowed:
        raise ReferenceRuntimeError(
            "test environment is not authorized: "
            + fatigue_plan.test_environment.blocked_reason
        )
    schedule = create_reference_operation_schedule(
        fatigue_plan, limit_plan, wheel_plan
    )
    contracts: list[ReferenceSegmentContract] = []
    for operation_index, target in enumerate(schedule, start=1):
        legs_mask = sum(1 << (leg - 1) for leg in target.legs)
        joints_mask = sum(1 << (joint - 1) for joint in target.command_joints)
        values: dict[str, str] = {
            "CD1_REFERENCE_RUNTIME": "1",
            "CD1_FIXTURE_MODE": str(fatigue_plan.test_environment.mode_code),
            "CD1_FIXTURE_ACKNOWLEDGED": "1",
            "CD1_LEGS_MASK": str(legs_mask),
            "CD1_JOINTS_MASK": str(joints_mask),
            "CD1_TARGET_JOINT": str(target.primary_joint),
            "CD1_HOLD_UNSELECTED_JOINTS": "1",
            "CD1_HOLD_SELECTED_LEG_COMPANIONS": (
                "1" if target.hold_coupled_companion else "0"
            ),
            "CD1_TEST_SECONDS": f"{cycles * fatigue_plan.cycle_seconds:.3f}",
            "CD1_UNSELECTED_HOLD_MAX_EXCURSION": "0.010",
            "CD1_UNSELECTED_HOLD_BODY_SOFT_NM": "18.000",
            "CD1_UNSELECTED_HOLD_BODY_HARD_NM": "25.000",
            "CD1_UNSELECTED_HOLD_WHEEL_SOFT_NM": "5.000",
            "CD1_UNSELECTED_HOLD_WHEEL_HARD_NM": "8.000",
            "CD1_UNSELECTED_HOLD_WHEEL_OVERSPEED": "0.150",
        }
        if target.kind == "body_limit_cycle":
            if limit_plan is None:
                raise ReferenceRuntimeError("limit plan disappeared while mapping segment")
            required_hits = cycles * 2
            if required_hits > limit_plan.maximum_reverse_cycles:
                raise ReferenceRuntimeError(
                    "requested body-limit segment exceeds maximum_reverse_cycles: "
                    f"required_hits={required_hits} "
                    f"limit={limit_plan.maximum_reverse_cycles}"
                )
            backoff_seconds = max(
                0.20,
                min(
                    600.0,
                    limit_plan.approach_speed / limit_plan.approach_acceleration
                    + limit_plan.backoff_distance / limit_plan.approach_speed
                    + limit_plan.settle_seconds,
                ),
            )
            one_way_seconds = (
                limit_plan.maximum_travel / limit_plan.approach_speed
                + limit_plan.approach_speed / limit_plan.approach_acceleration
                + limit_plan.settle_seconds
            )
            values.update(
                {
                    "CD1_LIMIT_BOUNCE": "1",
                    "CD1_LIMIT_SPEED": f"{limit_plan.approach_speed:.3f}",
                    "CD1_LIMIT_ACCELERATION": f"{limit_plan.approach_acceleration:.3f}",
                    "CD1_J1_LIMIT_SPEED": f"{limit_plan.approach_speed:.3f}",
                    "CD1_J1_LIMIT_MAX_TRAVEL": f"{limit_plan.maximum_travel:.3f}",
                    "CD1_J23_LIMIT_MAX_TRAVEL": f"{limit_plan.maximum_travel:.3f}",
                    "CD1_LIMIT_STALL_VELOCITY": f"{limit_plan.stall_speed:.3f}",
                    "CD1_LIMIT_BACKOFF_SECONDS": f"{backoff_seconds:.3f}",
                    "CD1_LIMIT_BACKOFF_DISTANCE": f"{limit_plan.backoff_distance:.4f}",
                    "CD1_LIMIT_APPROACH_SECONDS": f"{one_way_seconds:.3f}",
                    "CD1_LIMIT_RETURN_SECONDS": f"{one_way_seconds:.3f}",
                    "CD1_LIMIT_ARM_DELAY": "0",
                    "CD1_LIMIT_CONTACT_FRAMES": str(
                        limit_plan.contact_confirmation_samples
                    ),
                    "CD1_LIMIT_MAX_HITS": str(required_hits),
                    "CD1_LIMIT_TORQUE_CONFIRM_NM": f"{limit_plan.torque_confirm_nm:.3f}",
                    "CD1_LIMIT_TORQUE_RISE_NM": f"{limit_plan.torque_rise_nm:.3f}",
                    "CD1_LIMIT_TRACKING_ERROR": f"{limit_plan.tracking_error:.4f}",
                    "CD1_TORQUE_GUARD": "1",
                    "CD1_TORQUE_GUARD_SOFT_NM": f"{limit_plan.emergency_torque_nm:.3f}",
                    "CD1_TORQUE_GUARD_HARD_NM": f"{limit_plan.emergency_torque_nm:.3f}",
                    "CD1_TORQUE_GUARD_FEEDBACK_TIMEOUT": (
                        f"{limit_plan.feedback_timeout_seconds:.3f}"
                    ),
                }
            )
            markers = (
                "MOTION_COMMAND_SNAPSHOT_OK",
                "UNSELECTED_HOLD_REFERENCE_READY",
                "TEST_ENVIRONMENT_ACCEPTED",
                "ISOLATED_MOTION_BEGIN",
                "LIMIT_CONTACT",
                "LIMIT_BACKOFF_CONFIRMED",
                "LIMIT_SCAN_COMPLETE",
                "ISOLATED_MOTION_END",
                "REFERENCE_NORMAL_COMPLETION_SIGNAL",
                "NO_DEPLOY_RUNTIME_CLEAN",
            )
        else:
            if wheel_plan is None:
                raise ReferenceRuntimeError("wheel plan disappeared while mapping segment")
            if fatigue_plan.cycle_seconds > 200.0:
                raise ReferenceRuntimeError(
                    "wheel fatigue cycle_seconds cannot exceed 200 seconds"
                )
            values.update(
                {
                    "CD1_LIMIT_BOUNCE": "0",
                    "CD1_WHEEL_POSITION_SERVO": "1",
                    "CD1_WHEEL_SPEED": f"{wheel_plan.target_speed_rad_s:.3f}",
                    "CD1_WHEEL_ACCELERATION": f"{wheel_plan.acceleration_rad_s2:.3f}",
                    "CD1_WHEEL_POSITION_MAX_ERROR": f"{wheel_plan.maximum_position_lead_rad:.4f}",
                    "CD1_WHEEL_POSITION_FEEDBACK_TIMEOUT": f"{wheel_plan.feedback_timeout_seconds:.3f}",
                    "CD1_WHEEL_RESISTANCE_TORQUE": f"{wheel_plan.resistance_torque_nm:.3f}",
                    "CD1_WHEEL_EMERGENCY_TORQUE": f"{wheel_plan.emergency_torque_nm:.3f}",
                    "CD1_WHEEL_STALL_SPEED": f"{wheel_plan.stall_speed_rad_s:.3f}",
                    "CD1_WHEEL_POSITION_OVERSPEED": f"{wheel_plan.overspeed_limit_rad_s:.3f}",
                    "CD1_WHEEL_STOP_SPEED": f"{wheel_plan.stop_speed_threshold_rad_s:.3f}",
                    "CD1_WHEEL_STOP_CONFIRM_SECONDS": f"{wheel_plan.stop_confirmation_seconds:.3f}",
                    "CD1_WHEEL_CONTACT_FRAMES": str(
                        wheel_plan.contact_confirmation_samples
                    ),
                    "CD1_WHEEL_ALTERNATE": "1",
                    "CD1_POSITION_FREQUENCY": (
                        f"{1.0 / fatigue_plan.cycle_seconds:.6f}"
                    ),
                }
            )
            markers = (
                "MOTION_COMMAND_SNAPSHOT_OK",
                "UNSELECTED_HOLD_REFERENCE_READY",
                "TEST_ENVIRONMENT_ACCEPTED",
                "ISOLATED_MOTION_BEGIN",
                "WHEEL_POSITION_SAMPLE",
                "WHEEL_GROUP_REVERSE",
                "WHEEL_SCHEDULED_REVERSE_CONFIRMED",
                "WHEEL_GROUP_RELEASE_CONFIRMED",
                "ISOLATED_MOTION_END",
                "REFERENCE_NORMAL_COMPLETION_SIGNAL",
                "NO_DEPLOY_RUNTIME_CLEAN",
            )
        contracts.append(
            ReferenceSegmentContract(
                segment_index=index,
                operation_index=operation_index,
                requested_cycles=cycles,
                maximum_seconds=cycles * fatigue_plan.cycle_seconds,
                target=target,
                environment=tuple(sorted(values.items())),
                required_log_markers=markers,
            )
        )
    return tuple(contracts)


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
    obstacle_reverse_cycles: int = 0
    awaiting_backoff_confirmation: bool = False
    blocked: bool = False
    completed: bool = False
    torque_baseline_nm: float = 0.0
    contact_position: float | None = None
    contact_kind: str = ""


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
        self.blocked = False
        self.stop_reason = ""
        self._axes = {
            axis: _LimitAxisState(torque_baseline_nm=self.start_torques[axis])
            for axis in expected
        }

    def observe(self, observation: LimitObservation) -> LimitAction:
        """Classify one feedback sample and retain independent axis state."""
        if self.trace is not None:
            self.trace.record_throttled(
                "limit.observation",
                throttle_key=f"{observation.leg}:{observation.joint}",
                minimum_interval_seconds=1.0,
                leg=observation.leg,
                joint=observation.joint,
                feedback_age_seconds=observation.feedback_age_seconds,
                position=observation.position,
                velocity=observation.velocity,
                torque=observation.torque,
                tracking_error=observation.tracking_error,
            )
        if self.blocked:
            return self._stop(observation, self.stop_reason or "session_already_blocked")
        basic = evaluate_limit_observation(self.plan, observation)
        axis = (observation.leg, observation.joint)
        if axis not in self._axes:
            return self._stop(observation, "unselected_joint_feedback")
        state = self._axes[axis]
        if state.blocked:
            return self._stop(observation, "axis_already_blocked")
        if state.completed:
            return self._record(LimitAction("axis_complete_hold", *axis, reason="requested_contact_cycles_complete"))
        if state.awaiting_backoff_confirmation:
            state.blocked = True
            return self._stop(observation, "backoff_confirmation_missing")
        if basic in {"feedback_stale", "feedback_non_finite", "unselected_joint_feedback"}:
            state.blocked = True
            return self._stop(observation, basic)
        if abs(observation.torque) >= self.plan.emergency_torque_nm:
            state.blocked = True
            return self._stop(observation, "emergency_torque_exceeded")
        directed_travel = (
            observation.position - self.start_positions[axis]
        ) * state.direction
        if directed_travel >= self.plan.maximum_travel:
            # The software envelope is not evidence of physical contact.  It
            # only reverses the search direction; it must not consume a
            # requested contact cycle or allow the axis to become complete.
            state.candidate_samples = 0
            state.direction *= -1
            state.torque_baseline_nm = abs(observation.torque)
            return self._record(
                LimitAction(
                    "search_reverse",
                    observation.leg,
                    observation.joint,
                    reason="software_travel_ceiling_not_mechanical_limit",
                    next_direction=state.direction,
                    continue_after_backoff=True,
                )
            )
        torque_magnitude = abs(observation.torque)
        torque_rise = torque_magnitude - state.torque_baseline_nm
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
                    "contact_candidate_hold",
                    *axis,
                    reason=f"multi_signal_candidate sample={state.candidate_samples}/{self.plan.contact_confirmation_samples}",
                    next_direction=0,
                )
            )
        state.candidate_samples = 0
        contact_edge_window = max(
            self.plan.backoff_distance,
            max(0.01, self.plan.maximum_travel * 0.10),
        )
        minimum_limit_travel = max(
            self.plan.maximum_travel * 0.50,
            self.plan.maximum_travel - contact_edge_window,
        )
        classification = (
            "limit_contact"
            if directed_travel >= minimum_limit_travel
            else "obstacle_resistance"
        )
        return self._begin_backoff(observation, state, reason=classification)

    def confirm_backoff(self, observation: LimitObservation) -> LimitAction:
        """Prove with fresh feedback that the commanded reverse cleared contact."""
        if self.blocked:
            return self._stop(observation, self.stop_reason or "session_already_blocked")
        axis = (int(observation.leg), int(observation.joint))
        state = self._axes.get(axis)
        if state is None:
            raise ReferenceRuntimeError("cannot confirm backoff for an unselected axis")
        if not state.awaiting_backoff_confirmation:
            raise ReferenceRuntimeError("no backoff is awaiting confirmation")
        basic = evaluate_limit_observation(self.plan, observation)
        if basic in {"feedback_stale", "feedback_non_finite", "unselected_joint_feedback"}:
            state.awaiting_backoff_confirmation = False
            state.blocked = True
            return self._stop(observation, f"backoff_{basic}")
        if abs(observation.torque) >= self.plan.emergency_torque_nm:
            state.awaiting_backoff_confirmation = False
            state.blocked = True
            return self._stop(observation, "backoff_emergency_torque_exceeded")
        contact_position = state.contact_position
        if contact_position is None:
            state.awaiting_backoff_confirmation = False
            state.blocked = True
            return self._stop(observation, "backoff_contact_position_missing")
        reverse_travel = (observation.position - contact_position) * state.direction
        resistance_relieved = (
            abs(observation.torque) < self.plan.torque_confirm_nm
            and abs(observation.tracking_error) < self.plan.tracking_error
        )
        cleared = (
            reverse_travel >= self.plan.backoff_distance * 0.8
            and resistance_relieved
        )
        state.awaiting_backoff_confirmation = False
        if self.trace is not None:
            self.trace.record(
                "limit.backoff_confirmation",
                leg=axis[0],
                joint=axis[1],
                cleared=bool(cleared),
                reverse_travel=reverse_travel,
                torque=observation.torque,
                tracking_error=observation.tracking_error,
                reverse_cycles=state.reverse_cycles,
                obstacle_reverse_cycles=state.obstacle_reverse_cycles,
            )
        if not cleared:
            state.blocked = True
            return self._record(LimitAction("emergency_hold", *axis, reason="backoff_not_cleared"))
        state.torque_baseline_nm = abs(observation.torque)
        state.contact_position = None
        state.contact_kind = ""
        if state.reverse_cycles >= self.plan.maximum_reverse_cycles:
            state.completed = True
            return self._record(
                LimitAction("axis_complete_hold", *axis, reason="requested_contact_cycles_complete")
            )
        return self._record(
            LimitAction(
                "reverse_continue",
                *axis,
                reason="backoff_cleared",
                next_direction=state.direction,
                continue_after_backoff=True,
            )
        )

    @property
    def complete(self) -> bool:
        return (
            not self.blocked
            and bool(self._axes)
            and all(state.completed for state in self._axes.values())
        )

    def _begin_backoff(
        self,
        observation: LimitObservation,
        state: _LimitAxisState,
        *,
        reason: str,
    ) -> LimitAction:
        state.candidate_samples = 0
        if reason == "limit_contact":
            state.reverse_cycles += 1
        else:
            state.obstacle_reverse_cycles += 1
        state.direction *= -1
        state.awaiting_backoff_confirmation = True
        state.contact_position = observation.position
        state.contact_kind = reason
        return self._record(
            LimitAction(
                "backoff_reverse",
                observation.leg,
                observation.joint,
                reason=reason,
                reverse_distance=self.plan.backoff_distance,
                next_direction=state.direction,
                continue_after_backoff=False,
            )
        )

    def _stop(self, observation: LimitObservation, reason: str) -> LimitAction:
        self.blocked = True
        self.stop_reason = reason
        for state in self._axes.values():
            state.blocked = True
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
    if 4 in selection.joints:
        raise ReferenceRuntimeError(
            "J4 is a wheel joint and cannot use the J1/J2/J3 mechanical limit probe"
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
        "approach_speed": (0.01, 0.25),
        "approach_acceleration": (0.001, 0.20),
        "settle_seconds": (0.10, 10.0),
        "maximum_travel": (0.005, 1.5),
        "torque_confirm_nm": (0.05, 30.0),
        "torque_rise_nm": (0.02, 10.0),
        "stall_speed": (0.001, 0.10),
        "tracking_error": (0.001, 0.30),
        "backoff_distance": (0.002, 0.20),
        "feedback_timeout_seconds": (0.20, 3.0),
    }
    for key, value in values.items():
        lower, upper = bounds[key]
        if not math.isfinite(value) or not lower <= value <= upper:
            raise ReferenceRuntimeError(f"{key} must be between {lower:g} and {upper:g}")
    if values["backoff_distance"] >= values["maximum_travel"]:
        raise ReferenceRuntimeError("backoff_distance must be smaller than maximum_travel")
    confirmation_samples = _strict_int(
        contact_confirmation_samples, name="contact_confirmation_samples"
    )
    reverse_cycles = _strict_int(
        maximum_reverse_cycles, name="maximum_reverse_cycles"
    )
    try:
        emergency_torque = (
            float(emergency_torque_nm)
            if emergency_torque_nm is not None
            else min(
                40.0,
                max(
                    values["torque_confirm_nm"] + 0.05,
                    values["torque_confirm_nm"] * 1.5,
                ),
            )
        )
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError("limit resistance values must be numeric") from exc
    if not 2 <= confirmation_samples <= 10:
        raise ReferenceRuntimeError("contact_confirmation_samples must be between 2 and 10")
    if not 1 <= reverse_cycles <= 200_000:
        raise ReferenceRuntimeError("maximum_reverse_cycles must be between 1 and 200000")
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
        route_name=route_name or "none",
        **values,
    )


def evaluate_limit_observation(plan: LimitProbePlan, observation: LimitObservation) -> str:
    """Classify an adapter observation without treating it as a zero event."""
    if (observation.leg not in plan.selection.legs or observation.joint not in plan.selection.joints):
        return "unselected_joint_feedback"
    if (
        not math.isfinite(observation.feedback_age_seconds)
        or observation.feedback_age_seconds < 0.0
        or observation.feedback_age_seconds > plan.feedback_timeout_seconds
    ):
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
    started_monotonic: float | None = None
    deadline_monotonic: float | None = None

    def arm(self, *, now: float | None = None) -> None:
        if not self.plan.execution_allowed:
            raise ReferenceRuntimeError(self.plan.blocked_reason or "motion route is not allowed")
        if self.state != "planned":
            raise ReferenceRuntimeError(f"cannot arm from state={self.state}")
        started = time.monotonic() if now is None else float(now)
        if not math.isfinite(started):
            raise ReferenceRuntimeError("fatigue start time must be finite")
        self.started_monotonic = started
        self.deadline_monotonic = started + self.plan.max_hours * 3600.0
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
        if checkpoint.segment_index != self.current_segment:
            self.stop_reason = (
                f"checkpoint_segment_mismatch expected={self.current_segment} "
                f"actual={checkpoint.segment_index}"
            )
            self.state = "blocked"
            return False
        if checkpoint.completed_cycles != completed_cycles:
            self.stop_reason = (
                f"checkpoint_cycle_mismatch expected={completed_cycles} "
                f"actual={checkpoint.completed_cycles}"
            )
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
    if isinstance(values, (str, bytes, bytearray, Mapping)):
        raise ReferenceRuntimeError(f"{name} must be a list of identifiers")
    try:
        items = tuple(values)
    except TypeError as exc:
        raise ReferenceRuntimeError(f"{name} must be a list of identifiers") from exc
    result = tuple(
        sorted({_strict_int(value, name=f"{name} identifier") for value in items})
    )
    if not result or any(value not in (1, 2, 3, 4) for value in result):
        raise ReferenceRuntimeError(f"{name} must select values from 1..4")
    return result


def _strict_int(value: Any, *, name: str) -> int:
    if isinstance(value, bool):
        raise ReferenceRuntimeError(f"{name} must be an integer")
    try:
        numeric = float(value)
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError(f"{name} must be an integer") from exc
    if not math.isfinite(numeric) or not numeric.is_integer():
        raise ReferenceRuntimeError(f"{name} must be an integer")
    return int(numeric)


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
    minimum_cycle_seconds: Any = 2.0,
    cycle_seconds_adjustment_reason: str = "",
    segment_cycles: Any = 20,
    pause_seconds: Any = 5.0,
    maximum_hours: Any = 8.0,
    temperature_limit_celsius: Any = 65.0,
    route_motion_allowed: bool = False,
    route_name: str = "none",
    fatigue_route_verified: bool = False,
    test_environment_mode: Any = "unconfirmed",
    test_environment_acknowledged: Any = False,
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
    test_environment = create_test_environment_policy(
        mode=test_environment_mode,
        selection=selection,
        acknowledged=test_environment_acknowledged,
    )
    requested_cycles = _strict_int(cycle_count, name="cycle_count")
    per_segment = _strict_int(segment_cycles, name="segment_cycles")
    try:
        requested_cycle_seconds = float(cycle_seconds)
        safety_minimum_cycle_seconds = float(minimum_cycle_seconds)
        pause = float(pause_seconds)
        hours = float(maximum_hours)
        temperature_limit = float(temperature_limit_celsius)
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError("fatigue values must be numeric") from exc
    if not 1 <= requested_cycles <= 200_000:
        raise ReferenceRuntimeError("cycle_count must be between 1 and 200000")
    if not 2.0 <= requested_cycle_seconds <= 600.0:
        raise ReferenceRuntimeError("cycle_seconds must be between 2 and 600")
    if (
        not math.isfinite(safety_minimum_cycle_seconds)
        or not 2.0 <= safety_minimum_cycle_seconds <= 600.0
    ):
        raise ReferenceRuntimeError("minimum_cycle_seconds must be between 2 and 600")
    per_cycle_seconds = max(
        requested_cycle_seconds, safety_minimum_cycle_seconds
    )
    if not 1 <= per_segment <= 500:
        raise ReferenceRuntimeError("segment_cycles must be between 1 and 500")
    if not 0.0 <= pause <= 600.0:
        raise ReferenceRuntimeError("pause_seconds must be between 0 and 600")
    if not 0.1 <= hours <= 24.0:
        raise ReferenceRuntimeError("maximum_hours must be between 0.1 and 24")
    if not 45.0 <= temperature_limit <= 75.0:
        raise ReferenceRuntimeError("temperature_limit_celsius must be between 45 and 75")
    if per_segment * per_cycle_seconds > 21_600.0:
        raise ReferenceRuntimeError(
            "one fatigue segment exceeds the vendor runtime limit of 21600 seconds"
        )
    segment_count = math.ceil(requested_cycles / per_segment)
    body_operation_count = len(selection.legs) * len(
        tuple(joint for joint in selection.joints if joint in (1, 2, 3))
    )
    wheel_operation_count = 1 if 4 in selection.joints else 0
    operation_count = body_operation_count + wheel_operation_count
    estimated_motion_seconds = (
        requested_cycles * per_cycle_seconds * operation_count
    )
    estimated_overhead_seconds = (
        segment_count
        * (
            operation_count * REFERENCE_OPERATION_OVERHEAD_SECONDS
            + REFERENCE_SEGMENT_CHECKPOINT_OVERHEAD_SECONDS
        )
        + max(0, segment_count - 1) * pause
    )
    estimated_seconds = estimated_motion_seconds + estimated_overhead_seconds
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
    route_execution_allowed = (
        bool(route_motion_allowed)
        and route_name not in ("", "none")
        and bool(fatigue_route_verified)
    )
    blocked_reasons: list[str] = []
    if not route_execution_allowed:
        route_reason = package_scope_block + f"; route={route_name or 'none'}"
        if route_motion_allowed and not fatigue_route_verified:
            route_reason += "; fatigue adapter route has not been live-verified"
        blocked_reasons.append(route_reason)
    if not test_environment.execution_allowed:
        blocked_reasons.append(
            "fixture policy blocked: " + test_environment.blocked_reason
        )
    execution_allowed = route_execution_allowed and test_environment.execution_allowed
    blocked_reason = "; ".join(blocked_reasons)
    return FatiguePlan(
        run_id=f"fatigue-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{uuid4().hex}",
        selection=selection,
        requested_cycles=requested_cycles,
        operation_count=operation_count,
        requested_cycle_seconds=requested_cycle_seconds,
        cycle_seconds=per_cycle_seconds,
        cycle_seconds_adjustment_reason=(
            str(cycle_seconds_adjustment_reason).strip()
            if per_cycle_seconds > requested_cycle_seconds
            else ""
        ),
        segment_cycles=per_segment,
        segment_count=segment_count,
        estimated_motion_seconds=estimated_motion_seconds,
        estimated_overhead_seconds=estimated_overhead_seconds,
        estimated_seconds=estimated_seconds,
        pause_seconds=pause,
        max_hours=hours,
        temperature_limit_celsius=temperature_limit,
        requires_live_route=True,
        route_name=route_name or "none",
        execution_allowed=execution_allowed,
        blocked_reason=blocked_reason,
        test_environment=test_environment,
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
    if (
        checkpoint.residual_sender_state.strip().lower()
        not in CLEAN_RESIDUAL_SENDER_STATES
    ):
        return "residual_sender_detected"
    if checkpoint.temperature_max_celsius is None:
        return "temperature_unavailable"
    if not math.isfinite(checkpoint.temperature_max_celsius):
        return "temperature_non_finite"
    return ""


class DebugTraceRecorder:
    """Append bounded, redacted JSONL diagnostics under the PC data directory.

    Fatigue runs can last for hours.  The active JSONL is therefore rotated on
    the PC instead of growing without a bound.  ``plan_path`` preserves the
    first immutable plan event and ``status_path`` preserves the latest
    terminal event even after older JSONL parts have been retired.
    """

    _SECRET_KEY = re.compile(r"(password|passphrase|token|secret|private[_-]?key)", re.I)
    _SECRET_TEXT = re.compile(
        r"(?i)\b(password|passphrase|token|secret|private[_-]?key)"
        r"(\s*(?:=|:)\s*|\s+)([^\s,;]+)"
    )
    _TERMINAL_EVENTS = frozenset(
        {
            "emergency_stop.failed",
            "plan.blocked",
            "runtime.adapter_failed",
            "runtime.adapter_finished",
            "runtime.supervisor_start_failed",
            "segment.cleanup_failed",
            "segment.pause_failed",
            "segment.preflight_failed",
            "session.aborted",
            "session.blocked",
            "session.complete",
        }
    )

    def __init__(
        self,
        directory: Path,
        run_id: str,
        *,
        maximum_bytes: int = 32 * 1024 * 1024,
        maximum_parts: int = 8,
    ) -> None:
        if not re.fullmatch(r"[A-Za-z0-9_.-]{1,120}", str(run_id)):
            raise ReferenceRuntimeError("debug run_id contains unsupported characters")
        if (
            isinstance(maximum_bytes, bool)
            or not isinstance(maximum_bytes, int)
            or maximum_bytes < 512
            or maximum_bytes > 1024 * 1024 * 1024
        ):
            raise ReferenceRuntimeError(
                "debug maximum_bytes must be an integer from 512 to 1073741824"
            )
        if (
            isinstance(maximum_parts, bool)
            or not isinstance(maximum_parts, int)
            or maximum_parts < 1
            or maximum_parts > 64
        ):
            raise ReferenceRuntimeError(
                "debug maximum_parts must be an integer from 1 to 64"
            )
        self.directory = directory
        self.run_id = str(run_id)
        self.path = directory / f"{run_id}.jsonl"
        self.plan_path = directory / f"{run_id}.plan.json"
        self.status_path = directory / f"{run_id}.status.json"
        self.maximum_bytes = maximum_bytes
        self.maximum_parts = maximum_parts
        self._sequence = self._recover_sequence()
        self._last_throttled: dict[tuple[str, str], float] = {}
        self._lock = threading.RLock()

    def part_path(self, part_number: int) -> Path:
        if (
            isinstance(part_number, bool)
            or not isinstance(part_number, int)
            or not 1 <= part_number <= self.maximum_parts
        ):
            raise ReferenceRuntimeError("debug part number is outside the retention range")
        return self.directory / f"{self.run_id}.part{part_number:02d}.jsonl"

    @staticmethod
    def _tail_sequence(path: Path) -> int:
        """Read only a bounded tail when a run_id is intentionally resumed."""
        try:
            size = path.stat().st_size
            with path.open("rb") as handle:
                handle.seek(max(0, size - 65536))
                data = handle.read()
        except (FileNotFoundError, OSError):
            return 0
        for raw in reversed(data.splitlines()):
            try:
                row = json.loads(raw.decode("utf-8"))
                sequence = row.get("sequence", 0)
                if isinstance(sequence, int) and not isinstance(sequence, bool):
                    return max(0, sequence)
            except (UnicodeDecodeError, json.JSONDecodeError, AttributeError):
                continue
        return 0

    def _recover_sequence(self) -> int:
        candidates = [self.path, self.plan_path, self.status_path]
        candidates.extend(
            self.directory / f"{self.run_id}.part{part_number:02d}.jsonl"
            for part_number in range(1, self.maximum_parts + 1)
        )
        return max((self._tail_sequence(path) for path in candidates), default=0)

    def _rotate_if_needed(self, encoded_size: int) -> None:
        try:
            current_size = self.path.stat().st_size
        except FileNotFoundError:
            return
        if current_size == 0 or current_size + encoded_size <= self.maximum_bytes:
            return
        oldest = self.part_path(self.maximum_parts)
        try:
            oldest.unlink()
        except FileNotFoundError:
            pass
        for part_number in range(self.maximum_parts - 1, 0, -1):
            source = self.part_path(part_number)
            if source.exists():
                source.replace(self.part_path(part_number + 1))
        self.path.replace(self.part_path(1))

    def _bounded_line(self, row: dict[str, Any]) -> tuple[str, dict[str, Any]]:
        """Keep the active part bounded even when one diagnostic is huge."""
        encoded = json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n"
        original_size = len(encoded.encode("utf-8"))
        if original_size <= self.maximum_bytes:
            return encoded, row

        redacted_json = json.dumps(
            row.get("fields", {}), ensure_ascii=False, sort_keys=True
        ).encode("utf-8")
        preview_bytes = min(len(redacted_json), self.maximum_bytes // 3)
        while True:
            bounded = dict(row)
            bounded["fields"] = {
                "record_truncated": True,
                "original_record_utf8_bytes": original_size,
                "redacted_preview": redacted_json[:preview_bytes].decode(
                    "utf-8", errors="ignore"
                ),
            }
            encoded = json.dumps(
                bounded, ensure_ascii=False, sort_keys=True
            ) + "\n"
            if len(encoded.encode("utf-8")) <= self.maximum_bytes:
                return encoded, bounded
            if preview_bytes == 0:
                raise ReferenceRuntimeError(
                    "debug record metadata exceeds maximum_bytes"
                )
            preview_bytes //= 2

    @staticmethod
    def _write_json_atomic(path: Path, row: Mapping[str, Any]) -> None:
        temporary = path.with_name(f".{path.name}.{uuid4().hex}.tmp")
        try:
            with temporary.open("x", encoding="utf-8", newline="\n") as handle:
                handle.write(
                    json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n"
                )
            temporary.replace(path)
        finally:
            try:
                temporary.unlink()
            except FileNotFoundError:
                pass

    @staticmethod
    def _write_json_once(path: Path, row: Mapping[str, Any]) -> None:
        try:
            with path.open("x", encoding="utf-8", newline="\n") as handle:
                handle.write(
                    json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n"
                )
        except FileExistsError as exc:
            # Reusing an authorization identity must never append a new run
            # beneath an older immutable plan anchor.
            raise ReferenceRuntimeError(
                "debug plan anchor already exists for this run_id"
            ) from exc

    @classmethod
    def _redact(cls, value: Any, *, key: str = "") -> Any:
        if cls._SECRET_KEY.search(key):
            return "[REDACTED]"
        if isinstance(value, Mapping):
            return {str(item_key): cls._redact(item, key=str(item_key)) for item_key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [cls._redact(item) for item in value]
        if isinstance(value, str):
            return cls._SECRET_TEXT.sub(r"\1\2[REDACTED]", value)
        if isinstance(value, float) and not math.isfinite(value):
            return str(value)
        if value is None or isinstance(value, (str, int, float, bool)):
            return value
        return str(value)

    def record(self, event: str, **fields: Any) -> Path:
        if not re.fullmatch(r"[a-z0-9_.-]{1,80}", event):
            raise ReferenceRuntimeError("debug event must use lowercase letters, digits, dot, dash or underscore")
        with self._lock:
            self.directory.mkdir(parents=True, exist_ok=True)
            if event == "plan.created" and self.plan_path.exists():
                raise ReferenceRuntimeError(
                    "debug plan anchor already exists for this run_id"
                )
            self._sequence += 1
            row = {
                "timestamp": datetime.now(timezone.utc).isoformat(),
                "monotonic_seconds": round(time.monotonic(), 6),
                "run_id": self.run_id,
                "sequence": self._sequence,
                "event": event,
                "fields": self._redact(fields),
            }
            encoded, stored_row = self._bounded_line(row)
            if event == "plan.created":
                self._write_json_once(self.plan_path, stored_row)
            self._rotate_if_needed(len(encoded.encode("utf-8")))
            with self.path.open("a", encoding="utf-8", newline="\n") as handle:
                handle.write(encoded)
            if event in self._TERMINAL_EVENTS:
                self._write_json_atomic(self.status_path, stored_row)
        return self.path

    def record_throttled(
        self,
        event: str,
        *,
        throttle_key: str,
        minimum_interval_seconds: float,
        **fields: Any,
    ) -> Path:
        """Bound high-rate telemetry while retaining every state/action event."""
        interval = float(minimum_interval_seconds)
        if not math.isfinite(interval) or interval <= 0.0:
            raise ReferenceRuntimeError("minimum_interval_seconds must be positive")
        with self._lock:
            now = time.monotonic()
            key = (event, str(throttle_key))
            previous = self._last_throttled.get(key)
            if previous is not None and now - previous < interval:
                return self.path
            self._last_throttled[key] = now
            return self.record(event, **fields)
