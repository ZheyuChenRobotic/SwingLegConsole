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
    maximum_travel: float
    torque_confirm_nm: float
    stall_speed: float
    tracking_error: float
    backoff_distance: float
    feedback_timeout_seconds: float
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


def create_limit_probe_plan(
    *,
    legs: Any,
    joints: Any,
    approach_speed: Any,
    maximum_travel: Any,
    torque_confirm_nm: Any,
    stall_speed: Any,
    tracking_error: Any,
    backoff_distance: Any,
    feedback_timeout_seconds: Any,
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
            "maximum_travel": float(maximum_travel),
            "torque_confirm_nm": float(torque_confirm_nm),
            "stall_speed": float(stall_speed),
            "tracking_error": float(tracking_error),
            "backoff_distance": float(backoff_distance),
            "feedback_timeout_seconds": float(feedback_timeout_seconds),
        }
    except (TypeError, ValueError) as exc:
        raise ReferenceRuntimeError("limit probe values must be numeric") from exc
    bounds = {
        "approach_speed": (0.001, 0.25),
        "maximum_travel": (0.005, 2.5),
        "torque_confirm_nm": (0.05, 30.0),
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
