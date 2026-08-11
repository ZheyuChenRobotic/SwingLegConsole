from __future__ import annotations

"""Offline-first accounting for the one-click 21-stage quick check.

The module deliberately contains no Qt, SSH, network, or robot-control code.
It consumes already-observed one-hertz feedback and remote phase markers, then
materialises an auditable JSON/JSONL/TXT report.  Ordinary quality failures do
not request a stop; the UI/controller layer owns the high-temperature and
manual emergency-stop paths.
"""

import json
import math
import os
import re
import threading
import time
import uuid
from collections.abc import Iterable, Mapping
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, TypeAlias

from .inspection_excel_report import generate_inspection_workbook
from .joint_display_names import axis_display_name


AxisLike: TypeAlias = str | tuple[int, int] | list[int]
ALL_AXES = tuple(f"L{leg}J{joint}" for leg in range(1, 5) for joint in range(1, 5))
NANOSECONDS_PER_SECOND = 1_000_000_000
QUICK_CHECK_TOTAL_SECONDS = 300
QUICK_CHECK_ANGLE_MINIMUM_DEG = 1.0
QUICK_CHECK_NORMAL_COMPLETENESS = 0.80
QUICK_CHECK_WARNING_COMPLETENESS = 0.70
ZERO_TEMPERATURE_FAILURE_NS = 30 * NANOSECONDS_PER_SECOND
NORMAL_COMPLETION_REASONS = frozenset(
    {"quick_check_complete", "inspection_complete", "completed"}
)

STATUS_SUCCESS = "success"
STATUS_WARNING = "warning"
STATUS_FAILURE = "failure"
_STATUS_RANK = {STATUS_SUCCESS: 0, STATUS_WARNING: 1, STATUS_FAILURE: 2}


class QuickCheckError(RuntimeError):
    """Raised when a quick-check session is misconfigured or misused."""


def canonical_axis(axis: AxisLike) -> str:
    if isinstance(axis, str):
        match = re.fullmatch(r"\s*[Ll]([1-4])\s*[Jj]([1-4])\s*", axis)
        if match is None:
            raise ValueError(f"invalid joint axis: {axis!r}")
        leg, joint = int(match.group(1)), int(match.group(2))
    elif (
        isinstance(axis, (tuple, list))
        and len(axis) == 2
        and all(isinstance(value, int) and not isinstance(value, bool) for value in axis)
    ):
        leg, joint = int(axis[0]), int(axis[1])
    else:
        raise ValueError(f"invalid joint axis: {axis!r}")
    result = f"L{leg}J{joint}"
    if result not in ALL_AXES:
        raise ValueError(f"joint axis is outside L1J1..L4J4: {result}")
    return result


def _axis_tuple(axis: str) -> tuple[int, int]:
    return int(axis[1]), int(axis[3])


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    try:
        number = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def _first_finite(sample: Mapping[str, Any], names: tuple[str, ...]) -> float | None:
    for name in names:
        if name in sample:
            return _finite(sample[name])
    return None


def _iso_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _safe_json(value: object) -> object:
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else str(value)
    if isinstance(value, Mapping):
        return {str(key): _safe_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_safe_json(item) for item in value]
    if isinstance(value, Path):
        return str(value)
    return str(value)


def _worst_status(statuses: Iterable[str]) -> str:
    return max(statuses, key=lambda status: _STATUS_RANK.get(status, 2), default=STATUS_SUCCESS)


@dataclass(frozen=True)
class QuickCheckPhase:
    index: int
    code: str
    display_name: str
    kind: str
    duration_seconds: int
    axes: tuple[str, ...]

    @property
    def axis_mask(self) -> int:
        mask = 0
        for axis in self.axes:
            leg, joint = _axis_tuple(axis)
            mask |= 1 << ((leg - 1) * 4 + joint - 1)
        return mask

    def to_dict(self) -> dict[str, object]:
        result = asdict(self)
        result["axis_mask"] = f"0x{self.axis_mask:04X}"
        return result


def build_quick_check_phases() -> tuple[QuickCheckPhase, ...]:
    phases: list[QuickCheckPhase] = []
    for leg in range(1, 5):
        for joint in range(1, 5):
            axis = f"L{leg}J{joint}"
            phases.append(
                QuickCheckPhase(
                    index=len(phases) + 1,
                    code=f"axis-{axis.lower()}",
                    display_name=f"单关节：{axis_display_name(leg, joint)}",
                    kind="single_joint",
                    duration_seconds=10,
                    axes=(axis,),
                )
            )
    for leg, leg_name in ((1, "左前腿"), (2, "右前腿"), (3, "左后腿"), (4, "右后腿")):
        phases.append(
            QuickCheckPhase(
                index=len(phases) + 1,
                code=f"leg-{leg}",
                display_name=f"单腿：{leg_name}",
                kind="single_leg",
                duration_seconds=20,
                axes=tuple(f"L{leg}J{joint}" for joint in range(1, 5)),
            )
        )
    phases.append(
        QuickCheckPhase(
            index=21,
            code="all-axes",
            display_name="四腿16关节联动",
            kind="all_axes",
            duration_seconds=60,
            axes=ALL_AXES,
        )
    )
    result = tuple(phases)
    if len(result) != 21 or sum(item.duration_seconds for item in result) != 300:
        raise AssertionError("quick-check phase plan must be 21 stages / 300 seconds")
    return result


QUICK_CHECK_PHASES = build_quick_check_phases()


def build_complete_check_phases() -> tuple[QuickCheckPhase, ...]:
    """Build the 49-stage plan from the supplied CD1(S10) acceptance sheet."""

    phases: list[QuickCheckPhase] = []
    leg_names = {1: "左前腿", 2: "右前腿", 3: "左后腿", 4: "右后腿"}

    def append(
        code: str,
        display_name: str,
        kind: str,
        duration_seconds: int,
        axes: Iterable[str],
    ) -> None:
        phases.append(
            QuickCheckPhase(
                index=len(phases) + 1,
                code=code,
                display_name=display_name,
                kind=kind,
                duration_seconds=duration_seconds,
                axes=tuple(axes),
            )
        )

    single_leg_items = (
        ("侧摆关节动作", 30, (1,)),
        ("髋关节动作", 30, (2,)),
        ("膝关节动作", 30, (3,)),
        ("轮关节动作", 30, (4,)),
        ("侧摆关节与髋关节", 60, (1, 2)),
        ("侧摆关节与髋、膝关节", 90, (1, 2, 3)),
        ("四个关节联动", 120, (1, 2, 3, 4)),
    )
    for leg in range(1, 5):
        for item_index, (name, seconds, joints) in enumerate(single_leg_items, start=1):
            append(
                f"complete-leg-{leg}-{item_index}",
                f"{leg_names[leg]}：{name}",
                "complete_single_leg",
                seconds,
                (f"L{leg}J{joint}" for joint in joints),
            )

    pair_items = (
        ("侧摆关节联动", 60, (1,)),
        ("髋、膝关节联动", 60, (2, 3)),
        ("侧摆关节与髋、膝关节联动", 60, (1, 2, 3)),
        ("两腿联动", 120, (1, 2, 3, 4)),
    )
    pairs = (
        ((1, 2), "左前、右前"),
        ((3, 4), "左后、右后"),
        ((1, 4), "左前、右后"),
        # The worksheet section heading says 右前、左后; its following row
        # says 右前、左前, which is treated as a clerical typo.
        ((2, 3), "右前、左后"),
    )
    for pair_index, (legs, pair_name) in enumerate(pairs, start=1):
        for item_index, (name, seconds, joints) in enumerate(pair_items, start=1):
            append(
                f"complete-pair-{pair_index}-{item_index}",
                f"{pair_name}：{name}",
                "complete_leg_pair",
                seconds,
                (f"L{leg}J{joint}" for leg in legs for joint in joints),
            )

    all_leg_items = (
        ("四腿侧摆关节联动", 60, (1,)),
        ("四腿髋、膝关节联动", 60, (2, 3)),
        ("四腿侧摆与髋、膝关节联动", 60, (1, 2, 3)),
        ("四轮联动", 60, (4,)),
        ("四腿16关节联动", 120, (1, 2, 3, 4)),
    )
    for item_index, (name, seconds, joints) in enumerate(all_leg_items, start=1):
        append(
            f"complete-all-{item_index}",
            name,
            "complete_all_legs",
            seconds,
            (f"L{leg}J{joint}" for leg in range(1, 5) for joint in joints),
        )

    result = tuple(phases)
    if len(result) != 49 or sum(item.duration_seconds for item in result) != 3120:
        raise AssertionError("complete-check phase plan must be 49 stages / 3120 seconds")
    return result


COMPLETE_CHECK_PHASES = build_complete_check_phases()


def encode_runtime_schedule(phases: Iterable[QuickCheckPhase] = QUICK_CHECK_PHASES) -> str:
    """Return the strict schedule passed to the preload safety tap."""

    items = tuple(phases)
    if not items:
        raise ValueError("quick-check schedule cannot be empty")
    if any(item.duration_seconds <= 0 or item.axis_mask <= 0 for item in items):
        raise ValueError("quick-check phases require positive duration and mask")
    return ",".join(f"{item.axis_mask:04X}:{item.duration_seconds}" for item in items)


@dataclass
class _ScalarStats:
    minimum: float | None = None
    maximum: float | None = None
    total: float = 0.0
    count: int = 0

    def add(self, value: float) -> None:
        self.minimum = value if self.minimum is None else min(self.minimum, value)
        self.maximum = value if self.maximum is None else max(self.maximum, value)
        self.total += value
        self.count += 1

    @property
    def average(self) -> float | None:
        return self.total / self.count if self.count else None

    @property
    def range(self) -> float | None:
        if self.minimum is None or self.maximum is None:
            return None
        return self.maximum - self.minimum


@dataclass
class _PhaseAxisAccumulator:
    opportunities: int = 0
    samples: int = 0
    angle: _ScalarStats = field(default_factory=_ScalarStats)
    motor: _ScalarStats = field(default_factory=_ScalarStats)
    driver: _ScalarStats = field(default_factory=_ScalarStats)
    first_valid_ns: int | None = None
    last_valid_ns: int | None = None
    longest_gap_ns: int = 0

    def add_missing(self) -> None:
        self.opportunities += 1

    def add(self, captured_ns: int, angle: float, motor: float, driver: float) -> None:
        self.opportunities += 1
        self.samples += 1
        if self.first_valid_ns is None:
            self.first_valid_ns = captured_ns
        if self.last_valid_ns is not None:
            self.longest_gap_ns = max(self.longest_gap_ns, captured_ns - self.last_valid_ns)
        self.last_valid_ns = captured_ns
        self.angle.add(angle)
        self.motor.add(motor)
        self.driver.add(driver)

    def report(self, axis: str) -> dict[str, object]:
        completeness = self.samples / self.opportunities if self.opportunities else 0.0
        angle_range = self.angle.range
        reasons: list[str] = []
        status = STATUS_SUCCESS
        if completeness < QUICK_CHECK_WARNING_COMPLETENESS:
            status = STATUS_FAILURE
            reasons.append(f"完整率 {completeness:.2%} 低于70%")
        elif completeness < QUICK_CHECK_NORMAL_COMPLETENESS:
            status = STATUS_WARNING
            reasons.append(f"完整率 {completeness:.2%} 处于70%～80%预警区间")
        if angle_range is None:
            status = STATUS_FAILURE
            reasons.append("没有可用角度数据")
        elif angle_range < QUICK_CHECK_ANGLE_MINIMUM_DEG:
            status = STATUS_FAILURE
            reasons.append(
                f"指定运动关节活动范围 {angle_range:.3f}° 小于1.000°"
            )
        leg, joint = _axis_tuple(axis)
        return {
            "axis": axis,
            "leg": leg,
            "joint": joint,
            "display_name": axis_display_name(leg, joint),
            "samples": self.samples,
            "expected_samples": self.opportunities,
            "completeness": completeness,
            "angle_min_deg": self.angle.minimum,
            "angle_max_deg": self.angle.maximum,
            "angle_range_deg": angle_range,
            "motor_avg_c": self.motor.average,
            "motor_max_c": self.motor.maximum,
            "driver_avg_c": self.driver.average,
            "driver_max_c": self.driver.maximum,
            "longest_gap_seconds": self.longest_gap_ns / NANOSECONDS_PER_SECOND,
            "status": status,
            "reasons": reasons,
        }


@dataclass
class _WholeRunJointAccumulator:
    samples: int = 0
    angle: _ScalarStats = field(default_factory=_ScalarStats)
    motor: _ScalarStats = field(default_factory=_ScalarStats)
    driver: _ScalarStats = field(default_factory=_ScalarStats)
    motor_zero_since_ns: int | None = None
    driver_zero_since_ns: int | None = None
    motor_zero_failed: bool = False
    driver_zero_failed: bool = False

    def add(self, captured_ns: int, angle: float, motor: float, driver: float) -> tuple[str, ...]:
        self.samples += 1
        self.angle.add(angle)
        self.motor.add(motor)
        self.driver.add(driver)
        failures: list[str] = []
        self.motor_zero_since_ns, newly_motor_failed = self._advance_zero(
            motor, captured_ns, self.motor_zero_since_ns, self.motor_zero_failed
        )
        self.driver_zero_since_ns, newly_driver_failed = self._advance_zero(
            driver, captured_ns, self.driver_zero_since_ns, self.driver_zero_failed
        )
        if newly_motor_failed:
            self.motor_zero_failed = True
            failures.append("电机温度连续30秒为0°C")
        if newly_driver_failed:
            self.driver_zero_failed = True
            failures.append("驱动器温度连续30秒为0°C")
        return tuple(failures)

    @staticmethod
    def _advance_zero(
        value: float,
        captured_ns: int,
        since_ns: int | None,
        failed: bool,
    ) -> tuple[int | None, bool]:
        if value != 0.0:
            return None, False
        start_ns = captured_ns if since_ns is None else since_ns
        return start_ns, not failed and captured_ns - start_ns >= ZERO_TEMPERATURE_FAILURE_NS

    def reset_missing(self) -> None:
        self.motor_zero_since_ns = None
        self.driver_zero_since_ns = None


@dataclass
class _ActivePhase:
    plan: QuickCheckPhase
    started_ns: int
    axes: dict[str, _PhaseAxisAccumulator]
    excluded_hard_fused_axes: tuple[str, ...]
    runtime_failures: list[str] = field(default_factory=list)
    command_stream_confirmed: bool = True
    process_stop_confirmed: bool | None = None
    process_stop_detail: str = ""


class OneClickInspectionSession:
    """Thread-safe report state for one quick or complete inspection."""

    def __init__(
        self,
        output_directory: Path,
        *,
        hard_fused_axes: Iterable[AxisLike] = (),
        start_ns: int | None = None,
        run_id: str | None = None,
        phases: Iterable[QuickCheckPhase] = QUICK_CHECK_PHASES,
        metadata: Mapping[str, object] | None = None,
        test_mode: str = "quick",
        test_name: str | None = None,
    ) -> None:
        self.phases = tuple(phases)
        if not self.phases or any(
            phase.index != index for index, phase in enumerate(self.phases, start=1)
        ):
            raise QuickCheckError("inspection phases must be non-empty and sequential")
        self.test_mode = str(test_mode).strip() or "quick"
        self.test_name = str(
            test_name
            or ("快速检测（约5分钟）" if self.test_mode == "quick" else "一键检测（约1小时）")
        )
        self.hard_fused_axes = frozenset(canonical_axis(axis) for axis in hard_fused_axes)
        self.start_ns = time.monotonic_ns() if start_ns is None else int(start_ns)
        self.started_at = datetime.now(timezone.utc)
        self.run_id = run_id or f"quick-{self.started_at.astimezone():%Y%m%d-%H%M%S}-{uuid.uuid4().hex[:8]}"
        self.output_directory = Path(output_directory)
        self.output_directory.mkdir(parents=True, exist_ok=True)
        self.jsonl_path = self.output_directory / f"{self.run_id}.jsonl"
        self.json_path = self.output_directory / f"{self.run_id}.json"
        self.summary_text_path = self.output_directory / f"{self.run_id}.txt"
        self.excel_path = self.output_directory / f"{self.run_id}.xlsx"
        self._stream = self.jsonl_path.open("x", encoding="utf-8", newline="\n")
        self._lock = threading.RLock()
        self._metadata = dict(metadata or {})
        self._active: _ActivePhase | None = None
        self._phase_reports: list[dict[str, object]] = []
        self._events: list[dict[str, object]] = []
        self._whole = {axis: _WholeRunJointAccumulator() for axis in ALL_AXES}
        self._joint_runtime_failures: dict[str, list[str]] = {axis: [] for axis in ALL_AXES}
        self._frozen_report: dict[str, object] | None = None
        self._final_report: dict[str, object] | None = None
        self._write_jsonl(
            {
                "type": "inspection_started",
                "run_id": self.run_id,
                "test_mode": self.test_mode,
                "test_name": self.test_name,
                "at": _iso_now(),
                "phase_count": len(self.phases),
                "planned_seconds": sum(item.duration_seconds for item in self.phases),
                "hard_fused_axes": sorted(self.hard_fused_axes),
            }
        )

    @property
    def finalized(self) -> bool:
        return self._final_report is not None

    @property
    def active_phase_index(self) -> int | None:
        with self._lock:
            return self._active.plan.index if self._active is not None else None

    @property
    def active_phase_deadline_ns(self) -> int | None:
        with self._lock:
            if self._active is None:
                return None
            return (
                self._active.started_ns
                + self._active.plan.duration_seconds * NANOSECONDS_PER_SECOND
            )

    def phase_started(self, index: int, *, captured_ns: int | None = None) -> None:
        now_ns = time.monotonic_ns() if captured_ns is None else int(captured_ns)
        with self._lock:
            self._ensure_open()
            if not 1 <= int(index) <= len(self.phases):
                raise ValueError(f"quick-check phase index out of range: {index}")
            if self._active is not None:
                if index == self._active.plan.index:
                    return
                if index <= self._active.plan.index:
                    raise QuickCheckError("quick-check phase markers moved backwards")
                self._finish_active(now_ns, interrupted=False)
            expected = len(self._phase_reports) + 1
            while expected < index:
                self._append_unexecuted_phase(self.phases[expected - 1], "未收到远端阶段开始标记")
                expected += 1
            plan = self.phases[index - 1]
            excluded = tuple(sorted(set(plan.axes) & self.hard_fused_axes))
            effective = tuple(axis for axis in plan.axes if axis not in self.hard_fused_axes)
            self._active = _ActivePhase(
                plan=plan,
                started_ns=now_ns,
                axes={axis: _PhaseAxisAccumulator() for axis in effective},
                excluded_hard_fused_axes=excluded,
            )
            self._write_jsonl(
                {
                    "type": "phase_started",
                    "phase_index": plan.index,
                    "phase": plan.to_dict(),
                    "elapsed_seconds": max(0.0, (now_ns - self.start_ns) / NANOSECONDS_PER_SECOND),
                    "effective_axes": list(effective),
                    "hard_fused_axes": list(excluded),
                }
            )

    def phase_finished(
        self,
        *,
        captured_ns: int | None = None,
        interrupted: bool = False,
        runtime_failure: str = "",
        command_stream_confirmed: bool = True,
        process_stop_confirmed: bool | None = None,
        process_stop_detail: str = "",
    ) -> None:
        """Close the current phase at an explicit PC-supervisor boundary.

        The original single-process implementation inferred a phase end from
        the next remote mask marker.  Multi-process inspections must instead
        close the phase before the next vendor process is allowed to start, so
        countdown/restart time cannot dilute completeness or activity ranges.
        """

        now_ns = time.monotonic_ns() if captured_ns is None else int(captured_ns)
        with self._lock:
            self._ensure_open()
            if self._active is None:
                raise QuickCheckError("no active inspection phase to finish")
            detail = str(runtime_failure).strip()
            if detail:
                self._active.runtime_failures.append(detail)
            self._active.command_stream_confirmed = bool(command_stream_confirmed)
            self._active.process_stop_confirmed = process_stop_confirmed
            self._active.process_stop_detail = str(process_stop_detail).strip()
            self._finish_active(now_ns, interrupted=bool(interrupted))

    def phase_not_started(
        self,
        index: int,
        reason: str,
        *,
        status: str = STATUS_FAILURE,
        captured_ns: int | None = None,
    ) -> None:
        """Record a sequential phase that never obtained a command stream."""

        now_ns = time.monotonic_ns() if captured_ns is None else int(captured_ns)
        normalized_status = str(status).strip().lower()
        if normalized_status not in {STATUS_WARNING, STATUS_FAILURE}:
            raise ValueError("not-started phase status must be warning or failure")
        with self._lock:
            self._ensure_open()
            if self._active is not None:
                raise QuickCheckError("cannot skip a phase while another phase is active")
            expected = len(self._phase_reports) + 1
            if int(index) != expected or not 1 <= expected <= len(self.phases):
                raise QuickCheckError(
                    f"not-started phase order mismatch: expected={expected} observed={index}"
                )
            plan = self.phases[expected - 1]
            excluded = tuple(sorted(set(plan.axes) & self.hard_fused_axes))
            report = {
                **plan.to_dict(),
                "status": normalized_status,
                "started_elapsed_seconds": None,
                "actual_seconds": 0.0,
                "effective_axes": [
                    axis for axis in plan.axes if axis not in self.hard_fused_axes
                ],
                "hard_fused_axes": list(excluded),
                "joint_results": [],
                "command_stream_confirmed": False,
                "process_stop_confirmed": False,
                "process_stop_detail": "阶段未启动",
                "reasons": [str(reason).strip() or "阶段未启动"],
            }
            self._phase_reports.append(report)
            self._write_jsonl(
                {
                    "type": "phase_not_started",
                    "elapsed_seconds": max(
                        0.0, (now_ns - self.start_ns) / NANOSECONDS_PER_SECOND
                    ),
                    **report,
                }
            )

    def record_feedback(
        self,
        samples: Mapping[AxisLike, Mapping[str, object]],
        *,
        captured_ns: int | None = None,
    ) -> None:
        now_ns = time.monotonic_ns() if captured_ns is None else int(captured_ns)
        normalized: dict[str, Mapping[str, object]] = {}
        for axis, sample in samples.items():
            try:
                normalized[canonical_axis(axis)] = sample
            except ValueError:
                continue
        with self._lock:
            self._ensure_open()
            active = self._active
            for axis in ALL_AXES:
                values = self._sample_values(normalized.get(axis))
                if values is None:
                    self._whole[axis].reset_missing()
                    continue
                failures = self._whole[axis].add(now_ns, *values)
                for reason in failures:
                    self._joint_runtime_failures[axis].append(reason)
                    self.record_event(
                        "zero_temperature_failure",
                        severity="error",
                        message=f"{axis_display_name(*_axis_tuple(axis))} {reason}",
                        data={"axis": axis, "reason": reason},
                        captured_ns=now_ns,
                    )
                    if active is not None and axis in active.axes:
                        active.runtime_failures.append(
                            f"{axis_display_name(*_axis_tuple(axis))} {reason}"
                        )
            if active is None:
                return
            row: dict[str, object] = {
                "type": "feedback",
                "phase_index": active.plan.index,
                "elapsed_seconds": max(0.0, (now_ns - self.start_ns) / NANOSECONDS_PER_SECOND),
                "axes": {},
            }
            for axis, accumulator in active.axes.items():
                values = self._sample_values(normalized.get(axis))
                if values is None:
                    accumulator.add_missing()
                    continue
                accumulator.add(now_ns, *values)
                row["axes"][axis] = {
                    "angle_deg": values[0],
                    "motor_celsius": values[1],
                    "driver_celsius": values[2],
                }
            self._write_jsonl(row)

    def record_feedback_missing(
        self,
        reason: str = "被动温度/角度记录点缺失",
        *,
        captured_ns: int | None = None,
    ) -> None:
        now_ns = time.monotonic_ns() if captured_ns is None else int(captured_ns)
        with self._lock:
            self._ensure_open()
            for accumulator in self._whole.values():
                accumulator.reset_missing()
            if self._active is not None:
                for accumulator in self._active.axes.values():
                    accumulator.add_missing()
            self._write_jsonl(
                {
                    "type": "feedback_missing",
                    "phase_index": self.active_phase_index,
                    "elapsed_seconds": max(0.0, (now_ns - self.start_ns) / NANOSECONDS_PER_SECOND),
                    "reason": str(reason),
                }
            )

    def record_event(
        self,
        event_type: str,
        *,
        severity: str = "info",
        message: str = "",
        data: Mapping[str, object] | None = None,
        captured_ns: int | None = None,
    ) -> None:
        now_ns = time.monotonic_ns() if captured_ns is None else int(captured_ns)
        with self._lock:
            self._ensure_open()
            event = {
                "event_type": str(event_type),
                "severity": str(severity),
                "message": str(message),
                "data": _safe_json(dict(data or {})),
                "elapsed_seconds": max(0.0, (now_ns - self.start_ns) / NANOSECONDS_PER_SECOND),
            }
            self._events.append(event)
            self._write_jsonl({"type": "event", **event})

    def mark_high_temperature(
        self,
        *,
        maximum_celsius: float,
        configured_limit_celsius: float,
        detail: str,
        axis: AxisLike | None = None,
        captured_ns: int | None = None,
    ) -> None:
        now_ns = time.monotonic_ns() if captured_ns is None else int(captured_ns)
        with self._lock:
            axis_code = canonical_axis(axis) if axis is not None else ""
            self.record_event(
                "high_temperature",
                severity="error",
                message=detail,
                data={
                    "maximum_celsius": maximum_celsius,
                    "configured_limit_celsius": configured_limit_celsius,
                    "axis": axis_code,
                },
                captured_ns=now_ns,
            )
            if self._active is not None:
                self._active.runtime_failures.append(detail)
            if axis_code:
                self._joint_runtime_failures[axis_code].append(detail)

    def finalize(
        self,
        *,
        stop_reason: str,
        stop_confirmed: bool,
        ended_ns: int | None = None,
        temperature_log_path: Path | str | None = None,
        motion_log_path: Path | str | None = None,
    ) -> dict[str, object]:
        end_ns = time.monotonic_ns() if ended_ns is None else int(ended_ns)
        with self._lock:
            if self._final_report is not None:
                return dict(self._final_report)
            if self._frozen_report is None:
                if self._active is not None:
                    interrupted = stop_reason not in NORMAL_COMPLETION_REASONS
                    self._finish_active(end_ns, interrupted=interrupted)
                while len(self._phase_reports) < len(self.phases):
                    reason = (
                        "因流程提前终止未执行"
                        if stop_reason not in NORMAL_COMPLETION_REASONS
                        else "缺少阶段完成记录"
                    )
                    self._append_unexecuted_phase(self.phases[len(self._phase_reports)], reason)

                joint_stats = self._build_joint_stats()
                statuses = [str(item["status"]) for item in self._phase_reports]
                statuses.extend(str(item["status"]) for item in joint_stats)
                abnormal_stop = stop_reason not in NORMAL_COMPLETION_REASONS
                if abnormal_stop:
                    statuses.append(STATUS_FAILURE)
                result = _worst_status(statuses)
                report: dict[str, object] = {
                    "format": "CD1_ONE_CLICK_INSPECTION_REPORT_V1",
                    "run_id": self.run_id,
                    "test_mode": self.test_mode,
                    "test_name": self.test_name,
                    "result": result,
                    "started_at": self.started_at.isoformat(timespec="milliseconds"),
                    "ended_at": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                    "planned_seconds": sum(item.duration_seconds for item in self.phases),
                    "actual_seconds": max(0.0, (end_ns - self.start_ns) / NANOSECONDS_PER_SECOND),
                    "stop_reason": stop_reason,
                    "stop_confirmed": bool(stop_confirmed),
                    "stages": list(self._phase_reports),
                    "joint_stats": joint_stats,
                    "events": list(self._events),
                    "hard_fused_axes": sorted(self.hard_fused_axes),
                    "temperature_log_path": str(temperature_log_path or ""),
                    "motion_log_path": str(motion_log_path or ""),
                    "summary_text_path": str(self.summary_text_path),
                    "excel_path": str(self.excel_path),
                    "json_path": str(self.json_path),
                    "jsonl_path": str(self.jsonl_path),
                    **self._metadata,
                }
                self._write_jsonl(
                    {
                        "type": "inspection_finished",
                        "result": result,
                        "stop_reason": stop_reason,
                        "stop_confirmed": bool(stop_confirmed),
                    }
                )
                self._stream.flush()
                self._stream.close()
                self._frozen_report = dict(report)
            report = dict(self._frozen_report)
            self._write_report_files(report)
            self._final_report = report
            return dict(report)

    def _finish_active(self, ended_ns: int, *, interrupted: bool) -> None:
        active = self._active
        if active is None:
            return
        joint_results = [acc.report(axis) for axis, acc in sorted(active.axes.items())]
        reasons = list(active.runtime_failures)
        statuses = [str(item["status"]) for item in joint_results]
        if active.excluded_hard_fused_axes:
            statuses.append(STATUS_WARNING)
            reasons.append(
                "硬熔断跳过：" + "、".join(
                    axis_display_name(*_axis_tuple(axis)) for axis in active.excluded_hard_fused_axes
                )
            )
        if not active.axes:
            statuses.append(STATUS_WARNING)
            reasons.append("本阶段全部指定关节均被硬熔断，未发送运动")
        if active.runtime_failures:
            statuses.append(STATUS_FAILURE)
        if interrupted:
            statuses.append(STATUS_FAILURE)
            reasons.append("本阶段在计划时间结束前被中止")
        for item in joint_results:
            reasons.extend(str(reason) for reason in item.get("reasons", []))
        report = {
            **active.plan.to_dict(),
            "status": _worst_status(statuses),
            "started_elapsed_seconds": max(
                0.0, (active.started_ns - self.start_ns) / NANOSECONDS_PER_SECOND
            ),
            "actual_seconds": max(0.0, (ended_ns - active.started_ns) / NANOSECONDS_PER_SECOND),
            "effective_axes": sorted(active.axes),
            "hard_fused_axes": list(active.excluded_hard_fused_axes),
            "joint_results": joint_results,
            "command_stream_confirmed": active.command_stream_confirmed,
            "process_stop_confirmed": active.process_stop_confirmed,
            "process_stop_detail": active.process_stop_detail,
            "reasons": list(dict.fromkeys(reasons)),
        }
        self._phase_reports.append(report)
        self._write_jsonl({"type": "phase_finished", **report})
        self._active = None

    def _append_unexecuted_phase(self, plan: QuickCheckPhase, reason: str) -> None:
        self._phase_reports.append(
            {
                **plan.to_dict(),
                "status": STATUS_WARNING,
                "started_elapsed_seconds": None,
                "actual_seconds": 0.0,
                "effective_axes": [],
                "hard_fused_axes": sorted(set(plan.axes) & self.hard_fused_axes),
                "joint_results": [],
                "command_stream_confirmed": False,
                "process_stop_confirmed": False,
                "process_stop_detail": "未执行",
                "reasons": [reason],
            }
        )

    def _build_joint_stats(self) -> list[dict[str, object]]:
        by_axis: dict[str, list[dict[str, object]]] = {axis: [] for axis in ALL_AXES}
        for stage in self._phase_reports:
            for item in stage.get("joint_results", []):  # type: ignore[union-attr]
                by_axis[str(item["axis"])].append(item)
        warning_temperature = _finite(
            self._metadata.get("temperature_warning_celsius")
        )
        if warning_temperature is None:
            warning_temperature = 65.0
        rows: list[dict[str, object]] = []
        for axis in ALL_AXES:
            leg, joint = _axis_tuple(axis)
            whole = self._whole[axis]
            phase_items = by_axis[axis]
            temperature_reasons = list(self._joint_runtime_failures[axis])
            angle_reasons: list[str] = []
            temperature_statuses: list[str] = []
            angle_statuses: list[str] = []
            for item in phase_items:
                completeness = _finite(item.get("completeness")) or 0.0
                if completeness < QUICK_CHECK_WARNING_COMPLETENESS:
                    message = f"完整率 {completeness:.2%} 低于70%"
                    temperature_statuses.append(STATUS_FAILURE)
                    angle_statuses.append(STATUS_FAILURE)
                    temperature_reasons.append(message)
                    angle_reasons.append(message)
                elif completeness < QUICK_CHECK_NORMAL_COMPLETENESS:
                    message = f"完整率 {completeness:.2%} 处于70%～80%预警区间"
                    temperature_statuses.append(STATUS_WARNING)
                    angle_statuses.append(STATUS_WARNING)
                    temperature_reasons.append(message)
                    angle_reasons.append(message)
                angle_range = _finite(item.get("angle_range_deg"))
                if angle_range is None:
                    angle_statuses.append(STATUS_FAILURE)
                    angle_reasons.append("指定运动阶段没有可用角度数据")
                elif angle_range < QUICK_CHECK_ANGLE_MINIMUM_DEG:
                    angle_statuses.append(STATUS_FAILURE)
                    angle_reasons.append(
                        f"指定运动关节活动范围 {angle_range:.3f}° 小于1.000°"
                    )
            if axis in self.hard_fused_axes:
                temperature_statuses.append(STATUS_WARNING)
                angle_statuses.append(STATUS_WARNING)
                message = "本次连接中该关节被硬熔断，检测未驱动"
                temperature_reasons.append(message)
                angle_reasons.append(message)
            if not phase_items and axis not in self.hard_fused_axes:
                temperature_statuses.append(STATUS_WARNING)
                angle_statuses.append(STATUS_WARNING)
                temperature_reasons.append("没有该关节的已执行阶段统计")
                angle_reasons.append("没有该关节的已执行阶段统计")
            if whole.samples == 0 and axis not in self.hard_fused_axes:
                temperature_statuses.append(STATUS_FAILURE)
                angle_statuses.append(STATUS_FAILURE)
                temperature_reasons.append("没有可用温度数据")
                angle_reasons.append("没有可用角度数据")
            if self._joint_runtime_failures[axis]:
                temperature_statuses.append(STATUS_FAILURE)
            if whole.motor_zero_failed or whole.driver_zero_failed:
                temperature_statuses.append(STATUS_FAILURE)
            hottest = max(
                value
                for value in (whole.motor.maximum, whole.driver.maximum)
                if value is not None
            ) if whole.motor.maximum is not None or whole.driver.maximum is not None else None
            if hottest is not None and hottest > warning_temperature:
                temperature_statuses.append(STATUS_FAILURE)
                temperature_reasons.append(
                    f"最高温度 {hottest:.1f}°C 超过预警阈值 {warning_temperature:.1f}°C"
                )
            temperature_status = _worst_status(temperature_statuses)
            angle_status = _worst_status(angle_statuses)
            reasons = list(dict.fromkeys(temperature_reasons + angle_reasons))
            rows.append(
                {
                    "axis": axis,
                    "leg": leg,
                    "joint": joint,
                    "display_name": axis_display_name(leg, joint),
                    "status": _worst_status((temperature_status, angle_status)),
                    "temperature_status": temperature_status,
                    "angle_status": angle_status,
                    "samples": whole.samples,
                    "angle_min_deg": whole.angle.minimum,
                    "angle_max_deg": whole.angle.maximum,
                    "angle_range_deg": whole.angle.range,
                    "motor_avg_c": whole.motor.average,
                    "motor_max_c": whole.motor.maximum,
                    "driver_avg_c": whole.driver.average,
                    "driver_max_c": whole.driver.maximum,
                    "motor_zero_temperature_failure": whole.motor_zero_failed,
                    "driver_zero_temperature_failure": whole.driver_zero_failed,
                    "temperature_reasons": list(dict.fromkeys(temperature_reasons)),
                    "angle_reasons": list(dict.fromkeys(angle_reasons)),
                    "phase_results": phase_items,
                    "reasons": reasons,
                }
            )
        return rows

    @staticmethod
    def _sample_values(sample: Mapping[str, object] | None) -> tuple[float, float, float] | None:
        if not isinstance(sample, Mapping):
            return None
        angle = _first_finite(sample, ("angle_deg", "position_deg", "angle"))
        motor = _first_finite(sample, ("motor_celsius", "motor_temp_c", "motor_avg_c"))
        driver = _first_finite(sample, ("driver_celsius", "driver_temp_c", "driver_avg_c"))
        if angle is None or motor is None or driver is None:
            return None
        if not -40.0 <= motor <= 200.0 or not -40.0 <= driver <= 200.0:
            return None
        return angle, motor, driver

    def _ensure_open(self) -> None:
        if self._frozen_report is not None or self._final_report is not None or self._stream.closed:
            raise QuickCheckError("quick-check session is already finalized")

    def _write_jsonl(self, row: Mapping[str, object]) -> None:
        self._stream.write(
            json.dumps(_safe_json(dict(row)), ensure_ascii=False, allow_nan=False) + "\n"
        )
        self._stream.flush()

    def _write_report_files(self, report: Mapping[str, object]) -> None:
        temporary_json = self.json_path.with_suffix(".json.tmp")
        temporary_json.write_text(
            json.dumps(_safe_json(dict(report)), ensure_ascii=False, indent=2, allow_nan=False)
            + "\n",
            encoding="utf-8",
        )
        os.replace(temporary_json, self.json_path)
        temporary_txt = self.summary_text_path.with_suffix(".txt.tmp")
        temporary_txt.write_text(self._summary_text(report), encoding="utf-8", newline="\n")
        os.replace(temporary_txt, self.summary_text_path)
        generate_inspection_workbook(report, self.excel_path)

    @staticmethod
    def _summary_text(report: Mapping[str, object]) -> str:
        labels = {STATUS_SUCCESS: "成功", STATUS_WARNING: "预警", STATUS_FAILURE: "失败"}
        parameters = report.get("parameters")
        parameter_rows = parameters if isinstance(parameters, Mapping) else {}
        stages = [
            item for item in report.get("stages", [])
            if isinstance(item, Mapping)
        ]
        joints = [
            item for item in report.get("joint_stats", [])
            if isinstance(item, Mapping)
        ]

        def status_counts(items: Iterable[Mapping[str, object]], field: str) -> str:
            values = [str(item.get(field) or STATUS_FAILURE) for item in items]
            return (
                f"成功{values.count(STATUS_SUCCESS)}、"
                f"预警{values.count(STATUS_WARNING)}、"
                f"失败{values.count(STATUS_FAILURE)}"
            )

        parameter_text = "；".join(
            f"{name}={value}"
            for name, value in sorted(parameter_rows.items(), key=lambda item: str(item[0]))
        ) or "-"
        lines = [
            f"CD1 {report.get('test_name') or '一键检测'}总报告",
            "",
            "【总体结论】",
            f"运行ID：{report.get('run_id')}",
            f"检测模式：{report.get('test_mode') or '-'}",
            f"开始时间：{report.get('started_at') or '-'}",
            f"结束时间：{report.get('ended_at') or '-'}",
            f"总结果：{labels.get(str(report.get('result')), '失败')}",
            f"计划/实际：{report.get('planned_seconds')}秒 / {float(report.get('actual_seconds', 0.0)):.3f}秒",
            f"温度预警阈值：{report.get('temperature_warning_celsius', 65)}°C",
            f"流程统计：{status_counts(stages, 'status')}（共{len(stages)}项）",
            f"关节温度：{status_counts(joints, 'temperature_status')}（共{len(joints)}项）",
            f"关节角度：{status_counts(joints, 'angle_status')}（共{len(joints)}项）",
            "硬熔断关节：" + (
                "、".join(str(item) for item in report.get("hard_fused_axes", []))
                if report.get("hard_fused_axes")
                else "无"
            ),
            f"控制进程停止已确认：{'是' if report.get('stop_confirmed') else '否'}",
            "说明：该确认仅表示PC/SSH观察到控制进程退出，未验证机械关节停稳。",
            f"运动参数：{parameter_text}",
        ]
        lines.append("")
        issue_lines: list[str] = []
        for stage in stages:
            if stage.get("status") != STATUS_SUCCESS:
                reason = "；".join(str(item) for item in stage.get("reasons", [])) or "无补充原因"
                issue_lines.append(
                    f"- 环节{stage.get('index'):02d} {stage.get('display_name')}："
                    f"{labels.get(str(stage.get('status')), '失败')}；{reason}"
                )
        for joint in joints:
            for field, label, reason_field in (
                ("temperature_status", "温度", "temperature_reasons"),
                ("angle_status", "角度", "angle_reasons"),
            ):
                status = str(joint.get(field) or STATUS_FAILURE)
                if status == STATUS_SUCCESS:
                    continue
                reason = "；".join(
                    str(item) for item in joint.get(reason_field, [])
                ) or "无补充原因"
                issue_lines.append(
                    f"- {joint.get('display_name')} {label}："
                    f"{labels.get(status, '失败')}；{reason}"
                )
        for event in report.get("events", []):  # type: ignore[union-attr]
            if str(event.get("severity")) in {"warning", "error"}:
                issue_lines.append(f"- {event.get('message') or event.get('event_type')}")
        lines.append("【异常与预警】")
        lines.extend(list(dict.fromkeys(issue_lines)) or ["- 无"])
        lines.extend(
            [
                "",
                "【数据追溯】",
                f"2秒温度角度日志：{report.get('temperature_log_path') or '未生成'}",
                f"JSON：{report.get('json_path')}",
            ]
        )
        return "\n".join(lines) + "\n"


# Backward-friendly name for the quick-check UI and focused tests.
QuickCheckSession = OneClickInspectionSession
