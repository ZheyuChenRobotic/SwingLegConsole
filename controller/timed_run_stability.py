from __future__ import annotations

"""Recoverable, UI-independent stability accounting for timed joint runs.

This module deliberately has no network, SSH, robot-controller, or Qt imports.
Callers feed already-observed values into :class:`TimedRunStabilitySession`.
Feedback anomalies are recorded for the final verdict and never request an
in-progress stop.
"""

import json
import math
import os
import re
import threading
import time
import uuid
from collections import deque
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, TypeAlias

from .joint_display_names import axis_display_name

AxisLike: TypeAlias = str | tuple[int, int] | list[int]
ALL_AXES = tuple(f"L{leg}J{joint}" for leg in range(1, 5) for joint in range(1, 5))

NANOSECONDS_PER_SECOND = 1_000_000_000
STATIONARY_WINDOW_NS = 60 * NANOSECONDS_PER_SECOND
STATIONARY_RANGE_DEG = 0.1
LONG_READ_FAILURE_NS = 30 * NANOSECONDS_PER_SECOND
ZERO_TEMPERATURE_FAILURE_NS = 30 * NANOSECONDS_PER_SECOND
# Completeness is a PC-side usable-feedback ratio, not a CAN packet-loss rate.
# Completeness is assessed with inclusive warning boundaries:
#   >80% normal, 20%-80% warning, <20% failure.
# Longest read interval remains report-only and never changes the assessment.
MINIMUM_COMPLETENESS = 0.20
NORMAL_COMPLETENESS = 0.80

TIMED_SUCCESS_STOP_REASONS = frozenset(
    {"timer_expired", "deadline_reached", "timed_complete"}
)
UNTIMED_NORMAL_STOP_REASONS = frozenset(
    {"manual_stop", "operator_stop", "completed", "normal_stop"}
)
ERROR_EVENT_TYPES = frozenset(
    {
        "high_temperature",
        "over_temperature",
        "ssh_disconnect",
        "ssh_disconnected",
        "runtime_error",
        "motion_error",
        "hard_fuse",
    }
)


class StabilitySessionError(RuntimeError):
    """Raised for invalid setup or use after a session is finalized."""


def canonical_axis(axis: AxisLike) -> str:
    """Return a canonical ``L1J1``...``L4J4`` identifier."""
    if isinstance(axis, str):
        match = re.fullmatch(r"\s*[Ll](\d+)\s*[Jj](\d+)\s*", axis)
        if not match:
            raise ValueError(f"invalid joint axis: {axis!r}")
        leg, joint = int(match.group(1)), int(match.group(2))
    elif (
        isinstance(axis, (tuple, list))
        and len(axis) == 2
        and all(
            isinstance(value, int) and not isinstance(value, bool) for value in axis
        )
    ):
        leg, joint = int(axis[0]), int(axis[1])
    else:
        raise ValueError(f"invalid joint axis: {axis!r}")
    result = f"L{leg}J{joint}"
    if result not in ALL_AXES:
        raise ValueError(f"joint axis is outside L1J1..L4J4: {result}")
    return result


def _axis_set(axes: Iterable[AxisLike]) -> frozenset[str]:
    return frozenset(canonical_axis(axis) for axis in axes)


def _finite_number(value: Any) -> float | None:
    if isinstance(value, bool):
        return None
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return result if math.isfinite(result) else None


def _first_finite(sample: Mapping[str, Any], names: tuple[str, ...]) -> float | None:
    for name in names:
        if name in sample:
            return _finite_number(sample[name])
    return None


def _safe_json(value: Any) -> Any:
    """Convert caller event details to strict, deterministic JSON values."""
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else str(value)
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, Mapping):
        return {str(key): _safe_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_safe_json(item) for item in value]
    return str(value)


def _iso_datetime(value: datetime) -> str:
    if value.tzinfo is None:
        value = value.replace(tzinfo=timezone.utc)
    return value.astimezone(timezone.utc).isoformat(timespec="milliseconds")


def _average(total: float, count: int) -> float | None:
    return total / count if count else None


def _humanize_axis_codes(text: object) -> str:
    return re.sub(
        r"L([1-4])J([1-4])",
        lambda match: axis_display_name(int(match.group(1)), int(match.group(2))),
        str(text),
    )


@dataclass
class _ScalarStats:
    initial: float | None = None
    final: float | None = None
    minimum: float | None = None
    maximum: float | None = None
    total: float = 0.0
    count: int = 0

    def add(self, value: float) -> None:
        if self.count == 0:
            self.initial = value
            self.minimum = value
            self.maximum = value
        else:
            assert self.minimum is not None and self.maximum is not None
            self.minimum = min(self.minimum, value)
            self.maximum = max(self.maximum, value)
        self.final = value
        self.total += value
        self.count += 1


@dataclass
class _JointAccumulator:
    opportunities: int = 0
    sample_count: int = 0
    missing_count: int = 0
    angle: _ScalarStats = field(default_factory=_ScalarStats)
    motor_temperature: _ScalarStats = field(default_factory=_ScalarStats)
    driver_temperature: _ScalarStats = field(default_factory=_ScalarStats)
    first_valid_ns: int | None = None
    last_valid_ns: int | None = None
    longest_interval_ns: int = 0
    stationary: bool = False
    long_read_failure: bool = False
    motor_zero_temperature_failure: bool = False
    driver_zero_temperature_failure: bool = False
    _motor_zero_since_ns: int | None = None
    _driver_zero_since_ns: int | None = None
    _angle_window: deque[tuple[int, float]] = field(default_factory=deque)

    def add_missing(self) -> None:
        self.opportunities += 1
        self.missing_count += 1
        # Missing data cannot prove a continuous zero-temperature interval.
        self._motor_zero_since_ns = None
        self._driver_zero_since_ns = None

    @staticmethod
    def _advance_zero_temperature_streak(
        value: float,
        captured_ns: int,
        zero_since_ns: int | None,
        already_failed: bool,
    ) -> tuple[int | None, bool]:
        if value != 0.0:
            return None, False
        start_ns = captured_ns if zero_since_ns is None else zero_since_ns
        became_failed = (
            not already_failed
            and captured_ns - start_ns >= ZERO_TEMPERATURE_FAILURE_NS
        )
        return start_ns, became_failed

    def add_sample(
        self,
        *,
        captured_ns: int,
        angle_deg: float,
        motor_celsius: float,
        driver_celsius: float,
        session_start_ns: int,
        check_stationary: bool = True,
    ) -> tuple[bool, tuple[str, ...]]:
        self.opportunities += 1
        self.sample_count += 1
        if self.first_valid_ns is None:
            self.first_valid_ns = captured_ns
            self.longest_interval_ns = max(
                self.longest_interval_ns, captured_ns - session_start_ns
            )
        elif self.last_valid_ns is not None:
            self.longest_interval_ns = max(
                self.longest_interval_ns, captured_ns - self.last_valid_ns
            )
        self.last_valid_ns = captured_ns
        self.angle.add(angle_deg)
        self.motor_temperature.add(motor_celsius)
        self.driver_temperature.add(driver_celsius)

        zero_failures: list[str] = []
        self._motor_zero_since_ns, motor_became_failed = (
            self._advance_zero_temperature_streak(
                motor_celsius,
                captured_ns,
                self._motor_zero_since_ns,
                self.motor_zero_temperature_failure,
            )
        )
        if motor_became_failed:
            self.motor_zero_temperature_failure = True
            zero_failures.append("电机")
        self._driver_zero_since_ns, driver_became_failed = (
            self._advance_zero_temperature_streak(
                driver_celsius,
                captured_ns,
                self._driver_zero_since_ns,
                self.driver_zero_temperature_failure,
            )
        )
        if driver_became_failed:
            self.driver_zero_temperature_failure = True
            zero_failures.append("驱动器")

        became_stationary = False
        if check_stationary:
            self._angle_window.append((captured_ns, angle_deg))
            cutoff = captured_ns - STATIONARY_WINDOW_NS
            # Preserve the last value at/before the left edge so a window
            # spanning exactly sixty seconds remains measurable with irregular
            # samples.
            while len(self._angle_window) > 1 and self._angle_window[1][0] <= cutoff:
                self._angle_window.popleft()
            if (
                not self.stationary
                and self._angle_window
                and captured_ns - self._angle_window[0][0] >= STATIONARY_WINDOW_NS
            ):
                values = [value for _, value in self._angle_window]
                if max(values) - min(values) < STATIONARY_RANGE_DEG:
                    self.stationary = True
                    became_stationary = True
        return became_stationary, tuple(zero_failures)

    def evaluate_read_gap(self, now_ns: int, session_start_ns: int) -> bool:
        reference = self.last_valid_ns
        if reference is None:
            reference = session_start_ns
        gap_ns = max(0, now_ns - reference)
        self.longest_interval_ns = max(self.longest_interval_ns, gap_ns)
        became_failed = not self.long_read_failure and gap_ns >= LONG_READ_FAILURE_NS
        if became_failed:
            self.long_read_failure = True
        return became_failed


class TimedRunStabilitySession:
    """Incrementally record joint observations and generate a final report.

    The class is thread-safe.  It records each input immediately as JSONL and
    flushes it before returning.  It never performs network I/O and exposes no
    method that can stop a robot.  The caller alone owns stop orchestration.
    """

    def __init__(
        self,
        directory: str | Path,
        *,
        selected_axes: Iterable[AxisLike],
        hard_fused_axes: Iterable[AxisLike] = (),
        planned_seconds: float | None,
        run_id: str | None = None,
        clock_ns: Callable[[], int] = time.monotonic_ns,
        wall_clock: Callable[[], datetime] | None = None,
        temperature_log_path: str | Path | None = None,
        motion_log_path: str | Path | None = None,
        fsync_each_record: bool = False,
    ) -> None:
        self._clock_ns = clock_ns
        self._wall_clock = wall_clock or (lambda: datetime.now(timezone.utc))
        self._lock = threading.RLock()
        self._final_report: dict[str, Any] | None = None
        self._session_end_attempted = False
        self._writer_closed = False
        self._json_materialized = False
        self._summary_materialized = False
        self._fsync_each_record = bool(fsync_each_record)

        self.selected_axes = _axis_set(selected_axes)
        self.hard_fused_axes = _axis_set(hard_fused_axes)
        self.effective_selected_axes = self.selected_axes - self.hard_fused_axes
        if planned_seconds is None:
            self.planned_seconds: float | None = None
            self._planned_ns: int | None = None
        else:
            numeric = _finite_number(planned_seconds)
            if numeric is None or numeric <= 0.0:
                raise ValueError("planned_seconds must be positive or None")
            self._planned_ns = round(numeric * NANOSECONDS_PER_SECOND)
            if self._planned_ns <= 0:
                raise ValueError("planned_seconds is below nanosecond resolution")
            self.planned_seconds = self._planned_ns / NANOSECONDS_PER_SECOND

        raw_run_id = run_id or uuid.uuid4().hex
        if not isinstance(raw_run_id, str) or not re.fullmatch(
            r"[A-Za-z0-9][A-Za-z0-9_.-]{0,127}", raw_run_id
        ):
            raise ValueError(
                "run_id must contain only letters, digits, dot, dash, underscore"
            )
        self.run_id = raw_run_id

        self.directory = Path(directory).expanduser().resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        stem = f"timed-run-{self.run_id}"
        self.incremental_jsonl_path = self.directory / f"{stem}.jsonl"
        self.json_path = self.directory / f"{stem}.json"
        self.summary_text_path = self.directory / f"{stem}.txt"
        self.temperature_log_path = (
            str(Path(temperature_log_path).expanduser().resolve())
            if temperature_log_path is not None
            else ""
        )
        self.motion_log_path = (
            str(Path(motion_log_path).expanduser().resolve())
            if motion_log_path is not None
            else ""
        )

        self.start_ns = self._clock_value(self._clock_ns())
        self.start_wall = self._wall_clock_value(self._wall_clock())
        self._last_capture_ns = self.start_ns
        # The ECAN protocol is a fixed 16-axis frame, so reports retain all 16
        # joints.  Motion selection only decides which axes are allowed to fail
        # the stationary-angle rule; temperature/data quality remains visible
        # for every joint.
        self._joints = {
            axis: _JointAccumulator()
            for axis in ALL_AXES
        }
        self._events: list[dict[str, Any]] = []
        self._writer = self.incremental_jsonl_path.open(
            "x", encoding="utf-8", newline="\n"
        )
        self._write_jsonl_locked(
            {
                "record_type": "session_start",
                "schema_version": 1,
                "run_id": self.run_id,
                "captured_ns": self.start_ns,
                "wall_time": _iso_datetime(self.start_wall),
                "planned_seconds": self.planned_seconds,
                "selected_axes": sorted(self.selected_axes),
                "hard_fused_axes": sorted(self.hard_fused_axes),
            }
        )

    @staticmethod
    def _clock_value(value: int) -> int:
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError("clock_ns must return a non-negative integer")
        return value

    @staticmethod
    def _wall_clock_value(value: datetime) -> datetime:
        if not isinstance(value, datetime):
            raise TypeError("wall_clock must return datetime")
        return value

    def _ensure_open_locked(self) -> None:
        if self._final_report is not None:
            raise StabilitySessionError("stability session is already finalized")

    def _capture_ns_locked(self, captured_ns: int | None) -> int:
        value = self._clock_value(
            self._clock_ns() if captured_ns is None else captured_ns
        )
        # A delayed producer may occasionally enqueue an older timestamp.
        # Clamp it to preserve monotonic report intervals and record the fact.
        if value < self._last_capture_ns:
            original = value
            value = self._last_capture_ns
            self._append_event_locked(
                "timestamp_regression",
                severity="warning",
                message="输入时间戳早于上一条记录，已按上一时间戳统计",
                data={"original_ns": original, "clamped_ns": value},
                captured_ns=value,
                write_jsonl=True,
            )
        self._last_capture_ns = value
        return value

    def _write_jsonl_locked(self, record: Mapping[str, Any]) -> None:
        self._writer.write(
            json.dumps(_safe_json(record), ensure_ascii=False, separators=(",", ":"))
            + "\n"
        )
        self._writer.flush()
        if self._fsync_each_record:
            os.fsync(self._writer.fileno())

    def _append_event_locked(
        self,
        event_type: str,
        *,
        severity: str,
        message: str,
        data: Mapping[str, Any] | None,
        captured_ns: int,
        write_jsonl: bool,
    ) -> dict[str, Any]:
        event = {
            "event_type": str(event_type),
            "severity": severity,
            "message": str(message),
            "captured_ns": captured_ns,
            "elapsed_seconds": max(0, captured_ns - self.start_ns)
            / NANOSECONDS_PER_SECOND,
            "data": _safe_json(data or {}),
        }
        self._events.append(event)
        if write_jsonl:
            self._write_jsonl_locked({"record_type": "event", **event})
        return dict(event)

    def record_event(
        self,
        event_type: str,
        *,
        severity: str | None = None,
        message: str = "",
        data: Mapping[str, Any] | None = None,
        captured_ns: int | None = None,
    ) -> dict[str, Any]:
        """Record a caller-supplied event without causing an in-run stop."""
        with self._lock:
            self._ensure_open_locked()
            timestamp = self._capture_ns_locked(captured_ns)
            normalized_type = str(event_type).strip() or "event"
            normalized_severity = (
                ("error" if normalized_type in ERROR_EVENT_TYPES else "info")
                if severity is None
                else str(severity).strip().lower()
            )
            if normalized_severity not in {"info", "warning", "error"}:
                raise ValueError("severity must be info, warning, or error")
            return self._append_event_locked(
                normalized_type,
                severity=normalized_severity,
                message=message,
                data=data,
                captured_ns=timestamp,
                write_jsonl=True,
            )

    @staticmethod
    def _normalize_samples(
        samples: Mapping[AxisLike, Mapping[str, Any]],
    ) -> dict[str, Mapping[str, Any]]:
        if not isinstance(samples, Mapping):
            raise TypeError("samples must be a mapping")
        result: dict[str, Mapping[str, Any]] = {}
        for raw_axis, sample in samples.items():
            axis = canonical_axis(raw_axis)
            if not isinstance(sample, Mapping):
                raise TypeError(f"sample for {axis} must be a mapping")
            result[axis] = sample
        return result

    @staticmethod
    def _sample_values(sample: Mapping[str, Any]) -> tuple[float, float, float] | None:
        if sample.get("complete", True) is False:
            return None
        angle = _first_finite(sample, ("angle_deg", "position_deg", "angle_degrees"))
        motor = _first_finite(
            sample, ("motor_celsius", "motor_temperature_c", "motor_temp_c")
        )
        driver = _first_finite(
            sample, ("driver_celsius", "driver_temperature_c", "driver_temp_c")
        )
        if angle is None or motor is None or driver is None:
            return None
        return angle, motor, driver

    def _evaluate_long_read_failures_locked(self, captured_ns: int) -> None:
        for axis, accumulator in self._joints.items():
            if accumulator.evaluate_read_gap(captured_ns, self.start_ns):
                self._append_event_locked(
                    "long_read_failure",
                    severity="warning",
                    message=f"{axis} 连续30秒未获得完整反馈",
                    data={"axis": axis, "threshold_seconds": 30},
                    captured_ns=captured_ns,
                    write_jsonl=True,
                )

    def record_feedback(
        self,
        samples: Mapping[AxisLike, Mapping[str, Any]],
        *,
        captured_ns: int | None = None,
    ) -> dict[str, Any]:
        """Record one expected 16-axis feedback opportunity.

        Every report axis absent from ``samples`` (or lacking one of the three
        finite values) is counted as a passive missing sample.  Unselected
        joints still retain temperature/angle values, but their stationary
        angle can never fail the run.
        """
        normalized = self._normalize_samples(samples)
        with self._lock:
            self._ensure_open_locked()
            timestamp = self._capture_ns_locked(captured_ns)
            # Evaluate the interval before applying the newly arrived values.
            # Otherwise a sample that returns after a 30-second silence would
            # overwrite ``last_valid_ns`` and hide the preceding failure.
            self._evaluate_long_read_failures_locked(timestamp)
            valid_axes: list[str] = []
            missing_axes: list[str] = []
            payload: dict[str, dict[str, float]] = {}
            for axis, accumulator in self._joints.items():
                sample = normalized.get(axis)
                values = self._sample_values(sample) if sample is not None else None
                if values is None:
                    accumulator.add_missing()
                    missing_axes.append(axis)
                    continue
                angle, motor, driver = values
                became_stationary, zero_temperature_failures = accumulator.add_sample(
                    captured_ns=timestamp,
                    angle_deg=angle,
                    motor_celsius=motor,
                    driver_celsius=driver,
                    session_start_ns=self.start_ns,
                    check_stationary=axis in self.effective_selected_axes,
                )
                valid_axes.append(axis)
                payload[axis] = {
                    "angle_deg": angle,
                    "motor_celsius": motor,
                    "driver_celsius": driver,
                }
                if became_stationary:
                    self._append_event_locked(
                        "long_time_stationary",
                        severity="warning",
                        message=f"{axis} 的60秒角度范围低于0.1度",
                        data={"axis": axis, "window_seconds": 60, "range_deg": 0.1},
                        captured_ns=timestamp,
                        write_jsonl=True,
                    )
                for sensor_name in zero_temperature_failures:
                    self._append_event_locked(
                        "zero_temperature",
                        severity="error",
                        message=f"{axis} {sensor_name}温度连续30秒为0°C",
                        data={
                            "axis": axis,
                            "sensor": sensor_name,
                            "window_seconds": 30,
                            "temperature_celsius": 0.0,
                        },
                        captured_ns=timestamp,
                        write_jsonl=True,
                    )
            record = {
                "record_type": "feedback",
                "captured_ns": timestamp,
                "elapsed_seconds": max(0, timestamp - self.start_ns)
                / NANOSECONDS_PER_SECOND,
                "valid_axes": valid_axes,
                "missing_axes": missing_axes,
                "samples": payload,
            }
            self._write_jsonl_locked(record)
            return _safe_json(record)

    def record_feedback_missing(
        self,
        reason: str,
        *,
        axes: Iterable[AxisLike] | None = None,
        captured_ns: int | None = None,
    ) -> dict[str, Any]:
        """Record a passive missing opportunity; never raises a stop signal."""
        target_axes = (
            set(ALL_AXES)
            if axes is None
            else set(_axis_set(axes)) & set(ALL_AXES)
        )
        with self._lock:
            self._ensure_open_locked()
            timestamp = self._capture_ns_locked(captured_ns)
            for axis in target_axes:
                self._joints[axis].add_missing()
            self._evaluate_long_read_failures_locked(timestamp)
            record = {
                "record_type": "feedback_missing",
                "captured_ns": timestamp,
                "elapsed_seconds": max(0, timestamp - self.start_ns)
                / NANOSECONDS_PER_SECOND,
                "reason": str(reason),
                "axes": sorted(target_axes),
            }
            self._write_jsonl_locked(record)
            return _safe_json(record)

    def _joint_report_locked(self, axis: str, ended_ns: int) -> dict[str, Any]:
        accumulator = self._joints[axis]
        accumulator.evaluate_read_gap(ended_ns, self.start_ns)
        completeness = (
            accumulator.sample_count / accumulator.opportunities
            if accumulator.opportunities
            else 0.0
        )
        missing_rate = 1.0 - completeness if accumulator.opportunities else 1.0
        angle_range = (
            accumulator.angle.maximum - accumulator.angle.minimum
            if accumulator.angle.maximum is not None
            and accumulator.angle.minimum is not None
            else None
        )
        longest_seconds = accumulator.longest_interval_ns / NANOSECONDS_PER_SECOND
        reasons: list[str] = []
        completeness_warning = False
        if completeness < MINIMUM_COMPLETENESS:
            reasons.append(
                "从未获得完整数据"
                if accumulator.sample_count == 0
                else f"记录完整率低于20%（{completeness:.2%}）"
            )
        elif completeness <= NORMAL_COMPLETENESS:
            completeness_warning = True
        if accumulator.stationary:
            reasons.append("存在60秒角度范围低于0.1度的长时间不动")
        if accumulator.long_read_failure:
            reasons.append("存在连续30秒无完整数据")
        if accumulator.motor_zero_temperature_failure:
            reasons.append("电机温度连续30秒为0°C")
        if accumulator.driver_zero_temperature_failure:
            reasons.append("驱动器温度连续30秒为0°C")
        if reasons:
            assessment = "failed"
        elif completeness_warning:
            assessment = "warning"
            reasons.append(f"记录完整率为20%～80%，预警（{completeness:.2%}）")
        else:
            assessment = "normal"
        return {
            "selected_for_motion": axis in self.effective_selected_axes,
            "sample_count": accumulator.sample_count,
            "expected_records": accumulator.opportunities,
            "missing_records": accumulator.missing_count,
            "angle_initial_deg": accumulator.angle.initial,
            "angle_final_deg": accumulator.angle.final,
            "angle_min_deg": accumulator.angle.minimum,
            "angle_max_deg": accumulator.angle.maximum,
            "angle_range_deg": angle_range,
            "motor_temperature_initial_c": accumulator.motor_temperature.initial,
            "motor_temperature_final_c": accumulator.motor_temperature.final,
            "motor_temperature_average_c": _average(
                accumulator.motor_temperature.total, accumulator.motor_temperature.count
            ),
            "motor_temperature_max_c": accumulator.motor_temperature.maximum,
            "driver_temperature_initial_c": accumulator.driver_temperature.initial,
            "driver_temperature_final_c": accumulator.driver_temperature.final,
            "driver_temperature_average_c": _average(
                accumulator.driver_temperature.total,
                accumulator.driver_temperature.count,
            ),
            "driver_temperature_max_c": accumulator.driver_temperature.maximum,
            "completeness": completeness,
            "passive_missing_rate": missing_rate,
            "longest_read_interval_seconds": longest_seconds,
            "long_time_stationary": accumulator.stationary,
            "long_time_read_failure": accumulator.long_read_failure,
            "motor_zero_temperature_failure": (
                accumulator.motor_zero_temperature_failure
            ),
            "driver_zero_temperature_failure": (
                accumulator.driver_zero_temperature_failure
            ),
            "assessment": assessment,
            "reasons": reasons,
        }

    def _verdict_reasons_locked(
        self,
        *,
        ended_ns: int,
        stop_reason: str,
        stop_confirmed: bool,
        joint_stats: Mapping[str, Mapping[str, Any]],
    ) -> list[str]:
        reasons: list[str] = []
        if not stop_confirmed:
            reasons.append("停止未确认")

        actual_ns = max(0, ended_ns - self.start_ns)
        if self._planned_ns is not None:
            if actual_ns < self._planned_ns:
                reasons.append("定时运行提前结束")
            if stop_reason not in TIMED_SUCCESS_STOP_REASONS:
                reasons.append(f"定时运行停止原因不是到点完成：{stop_reason}")
        elif stop_reason not in UNTIMED_NORMAL_STOP_REASONS:
            reasons.append(f"不限时运行异常结束：{stop_reason}")

        for event in self._events:
            if event["severity"] == "error":
                message = event["message"] or event["event_type"]
                reasons.append(f"错误事件：{message}")

        for axis in ALL_AXES:
            stats = joint_stats[axis]
            if stats["assessment"] != "failed":
                continue
            for reason in stats["reasons"]:
                reasons.append(f"{axis}：{reason}")
        return list(dict.fromkeys(reasons))

    def _summary_text(self, report: Mapping[str, Any]) -> str:
        headline_findings = self._summary_headline_findings(report)
        lines = [
            "CD1 定时运行稳定性报告",
            "",
            "一眼结论：",
            *(f"- {finding}" for finding in headline_findings),
            "",
            f"运行编号：{report['run_id']}",
            f"最终结果：{'成功' if report['result'] == 'success' else '失败'}",
            f"开始时间：{report['start']}",
            f"结束时间：{report['end']}",
            f"计划时长：{report['planned_seconds'] if report['planned_seconds'] is not None else '不限时'}",
            f"实际时长：{report['actual_seconds']:.3f} 秒",
            f"停止原因：{report['stop_reason']}",
            f"停止确认：{'是' if report['stop_confirmed'] else '否'}",
            f"选中关节：{', '.join(report['selected_axes']) or '无'}",
            f"硬熔断关节：{', '.join(report['hard_fused_axes']) or '无'}",
            "",
            "最终原因：",
        ]
        if report["reasons"]:
            lines.extend(
                f"- {_humanize_axis_codes(reason)}" for reason in report["reasons"]
            )
        else:
            lines.append("- 无错误，停止确认且数据充分")
        lines.extend(["", "关节统计："])
        for axis, stats in sorted(report["joint_stats"].items()):
            leg, joint = int(axis[1]), int(axis[3])
            angle_range = (
                f"{stats['angle_range_deg']:.3f}°"
                if stats["angle_range_deg"] is not None
                else "无数据"
            )
            motor_average = (
                f"{stats['motor_temperature_average_c']:.2f}°C"
                if stats["motor_temperature_average_c"] is not None
                else "无数据"
            )
            motor_maximum = (
                f"{stats['motor_temperature_max_c']:.2f}°C"
                if stats["motor_temperature_max_c"] is not None
                else "无数据"
            )
            driver_average = (
                f"{stats['driver_temperature_average_c']:.2f}°C"
                if stats["driver_temperature_average_c"] is not None
                else "无数据"
            )
            driver_maximum = (
                f"{stats['driver_temperature_max_c']:.2f}°C"
                if stats["driver_temperature_max_c"] is not None
                else "无数据"
            )
            lines.append(
                f"- {axis_display_name(leg, joint)}（{axis}）：{stats['assessment']}；"
                f"样本 {stats['sample_count']}/"
                f"{stats['expected_records']}; 完整率 {stats['completeness']:.2%}; "
                f"最长间隔 {stats['longest_read_interval_seconds']:.3f} 秒; "
                f"角度范围 {angle_range}；电机平均/最高 {motor_average}/{motor_maximum}；"
                f"驱动器平均/最高 {driver_average}/{driver_maximum}"
            )
        lines.extend(
            [
                "",
                f"温度日志：{report['temperature_log_path'] or '未提供'}",
                f"运动日志：{report['motion_log_path'] or '未提供'}",
                f"增量日志：{report['incremental_jsonl_path']}",
                f"结构化报告：{report['json_path']}",
            ]
        )
        return "\n".join(lines) + "\n"

    def _summary_headline_findings(
        self,
        report: Mapping[str, Any],
    ) -> list[str]:
        joint_stats = report.get("joint_stats")
        stats_by_axis = (
            joint_stats if isinstance(joint_stats, Mapping) else {}
        )
        if report.get("result") == "success":
            return [
                f"全部成功：本次实际测试的 {len(stats_by_axis)} 个关节均完成，"
                "未发现失败项。"
            ]

        findings: list[str] = []
        for raw_event in report.get("events") or []:
            if not isinstance(raw_event, Mapping) or raw_event.get("severity") != "error":
                continue
            event_type = str(raw_event.get("event_type") or "")
            message = str(raw_event.get("message") or event_type or "未知错误")
            data = raw_event.get("data")
            event_data = data if isinstance(data, Mapping) else {}
            if event_type == "high_temperature":
                maximum = _finite_number(event_data.get("maximum_celsius"))
                limit = _finite_number(
                    event_data.get("hard_limit_celsius")
                    if event_data.get("hard_limit_celsius") is not None
                    else event_data.get("configured_limit_celsius")
                )
                axis = str(event_data.get("axis") or "")
                sensor = str(event_data.get("sensor") or "")
                subject = (
                    _humanize_axis_codes(axis) + (f" {sensor}" if sensor else "")
                    if axis
                    else "本次运行"
                )
                if maximum is not None and limit is not None:
                    findings.append(
                        f"{subject}温度超过阈值：最高 {maximum:.1f}°C，"
                        f"阈值 {limit:.1f}°C。"
                    )
                else:
                    findings.append(_humanize_axis_codes(message))
            else:
                findings.append("错误：" + _humanize_axis_codes(message))

        for axis, raw_stats in sorted(stats_by_axis.items()):
            if not isinstance(raw_stats, Mapping):
                continue
            axis_name = _humanize_axis_codes(str(axis))
            sample_count = int(raw_stats.get("sample_count") or 0)
            completeness = _finite_number(raw_stats.get("completeness"))
            if sample_count == 0:
                findings.append(f"{axis_name}：未获得任何完整温度/角度数据。")
            if completeness is not None and 0.0 < completeness < MINIMUM_COMPLETENESS:
                findings.append(
                    f"{axis_name}记录完整率低于20%：{completeness:.2%}，判定失败。"
                )
            elif completeness is not None and MINIMUM_COMPLETENESS <= completeness <= NORMAL_COMPLETENESS:
                findings.append(
                    f"{axis_name}记录完整率为20%～80%：{completeness:.2%}，预警。"
                )
            if bool(raw_stats.get("long_time_stationary")):
                angle_range = _finite_number(raw_stats.get("angle_range_deg"))
                range_text = (
                    f"，本次总角度范围 {angle_range:.3f}°"
                    if angle_range is not None
                    else ""
                )
                findings.append(
                    f"{axis_name}长时间不动：存在60秒角度范围低于0.1°{range_text}。"
                )
            if bool(raw_stats.get("long_time_read_failure")):
                findings.append(f"{axis_name}：存在连续30秒无完整数据。")
            if bool(raw_stats.get("motor_zero_temperature_failure")):
                findings.append(f"{axis_name}：电机温度连续30秒为0°C。")
            if bool(raw_stats.get("driver_zero_temperature_failure")):
                findings.append(f"{axis_name}：驱动器温度连续30秒为0°C。")

        planned = _finite_number(report.get("planned_seconds"))
        actual = _finite_number(report.get("actual_seconds"))
        if planned is not None and actual is not None and actual < planned:
            findings.append(
                f"定时运行提前结束：计划 {planned:.3f} 秒，实际 {actual:.3f} 秒。"
            )
        if not bool(report.get("stop_confirmed")):
            findings.append("控制进程停止未确认，必须现场确认设备状态。")

        if not findings:
            findings.extend(
                _humanize_axis_codes(str(reason))
                for reason in report.get("reasons") or ["失败原因未提供"]
            )
        return list(dict.fromkeys(findings))

    @staticmethod
    def _write_atomic(path: Path, content: str) -> None:
        temporary = path.with_suffix(path.suffix + ".tmp")
        temporary.write_text(content, encoding="utf-8", newline="\n")
        temporary.replace(path)

    def _close_incremental_writer_locked(self) -> None:
        if self._writer_closed:
            return
        try:
            self._writer.close()
        finally:
            # Even when close reports an I/O error, retrying a write through
            # this stream is unsafe.  Final artifact retries must never touch
            # the incremental stream again.
            self._writer_closed = True

    def _write_session_end_once_locked(self, report: Mapping[str, Any]) -> None:
        if self._session_end_attempted:
            return
        # Mark before writing.  If write/flush fails after a partial OS write,
        # retrying could append a second session_end and corrupt recovery
        # semantics.  At-most-once is preferable to an ambiguous duplicate.
        self._session_end_attempted = True
        try:
            self._write_jsonl_locked(
                {
                    "record_type": "session_end",
                    "captured_ns": report["end_monotonic_ns"],
                    "result": report["result"],
                    "stop_reason": report["stop_reason"],
                    "stop_confirmed": report["stop_confirmed"],
                    "reasons": report["reasons"],
                }
            )
        finally:
            self._close_incremental_writer_locked()

    def _materialize_final_report_locked(self, report: Mapping[str, Any]) -> None:
        if not self._json_materialized:
            self._write_atomic(
                self.json_path,
                json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
                + "\n",
            )
            self._json_materialized = True
        if not self._summary_materialized:
            self._write_atomic(self.summary_text_path, self._summary_text(report))
            self._summary_materialized = True

    def finalize(
        self,
        *,
        stop_reason: str,
        stop_confirmed: bool,
        ended_ns: int | None = None,
        temperature_log_path: str | Path | None = None,
        motion_log_path: str | Path | None = None,
    ) -> dict[str, Any]:
        """Freeze the session and atomically materialize JSON and Chinese TXT.

        Statistics, verdict, and ``session_end`` are frozen exactly once.  If
        either final artifact fails to materialize, a later call retries only
        the missing artifact and never writes the already-closed JSONL stream.
        Once both files exist, repeated calls only return a defensive copy.
        """
        with self._lock:
            if self._final_report is None:
                timestamp = self._capture_ns_locked(ended_ns)
                self._evaluate_long_read_failures_locked(timestamp)
                if temperature_log_path is not None:
                    self.temperature_log_path = str(
                        Path(temperature_log_path).expanduser().resolve()
                    )
                if motion_log_path is not None:
                    self.motion_log_path = str(
                        Path(motion_log_path).expanduser().resolve()
                    )
                normalized_stop_reason = str(stop_reason).strip() or "unknown"
                joint_stats = {
                    axis: self._joint_report_locked(axis, timestamp)
                    for axis in ALL_AXES
                }
                reasons = self._verdict_reasons_locked(
                    ended_ns=timestamp,
                    stop_reason=normalized_stop_reason,
                    stop_confirmed=bool(stop_confirmed),
                    joint_stats=joint_stats,
                )
                end_wall = self._wall_clock_value(self._wall_clock())
                self._final_report = {
                    "schema_version": 1,
                    "run_id": self.run_id,
                    "result": "success" if not reasons else "failure",
                    "reasons": reasons,
                    "start": _iso_datetime(self.start_wall),
                    "end": _iso_datetime(end_wall),
                    "start_monotonic_ns": self.start_ns,
                    "end_monotonic_ns": timestamp,
                    "planned_seconds": self.planned_seconds,
                    "actual_seconds": max(0, timestamp - self.start_ns)
                    / NANOSECONDS_PER_SECOND,
                    "selected_axes": sorted(self.selected_axes),
                    "hard_fused_axes": sorted(self.hard_fused_axes),
                    "effective_selected_axes": sorted(self.effective_selected_axes),
                    "stop_reason": normalized_stop_reason,
                    "stop_confirmed": bool(stop_confirmed),
                    "joint_stats": joint_stats,
                    "events": list(self._events),
                    "temperature_log_path": self.temperature_log_path,
                    "motion_log_path": self.motion_log_path,
                    "summary_text_path": str(self.summary_text_path),
                    "json_path": str(self.json_path),
                    "incremental_jsonl_path": str(self.incremental_jsonl_path),
                }
                # Freeze before any final I/O.  A failure from this point on
                # cannot admit new samples or recalculate a different verdict.
                self._write_session_end_once_locked(self._final_report)

            report = self._final_report
            assert report is not None
            self._materialize_final_report_locked(report)
            return json.loads(json.dumps(report, ensure_ascii=False))

    @property
    def finalized(self) -> bool:
        with self._lock:
            return self._final_report is not None

    @property
    def report_materialized(self) -> bool:
        """Whether both final artifacts have been written successfully."""
        with self._lock:
            return (
                self._final_report is not None
                and self._json_materialized
                and self._summary_materialized
            )

    @property
    def events(self) -> list[dict[str, Any]]:
        with self._lock:
            return json.loads(json.dumps(self._events, ensure_ascii=False))


def load_recoverable_records(path: str | Path) -> list[dict[str, Any]]:
    """Read complete JSONL records, ignoring only a truncated final line.

    A malformed non-final line is considered corruption and raises
    :class:`json.JSONDecodeError`; this prevents silently hiding middle-file
    damage while allowing recovery after a process dies during its last write.
    """
    source = Path(path)
    raw_lines = source.read_text(encoding="utf-8").splitlines()
    records: list[dict[str, Any]] = []
    for index, line in enumerate(raw_lines):
        if not line.strip():
            continue
        try:
            value = json.loads(line)
        except json.JSONDecodeError:
            if index == len(raw_lines) - 1:
                break
            raise
        if not isinstance(value, dict):
            raise TypeError(f"JSONL record {index + 1} is not an object")
        records.append(value)
    return records
