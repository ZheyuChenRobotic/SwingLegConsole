from __future__ import annotations

"""PC-side supervisor for multi-process quick/complete inspections.

The vendor Runtime7 executable reads its joint selection only when a process
starts.  A reliable inspection therefore owns one process per phase.  This
module deliberately contains no Qt and no SSH implementation; production
code supplies the already-authorised RobotConnection callbacks while tests
use a virtual clock and fake process adapter.
"""

from collections import deque
from dataclasses import dataclass, field
import threading
import time
from typing import Callable, Mapping, Sequence

from controller.quick_check import QuickCheckPhase


class InspectionSequenceError(RuntimeError):
    """Raised for a local sequence contract violation."""


@dataclass(frozen=True)
class InspectionSequenceEvent:
    sequence: int
    kind: str
    captured_ns: int
    phase_index: int | None = None
    data: Mapping[str, object] = field(default_factory=dict)


@dataclass(frozen=True)
class InspectionSequenceResult:
    stop_reason: str
    stop_confirmed: bool
    completed_phases: int
    phase_count: int


def phase_axis_mask(axes: Sequence[str]) -> int:
    mask = 0
    for raw in axes:
        axis = str(raw).strip().upper()
        if len(axis) != 4 or axis[0] != "L" or axis[2] != "J":
            raise InspectionSequenceError(f"invalid inspection axis: {raw!r}")
        try:
            leg = int(axis[1])
            joint = int(axis[3])
        except ValueError as exc:
            raise InspectionSequenceError(f"invalid inspection axis: {raw!r}") from exc
        if not 1 <= leg <= 4 or not 1 <= joint <= 4:
            raise InspectionSequenceError(f"inspection axis out of range: {raw!r}")
        mask |= 1 << ((leg - 1) * 4 + joint - 1)
    return mask


class InspectionSequenceSupervisor:
    """Run sequential vendor processes without ever overlapping ownership.

    ``start_stage`` must return only after the vendor motion-start marker and
    the first verified command frame.  ``stop_stage`` must return only after
    the exact PTY has acknowledged Ctrl+C by exiting.  Those two contracts
    make the active-duration clock and the next-process boundary explicit.
    """

    def __init__(
        self,
        phases: Sequence[QuickCheckPhase],
        *,
        hard_fused_axes: Sequence[str],
        prepare: Callable[[], None],
        start_stage: Callable[[QuickCheckPhase, tuple[str, ...], int, threading.Event], None],
        stop_stage: Callable[[], str],
        is_running: Callable[[], bool],
        is_connected: Callable[[], bool],
        command_heartbeat_age: Callable[[], float | None],
        cancel_event: threading.Event | None = None,
        cancel_reason: Callable[[], str] | None = None,
        monotonic: Callable[[], float] = time.monotonic,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
        wait: Callable[[float], bool] | None = None,
        heartbeat_timeout_seconds: float = 2.5,
        poll_interval_seconds: float = 0.05,
    ) -> None:
        self.phases = tuple(phases)
        if not self.phases or any(
            phase.index != index for index, phase in enumerate(self.phases, start=1)
        ):
            raise InspectionSequenceError("inspection phases must be sequential")
        self.hard_fused_axes = frozenset(str(axis).strip().upper() for axis in hard_fused_axes)
        self._prepare = prepare
        self._start_stage = start_stage
        self._stop_stage = stop_stage
        self._is_running = is_running
        self._is_connected = is_connected
        self._command_heartbeat_age = command_heartbeat_age
        self.cancel_event = cancel_event or threading.Event()
        self._cancel_reason = cancel_reason or (lambda: "manual_stop")
        self._monotonic = monotonic
        self._monotonic_ns = monotonic_ns
        self._wait = wait or self.cancel_event.wait
        self.heartbeat_timeout_seconds = max(0.5, float(heartbeat_timeout_seconds))
        self.poll_interval_seconds = max(0.01, min(0.25, float(poll_interval_seconds)))
        self._events: deque[InspectionSequenceEvent] = deque()
        self._event_lock = threading.Lock()
        self._event_sequence = 0
        self._running = False
        self._finished = False

    @property
    def running(self) -> bool:
        return self._running and not self._finished

    def drain_events(self) -> tuple[InspectionSequenceEvent, ...]:
        with self._event_lock:
            events = tuple(self._events)
            self._events.clear()
        return events

    def _emit(
        self,
        kind: str,
        *,
        phase_index: int | None = None,
        captured_ns: int | None = None,
        **data: object,
    ) -> None:
        with self._event_lock:
            self._event_sequence += 1
            self._events.append(
                InspectionSequenceEvent(
                    sequence=self._event_sequence,
                    kind=str(kind),
                    captured_ns=self._monotonic_ns() if captured_ns is None else int(captured_ns),
                    phase_index=phase_index,
                    data=dict(data),
                )
            )

    def _reason(self) -> str:
        return str(self._cancel_reason() or "manual_stop").strip() or "manual_stop"

    def _stop_owned_process(self) -> tuple[bool, str, float]:
        if not self._is_running():
            return True, "already_stopped", 0.0
        started = self._monotonic()
        try:
            acknowledgement = str(self._stop_stage())
        except Exception as exc:
            return False, f"{exc.__class__.__name__}: {exc}", max(0.0, self._monotonic() - started)
        return True, acknowledgement, max(0.0, self._monotonic() - started)

    def run(self) -> InspectionSequenceResult:
        if self._running or self._finished:
            raise InspectionSequenceError("inspection sequence supervisor is single-use")
        self._running = True
        completed = 0
        try:
            self._emit("sequence_preparing", phase_count=len(self.phases))
            if self.cancel_event.is_set():
                reason = self._reason()
                self._emit(
                    "sequence_cancelled",
                    reason=reason,
                    stop_confirmed=not self._is_running(),
                    stop_detail="cancelled_before_prepare",
                    stop_latency_seconds=0.0,
                )
                return InspectionSequenceResult(
                    reason, not self._is_running(), completed, len(self.phases)
                )
            try:
                self._prepare()
            except Exception as exc:
                if self.cancel_event.is_set():
                    confirmed, detail, latency = self._stop_owned_process()
                    reason = self._reason()
                    self._emit(
                        "sequence_cancelled",
                        reason=reason,
                        message=f"{exc.__class__.__name__}: {exc}",
                        stop_confirmed=confirmed,
                        stop_detail=detail,
                        stop_latency_seconds=latency,
                    )
                    return InspectionSequenceResult(
                        reason, confirmed, completed, len(self.phases)
                    )
                self._emit(
                    "sequence_failed",
                    reason="runtime_prepare_failed",
                    message=f"{exc.__class__.__name__}: {exc}",
                    stop_confirmed=not self._is_running(),
                )
                return InspectionSequenceResult(
                    "runtime_prepare_failed", not self._is_running(), completed, len(self.phases)
                )

            for phase in self.phases:
                if self.cancel_event.is_set():
                    confirmed, detail, latency = self._stop_owned_process()
                    reason = self._reason()
                    self._emit(
                        "sequence_cancelled",
                        reason=reason,
                        stop_confirmed=confirmed,
                        stop_detail=detail,
                        stop_latency_seconds=latency,
                    )
                    return InspectionSequenceResult(reason, confirmed, completed, len(self.phases))
                if not self._is_connected():
                    self._emit("sequence_failed", reason="ssh_disconnect", stop_confirmed=False)
                    return InspectionSequenceResult(
                        "ssh_disconnect", False, completed, len(self.phases)
                    )

                effective_axes = tuple(
                    axis for axis in phase.axes if str(axis).upper() not in self.hard_fused_axes
                )
                expected_mask = phase_axis_mask(effective_axes)
                if not effective_axes:
                    now_ns = self._monotonic_ns()
                    self._emit(
                        "stage_skipped",
                        phase_index=phase.index,
                        captured_ns=now_ns,
                        reason="本阶段全部指定关节均被硬熔断，未发送运动",
                        effective_axes=effective_axes,
                        expected_mask=f"0x{expected_mask:04X}",
                    )
                    completed += 1
                    continue

                self._emit(
                    "stage_starting",
                    phase_index=phase.index,
                    display_name=phase.display_name,
                    effective_axes=effective_axes,
                    expected_mask=f"0x{expected_mask:04X}",
                )
                try:
                    self._start_stage(phase, effective_axes, expected_mask, self.cancel_event)
                except Exception as exc:
                    confirmed, detail, latency = self._stop_owned_process()
                    reason = self._reason() if self.cancel_event.is_set() else "stage_start_failed"
                    self._emit(
                        "stage_failed",
                        phase_index=phase.index,
                        reason=reason,
                        message=f"{exc.__class__.__name__}: {exc}",
                        stop_confirmed=confirmed,
                        stop_detail=detail,
                        stop_latency_seconds=latency,
                        started=False,
                    )
                    if self.cancel_event.is_set():
                        return InspectionSequenceResult(reason, confirmed, completed, len(self.phases))
                    if not self._is_connected():
                        return InspectionSequenceResult(
                            "ssh_disconnect", False, completed, len(self.phases)
                        )
                    if not confirmed:
                        return InspectionSequenceResult(
                            "stage_stop_unconfirmed", False, completed, len(self.phases)
                        )
                    completed += 1
                    continue

                started_at = self._monotonic()
                started_ns = self._monotonic_ns()
                self._emit(
                    "stage_started",
                    phase_index=phase.index,
                    captured_ns=started_ns,
                    display_name=phase.display_name,
                    duration_seconds=phase.duration_seconds,
                    effective_axes=effective_axes,
                    expected_mask=f"0x{expected_mask:04X}",
                )
                failure_reason = ""
                failure_message = ""
                heartbeat_warning_active = False
                heartbeat_warning_seen = False
                maximum_heartbeat_age = 0.0
                while True:
                    elapsed = max(0.0, self._monotonic() - started_at)
                    # Avoid a zero-progress busy loop at the floating-point
                    # boundary (also makes virtual-clock tests deterministic).
                    if elapsed + 1e-9 >= phase.duration_seconds:
                        break
                    if self.cancel_event.is_set():
                        failure_reason = self._reason()
                        failure_message = "检测流程收到停止请求"
                        break
                    if not self._is_connected():
                        failure_reason = "ssh_disconnect"
                        failure_message = "阶段运行中SSH连接断开"
                        break
                    if not self._is_running():
                        failure_reason = "remote_process_exit"
                        failure_message = "厂家进程在阶段计划时长结束前退出"
                        break
                    heartbeat_age = self._command_heartbeat_age()
                    if heartbeat_age is not None:
                        maximum_heartbeat_age = max(
                            maximum_heartbeat_age, float(heartbeat_age)
                        )
                    heartbeat_delayed = (
                        heartbeat_age is None
                        or heartbeat_age > self.heartbeat_timeout_seconds
                    )
                    if heartbeat_delayed and not heartbeat_warning_active:
                        heartbeat_warning_active = True
                        heartbeat_warning_seen = True
                        self._emit(
                            "stage_monitoring_warning",
                            phase_index=phase.index,
                            reason="command_stream_observation_delayed",
                            message=(
                                "PC/SSH未及时收到关节指令心跳；远端控制进程仍在运行，"
                                "本阶段按计划继续，不发送Ctrl+C"
                                if heartbeat_age is None
                                else
                                f"PC/SSH关节指令心跳延迟{heartbeat_age:.3f}秒；"
                                "远端控制进程仍在运行，本阶段按计划继续，不发送Ctrl+C"
                            ),
                            heartbeat_age_seconds=heartbeat_age,
                            heartbeat_timeout_seconds=self.heartbeat_timeout_seconds,
                        )
                    elif not heartbeat_delayed and heartbeat_warning_active:
                        heartbeat_warning_active = False
                        self._emit(
                            "stage_monitoring_recovered",
                            phase_index=phase.index,
                            reason="command_stream_observation_recovered",
                            message="PC/SSH关节指令心跳观察已恢复",
                            heartbeat_age_seconds=heartbeat_age,
                        )
                    remaining = max(0.0, phase.duration_seconds - elapsed)
                    self._wait(min(self.poll_interval_seconds, remaining))

                active_ended_ns = self._monotonic_ns()
                if failure_reason == "ssh_disconnect":
                    self._emit(
                        "stage_failed",
                        phase_index=phase.index,
                        captured_ns=active_ended_ns,
                        reason=failure_reason,
                        message=failure_message,
                        stop_confirmed=False,
                        started=True,
                    )
                    return InspectionSequenceResult(
                        "ssh_disconnect", False, completed, len(self.phases)
                    )

                confirmed, detail, stop_latency = self._stop_owned_process()
                if failure_reason or not confirmed:
                    if not failure_reason:
                        failure_reason = "stage_stop_unconfirmed"
                        failure_message = "当前阶段控制进程停止未确认"
                    self._emit(
                        "stage_failed",
                        phase_index=phase.index,
                        captured_ns=active_ended_ns,
                        reason=failure_reason,
                        message=failure_message,
                        stop_confirmed=confirmed,
                        stop_detail=detail,
                        stop_latency_seconds=stop_latency,
                        started=True,
                    )
                    if self.cancel_event.is_set():
                        return InspectionSequenceResult(
                            failure_reason, confirmed, completed, len(self.phases)
                        )
                else:
                    self._emit(
                        "stage_finished",
                        phase_index=phase.index,
                        captured_ns=active_ended_ns,
                        stop_confirmed=confirmed,
                        stop_detail=detail,
                        stop_latency_seconds=stop_latency,
                        command_stream_confirmed=not heartbeat_warning_active,
                        command_monitoring_degraded=heartbeat_warning_seen,
                        maximum_heartbeat_age_seconds=maximum_heartbeat_age,
                    )
                if not confirmed:
                    return InspectionSequenceResult(
                        "stage_stop_unconfirmed", False, completed, len(self.phases)
                    )
                completed += 1

            self._emit(
                "sequence_finished",
                reason="inspection_complete",
                stop_confirmed=not self._is_running(),
                completed_phases=completed,
            )
            return InspectionSequenceResult(
                "inspection_complete", not self._is_running(), completed, len(self.phases)
            )
        finally:
            self._running = False
            self._finished = True
