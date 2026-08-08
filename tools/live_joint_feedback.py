from __future__ import annotations

"""Stream exact 16-joint position, velocity and measured torque on the PC.

The program is read-only. It starts no motion mode, publishes no ROS message,
calls no service, and writes nothing to the robot. JSONL is suitable for a
future backend consumer; compact and summary modes are intended for operators.
"""

import argparse
import json
import os
import signal
import statistics
import sys
import threading
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.joint_feedback import (
    JointFeedbackSnapshot,
    JointFeedbackStreamClient,
    JointSessionTracker,
    TrackedJointFeedbackSnapshot,
)


def current_process_memory_bytes() -> tuple[int, int] | None:
    """Return current working-set/private bytes without a third-party module."""
    if os.name != "nt":
        return None
    import ctypes
    from ctypes import wintypes

    size_type = ctypes.c_size_t

    class ProcessMemoryCountersEx(ctypes.Structure):
        _fields_ = [
            ("cb", wintypes.DWORD),
            ("PageFaultCount", wintypes.DWORD),
            ("PeakWorkingSetSize", size_type),
            ("WorkingSetSize", size_type),
            ("QuotaPeakPagedPoolUsage", size_type),
            ("QuotaPagedPoolUsage", size_type),
            ("QuotaPeakNonPagedPoolUsage", size_type),
            ("QuotaNonPagedPoolUsage", size_type),
            ("PagefileUsage", size_type),
            ("PeakPagefileUsage", size_type),
            ("PrivateUsage", size_type),
        ]

    counters = ProcessMemoryCountersEx()
    counters.cb = ctypes.sizeof(counters)
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    psapi = ctypes.WinDLL("psapi", use_last_error=True)
    kernel32.GetCurrentProcess.restype = wintypes.HANDLE
    psapi.GetProcessMemoryInfo.argtypes = (
        wintypes.HANDLE,
        ctypes.c_void_p,
        wintypes.DWORD,
    )
    psapi.GetProcessMemoryInfo.restype = wintypes.BOOL
    handle = kernel32.GetCurrentProcess()
    ok = psapi.GetProcessMemoryInfo(
        handle,
        ctypes.byref(counters),
        counters.cb,
    )
    if not ok:
        return None
    return int(counters.WorkingSetSize), int(counters.PrivateUsage)


def snapshot_record(snapshot: TrackedJointFeedbackSnapshot) -> dict[str, object]:
    joints = []
    for (leg, joint), tracked in sorted(snapshot.joints.items()):
        raw = tracked.raw
        joints.append(
            {
                "leg": leg,
                "joint": joint,
                "name": raw.name,
                "data_id": raw.data_id,
                "status_word": raw.status_word,
                "status_ok": raw.status_ok,
                "position_rad": raw.position_rad,
                "displacement_from_start_rad": (
                    tracked.displacement_from_start_rad
                ),
                "velocity_rad_s": raw.velocity_rad_s,
                "measured_torque_nm": raw.measured_torque_nm,
                "torque_magnitude_nm": raw.torque_magnitude_nm,
                "torque_change_from_start_nm": (
                    tracked.torque_change_from_start_nm
                ),
                "motor_celsius": raw.motor_celsius,
                "driver_celsius": raw.driver_celsius,
            }
        )
    return {
        "captured_at": snapshot.captured_at.isoformat(),
        "control_host": snapshot.control_host,
        "capture_frames": snapshot.frames,
        "source_frame_id": snapshot.source_frame_id,
        "source_timestamp_ns": snapshot.source_timestamp_ns,
        "elapsed_source_seconds": snapshot.elapsed_source_seconds,
        "joint_count": len(joints),
        "all_status_ok": snapshot.all_status_ok,
        "joints": joints,
    }


class StreamStatistics:
    def __init__(
        self,
        expected_source_interval_seconds: float | None = 0.1,
    ) -> None:
        self.expected_source_interval_seconds = (
            expected_source_interval_seconds
        )
        self.samples = 0
        self.first_received_at: float | None = None
        self.last_received_at: float | None = None
        self.last_source_timestamp_ns: int | None = None
        self.source_gaps_seconds: list[float] = []
        self.source_time_regressions = 0
        self.source_gap_events = 0
        self.source_stall_events = 0
        self.estimated_missed_source_frames = 0
        self.bad_status_samples = 0
        self.minimum_positions: dict[tuple[int, int], float] = {}
        self.maximum_positions: dict[tuple[int, int], float] = {}
        self.maximum_torque_magnitudes: dict[tuple[int, int], float] = {}

    def add(self, snapshot: TrackedJointFeedbackSnapshot) -> None:
        now = time.monotonic()
        self.samples += 1
        self.first_received_at = self.first_received_at or now
        self.last_received_at = now
        if not snapshot.all_status_ok:
            self.bad_status_samples += 1
        source_time = snapshot.source_timestamp_ns
        if source_time is not None and self.last_source_timestamp_ns is not None:
            delta_ns = source_time - self.last_source_timestamp_ns
            if delta_ns <= 0:
                self.source_time_regressions += 1
            else:
                gap = delta_ns / 1_000_000_000.0
                self.source_gaps_seconds.append(gap)
                if len(self.source_gaps_seconds) > 4096:
                    del self.source_gaps_seconds[:-4096]
                expected = self.expected_source_interval_seconds
                if expected is not None and gap > expected * 1.5:
                    self.source_gap_events += 1
                    self.estimated_missed_source_frames += max(
                        1,
                        round(gap / expected) - 1,
                    )
                if gap > 0.25:
                    self.source_stall_events += 1
        if source_time is not None:
            self.last_source_timestamp_ns = source_time
        for key, tracked in snapshot.joints.items():
            raw = tracked.raw
            self.minimum_positions[key] = min(
                self.minimum_positions.get(key, raw.position_rad),
                raw.position_rad,
            )
            self.maximum_positions[key] = max(
                self.maximum_positions.get(key, raw.position_rad),
                raw.position_rad,
            )
            self.maximum_torque_magnitudes[key] = max(
                self.maximum_torque_magnitudes.get(
                    key,
                    raw.torque_magnitude_nm,
                ),
                raw.torque_magnitude_nm,
            )

    @property
    def active_rate_hz(self) -> float:
        if (
            self.samples < 2
            or self.first_received_at is None
            or self.last_received_at is None
            or self.last_received_at <= self.first_received_at
        ):
            return 0.0
        return (self.samples - 1) / (
            self.last_received_at - self.first_received_at
        )

    def summary(self, errors: int) -> str:
        gaps = self.source_gaps_seconds
        gap_median = statistics.median(gaps) if gaps else 0.0
        gap_max = max(gaps, default=0.0)
        max_torque = max(self.maximum_torque_magnitudes.values(), default=0.0)
        max_span = max(
            (
                self.maximum_positions[key] - self.minimum_positions[key]
                for key in self.minimum_positions
            ),
            default=0.0,
        )
        return (
            f"JOINT_STREAM_SUMMARY samples={self.samples} "
            f"active_rate={self.active_rate_hz:.2f}Hz "
            f"source_gap_median={gap_median:.6f}s "
            f"source_gap_max={gap_max:.6f}s "
            f"source_time_regressions={self.source_time_regressions} "
            f"source_gap_events={self.source_gap_events} "
            f"source_stall_events={self.source_stall_events} "
            f"estimated_missed_source_frames="
            f"{self.estimated_missed_source_frames} "
            f"bad_status_samples={self.bad_status_samples} "
            f"max_position_span={max_span:.9f}rad "
            f"max_torque_magnitude={max_torque:.6f}Nm "
            f"errors={errors}"
        )


def _compact_line(snapshot: TrackedJointFeedbackSnapshot) -> str:
    values = []
    for (leg, joint), tracked in sorted(snapshot.joints.items()):
        raw = tracked.raw
        values.append(
            f"L{leg}J{joint}:"
            f"p={raw.position_rad:+.6f},"
            f"d={tracked.displacement_from_start_rad:+.6f},"
            f"v={raw.velocity_rad_s:+.6f},"
            f"t={raw.measured_torque_nm:+.6f},"
            f"dt={tracked.torque_change_from_start_nm:+.6f},"
            f"s={raw.status_word}"
        )
    return (
        f"JOINT_FRAME source={snapshot.source_frame_id} "
        f"source_ns={snapshot.source_timestamp_ns} "
        + " ".join(values)
    )


def main() -> int:
    process_cpu_started = time.process_time()
    process_wall_started = time.monotonic()
    parser = argparse.ArgumentParser(
        description=(
            "Read-only 16-joint backend: position(rad), velocity(rad/s), "
            "reported torque(Nm), temperature and changes from session start."
        )
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=0.0,
        help="run duration; 0 means until Ctrl+C",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=10.0,
        help="maximum emitted snapshot rate in Hz (1..10, source is 10 Hz)",
    )
    parser.add_argument(
        "--format",
        choices=("jsonl", "compact", "sample", "summary"),
        default="jsonl",
        help=(
            "stdout format; sample emits the first complete JSON frame only; "
            "diagnostics and final summary use stderr"
        ),
    )
    args = parser.parse_args()
    if args.seconds < 0 or args.seconds > 86400:
        parser.error("--seconds must be between 0 and 86400")
    if not 1.0 <= args.rate <= 10.0:
        parser.error("--rate must be between 1 and 10 Hz")

    settings = load_cd1_connection_defaults()
    tracker = JointSessionTracker()
    stats = StreamStatistics(
        expected_source_interval_seconds=(
            0.1 if args.rate >= 9.5 else None
        )
    )
    errors: list[str] = []
    monitor = JointFeedbackStreamClient(
        identity_host=str(settings["host"]),
        port=int(settings["port"]),
        username=str(settings["username"]),
        auth_mode="password",
        password=str(settings["ssh_password"]),
        key_path="",
        known_hosts_path=ROOT / "test-data" / "joint_feedback_known_hosts",
        sudo_password=str(settings["sudo_password"]),
        source_identity_host=str(settings["identity_host"]),
        fallback_hosts=(str(settings["identity_host"]),),
        # The device publishes at nominally 10 Hz with sub-millisecond
        # scheduling jitter. A 95 ms limiter keeps every genuine 10 Hz source
        # frame instead of occasionally dropping one at an exact 100 ms edge.
        sample_interval=(
            0.095 if args.rate >= 9.5 else 1.0 / args.rate
        ),
        stale_timeout=3.0,
        process_tap_source_path=(
            ROOT / "payload" / "cd1_process_memory_temperature.py"
        ),
    )

    def received(snapshot: JointFeedbackSnapshot) -> None:
        tracked = tracker.update(snapshot)
        stats.add(tracked)
        if args.format == "jsonl":
            print(
                json.dumps(
                    snapshot_record(tracked),
                    ensure_ascii=False,
                    separators=(",", ":"),
                ),
                flush=True,
            )
        elif args.format == "compact":
            print(_compact_line(tracked), flush=True)
        elif args.format == "sample" and stats.samples == 1:
            print(
                json.dumps(
                    snapshot_record(tracked),
                    ensure_ascii=False,
                    separators=(",", ":"),
                ),
                flush=True,
            )
        elif args.format == "summary" and (
            stats.samples == 1
            or stats.samples % max(1, round(args.rate * 5)) == 0
        ):
            maximum = max(
                value.raw.torque_magnitude_nm
                for value in tracked.joints.values()
            )
            print(
                f"JOINT_LIVE samples={stats.samples} joints=16 "
                f"status_ok={int(tracked.all_status_ok)} "
                f"max_torque={maximum:.6f}Nm",
                flush=True,
            )

    def state_changed(message: str) -> None:
        print(f"JOINT_STREAM_STATE {message}", file=sys.stderr, flush=True)

    def failed(exc: Exception) -> None:
        errors.append(str(exc))
        del errors[:-64]
        print(f"JOINT_STREAM_RETRY {exc}", file=sys.stderr, flush=True)

    timer: threading.Timer | None = None
    if args.seconds > 0:
        timer = threading.Timer(args.seconds, monitor.stop)
        timer.daemon = True
        timer.start()

    previous_handlers: dict[int, object] = {}

    def stop_requested(_signum: int, _frame: object) -> None:
        monitor.stop()

    for signal_name in ("SIGINT", "SIGTERM"):
        signum = getattr(signal, signal_name, None)
        if signum is not None:
            previous_handlers[signum] = signal.signal(signum, stop_requested)

    try:
        monitor.run(received, state_changed, failed)
    finally:
        if timer is not None:
            timer.cancel()
        monitor.stop()
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)  # type: ignore[arg-type]

    print(stats.summary(len(errors)), file=sys.stderr, flush=True)
    memory = current_process_memory_bytes()
    memory_text = (
        "working_set_mb=unavailable private_mb=unavailable"
        if memory is None
        else (
            f"working_set_mb={memory[0] / 1_048_576:.2f} "
            f"private_mb={memory[1] / 1_048_576:.2f}"
        )
    )
    print(
        "JOINT_PROCESS_RESOURCE "
        f"{memory_text} "
        f"cpu_seconds={time.process_time() - process_cpu_started:.3f} "
        f"wall_seconds={time.monotonic() - process_wall_started:.3f}",
        file=sys.stderr,
        flush=True,
    )
    if stats.samples == 0:
        return 2
    if (
        stats.source_time_regressions
        or stats.source_gap_events
        or stats.bad_status_samples
        or errors
        or len(stats.minimum_positions) != 16
    ):
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
