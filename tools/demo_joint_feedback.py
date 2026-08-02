from __future__ import annotations

"""Standalone console demo for exact CD1 16-joint feedback.

This is deliberately not connected to the Qt main program. It only subscribes
to existing feedback, decodes on the PC, and periodically prints a 16-row
table. No service call, publisher, power command or robot-side file is used.
"""

import argparse
import signal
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
)
from tools.live_joint_feedback import StreamStatistics


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Standalone read-only demo of all 16 joint angles and reported "
            "torques. Reported torque is not a calibrated external force."
        )
    )
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--display-rate", type=float, default=2.0)
    parser.add_argument("--connect-timeout", type=float, default=25.0)
    args = parser.parse_args()
    if not 5.0 <= args.seconds <= 3600.0:
        parser.error("--seconds must be between 5 and 3600")
    if not 0.5 <= args.display_rate <= 10.0:
        parser.error("--display-rate must be between 0.5 and 10 Hz")
    if not 5.0 <= args.connect_timeout <= 60.0:
        parser.error("--connect-timeout must be between 5 and 60")

    settings = load_cd1_connection_defaults()
    tracker = JointSessionTracker()
    stats = StreamStatistics(expected_source_interval_seconds=0.1)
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
        sample_interval=0.095,
        stale_timeout=3.0,
    )
    display_interval = 1.0 / args.display_rate
    next_display_at = 0.0
    errors: list[str] = []
    stable_locked = False
    candidate_frames = 0
    candidate_source_timestamp_ns: int | None = None
    stable_event = threading.Event()
    run_timer: threading.Timer | None = None
    connect_timer: threading.Timer

    def received(snapshot: JointFeedbackSnapshot) -> None:
        nonlocal next_display_at, stable_locked, candidate_frames
        nonlocal candidate_source_timestamp_ns, run_timer
        source_time = snapshot.source_timestamp_ns
        if not stable_locked:
            delta_ns = (
                None
                if source_time is None
                or candidate_source_timestamp_ns is None
                else source_time - candidate_source_timestamp_ns
            )
            if delta_ns is not None and 0 < delta_ns <= 150_000_000:
                candidate_frames += 1
            else:
                candidate_frames = 1
            candidate_source_timestamp_ns = source_time
            if candidate_frames < 3:
                return
            stable_locked = True
            stable_event.set()
            tracker.reset()
            connect_timer.cancel()
            run_timer = threading.Timer(args.seconds, monitor.stop)
            run_timer.daemon = True
            run_timer.start()
            print(
                "DEMO_STREAM_LOCKED consecutive_frames=3 "
                f"stable_test_seconds={args.seconds:g}",
                flush=True,
            )
        tracked = tracker.update(snapshot)
        stats.add(tracked)
        now = time.monotonic()
        if now < next_display_at:
            return
        next_display_at = now + display_interval
        print(
            "\n"
            f"DEMO_FRAME sample={stats.samples} "
            f"source_frame={tracked.source_frame_id} "
            f"source_ns={tracked.source_timestamp_ns} "
            f"status_ok={int(tracked.all_status_ok)}",
            flush=True,
        )
        print(
            " Leg Joint   Position(rad)   Delta(rad)  "
            "Velocity(rad/s)  Torque(Nm)  DeltaTorque  Status",
            flush=True,
        )
        for (leg, joint), value in sorted(tracked.joints.items()):
            raw = value.raw
            print(
                f" {leg:>3} {joint:>5} "
                f"{raw.position_rad:+15.6f} "
                f"{value.displacement_from_start_rad:+12.6f} "
                f"{raw.velocity_rad_s:+16.6f} "
                f"{raw.measured_torque_nm:+11.6f} "
                f"{value.torque_change_from_start_nm:+12.6f} "
                f"0x{raw.status_word:04X}",
                flush=True,
            )

    def state_changed(message: str) -> None:
        print(f"DEMO_STATE {message}", file=sys.stderr, flush=True)

    def failed(exc: Exception) -> None:
        errors.append(str(exc))
        del errors[:-32]
        print(f"DEMO_RETRY {exc}", file=sys.stderr, flush=True)

    connect_timer = threading.Timer(args.connect_timeout, monitor.stop)
    connect_timer.daemon = True
    connect_timer.start()

    previous_handlers: dict[int, object] = {}

    def stop_requested(_signum: int, _frame: object) -> None:
        monitor.stop()

    for signal_name in ("SIGINT", "SIGTERM"):
        signum = getattr(signal, signal_name, None)
        if signum is not None:
            previous_handlers[signum] = signal.signal(signum, stop_requested)

    try:
        print(
            "DEMO_START mode=read_only joints=16 source=/JOINTS_DATA_10HZ "
            "backend_only=1",
            flush=True,
        )
        monitor.run(received, state_changed, failed)
    finally:
        connect_timer.cancel()
        if run_timer is not None:
            run_timer.cancel()
        monitor.stop()
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)  # type: ignore[arg-type]

    print(stats.summary(len(errors)), flush=True)
    print(
        "DEMO_NOTE measured_torque_nm=设备原始反馈；"
        "torque_change_from_start_nm=相对首帧变化，不等于已标定外力",
        flush=True,
    )
    passed = (
        stats.samples > 0
        and stable_event.is_set()
        and len(stats.minimum_positions) == 16
        and stats.bad_status_samples == 0
        and stats.source_time_regressions == 0
        and stats.source_stall_events == 0
        and stats.active_rate_hz >= 8.0
        and not errors
    )
    print(
        f"DEMO_RESULT {'PASS' if passed else 'FAIL'} "
        f"samples={stats.samples} joints={len(stats.minimum_positions)}",
        flush=True,
    )
    return 0 if passed else 3


if __name__ == "__main__":
    raise SystemExit(main())
