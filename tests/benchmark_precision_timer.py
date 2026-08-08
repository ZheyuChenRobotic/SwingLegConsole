from __future__ import annotations

"""PC-only benchmark for AbsoluteDeadlineTimer callback observation latency.

This script does not import robot/network/SSH modules and never sends a control
command.  Its result describes only local Python/OS scheduling, not physical
robot stop latency.
"""

import argparse
import statistics
import sys
import threading
from pathlib import Path

REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
if str(REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(REPOSITORY_ROOT))

from controller.precision_timer import AbsoluteDeadlineTimer


def run_benchmark(*, trials: int = 3, duration_seconds: float = 1.0) -> dict:
    if trials <= 0:
        raise ValueError("trials must be positive")
    latencies_ns: list[int] = []
    authoritative_errors_ns: list[int] = []
    planned_ns = round(duration_seconds * 1_000_000_000)
    for _ in range(trials):
        callback_done = threading.Event()
        snapshots = []
        timer = AbsoluteDeadlineTimer()

        def expired(snapshot) -> None:
            snapshots.append(snapshot)
            callback_done.set()

        timer.start(duration_seconds, on_expire=expired)
        if not callback_done.wait(duration_seconds + 2.0):
            raise RuntimeError("local timer callback did not arrive")
        latency = snapshots[0].callback_latency_ns
        assert latency is not None
        latencies_ns.append(latency)
        authoritative_errors_ns.append(abs(snapshots[0].elapsed_ns - planned_ns))

    # The authoritative elapsed value is deadline - start and is independent
    # of when the OS next schedules the callback thread.  Keep callback arrival
    # delay visible as a separate, non-robot measurement.
    return {
        "scope": "PC local timer only; not robot stop latency",
        "trials": trials,
        "duration_seconds": duration_seconds,
        "authoritative_errors_ns": authoritative_errors_ns,
        "maximum_authoritative_relative_error": max(authoritative_errors_ns)
        / planned_ns,
        "latencies_ns": latencies_ns,
        "maximum_callback_observation_latency_ns": max(latencies_ns),
        "mean_callback_observation_latency_ns": statistics.mean(latencies_ns),
        "within_one_per_thousand": max(authoritative_errors_ns) / planned_ns < 0.001,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trials", type=int, default=3)
    parser.add_argument("--duration", type=float, default=1.0)
    args = parser.parse_args()
    result = run_benchmark(trials=args.trials, duration_seconds=args.duration)
    for key, value in result.items():
        print(f"{key}: {value}")
    return 0 if result["within_one_per_thousand"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
