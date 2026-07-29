from __future__ import annotations

import math
import statistics
import sys
from collections import Counter
from pathlib import Path


if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.capture_factory_cycle_packets_v090 import collect_frames, unpack_units
from tools.live_cd1_cycle_acceptance_v090 import connect


def direction_changes(values: list[float], epsilon: float = 1.0e-5) -> int:
    previous = 0
    changes = 0
    for left, right in zip(values, values[1:]):
        delta = right - left
        current = 1 if delta > epsilon else (-1 if delta < -epsilon else 0)
        if current == 0:
            continue
        if previous and current != previous:
            changes += 1
        previous = current
    return changes


def correlation(left: list[float], right: list[float]) -> float:
    if len(left) != len(right) or len(left) < 2:
        return math.nan
    left_mean = statistics.fmean(left)
    right_mean = statistics.fmean(right)
    numerator = sum(
        (a - left_mean) * (b - right_mean) for a, b in zip(left, right)
    )
    left_energy = sum((value - left_mean) ** 2 for value in left)
    right_energy = sum((value - right_mean) ** 2 for value in right)
    denominator = math.sqrt(left_energy * right_energy)
    return numerator / denominator if denominator else math.nan


def main() -> int:
    client, profile = connect(True)
    try:
        frames = collect_frames(client)
    finally:
        client.close()

    print(f"FACTORY_TRACE host={profile['selected_host']} frames={len(frames)}")
    if not frames:
        return 2
    decoded = [unpack_units(frame) for frame in frames]

    for index in range(16):
        units = [frame[index] for frame in decoded]
        controls = Counter(int(unit[9]) for unit in units)
        active = [unit for unit in units if int(unit[9]) == 4]
        positions = [float(unit[4]) for unit in active]
        velocities = [float(unit[5]) for unit in active]
        torques = [float(unit[6]) for unit in active]
        if positions:
            summary = (
                f"first={positions[0]:+.6f} last={positions[-1]:+.6f} "
                f"min={min(positions):+.6f} max={max(positions):+.6f} "
                f"span={max(positions) - min(positions):.6f} "
                f"turns={direction_changes(positions)} "
                f"vel=[{min(velocities):+.3f},{max(velocities):+.3f}] "
                f"tor=[{min(torques):+.3f},{max(torques):+.3f}]"
            )
        else:
            summary = "no_control4_samples"
        print(
            f"JOINT leg={index // 4 + 1} joint={index % 4 + 1} "
            f"motor={units[-1][2]} controls={dict(controls)} {summary}"
        )

    for leg in range(4):
        start = leg * 4
        pairs = ((0, 1), (1, 2), (0, 2))
        for left_joint, right_joint in pairs:
            paired = [
                (float(frame[start + left_joint][4]), float(frame[start + right_joint][4]))
                for frame in decoded
                if int(frame[start + left_joint][9]) == 4
                and int(frame[start + right_joint][9]) == 4
            ]
            if paired:
                left, right = zip(*paired)
                print(
                    f"PAIR leg={leg + 1} joints={left_joint + 1}-{right_joint + 1} "
                    f"samples={len(paired)} correlation={correlation(list(left), list(right)):+.6f}"
                )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
