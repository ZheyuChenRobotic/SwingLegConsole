from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Iterable


_SNIFF_RESULT = re.compile(
    r"^SNIFF_RESULT leg=(?P<leg>[1-4]) joint=(?P<joint>[1-4]) "
    r".*?\brange=(?P<range>[-+0-9.eE]+) "
    r".*?\btorque_abs_max=(?P<torque>[-+0-9.eE]+)",
    re.MULTILINE,
)

_ABORT_MARKERS = (
    "TORQUE_GUARD_FEEDBACK_LOST",
    "SDK_ENTRY_GUARD",
    "ERROR no_feedback_frames",
)

_CLEANUP_MARKERS = (
    "NO_DEPLOY_RUNTIME_CLEAN",
    "ISOLATED_CLEAN_EXIT",
    "ISOLATED_PROCESSES_CLEAN",
)


@dataclass(frozen=True)
class JointMotionStats:
    leg: int
    joint: int
    position_range: float
    torque_abs_max: float


@dataclass(frozen=True)
class MotionVerdict:
    passed: bool
    reason: str
    stats: dict[tuple[int, int], JointMotionStats]


def parse_sniff_results(output: str) -> dict[tuple[int, int], JointMotionStats]:
    stats: dict[tuple[int, int], JointMotionStats] = {}
    for match in _SNIFF_RESULT.finditer(output):
        leg = int(match.group("leg"))
        joint = int(match.group("joint"))
        position_range = float(match.group("range"))
        torque_abs_max = float(match.group("torque"))
        if not math.isfinite(position_range) or not math.isfinite(torque_abs_max):
            continue
        stats[(leg, joint)] = JointMotionStats(
            leg=leg,
            joint=joint,
            position_range=abs(position_range),
            torque_abs_max=abs(torque_abs_max),
        )
    return stats


def evaluate_leg3_isolation(
    output: str,
    *,
    targets: Iterable[int],
    minimum_target_range: float,
    maximum_unselected_body_range: float = 0.010,
    maximum_j4_range: float = 0.006,
    maximum_target_torque: float = 14.0,
    allow_contact_backoff: bool = False,
) -> MotionVerdict:
    """Judge a leg-3 J1/J2/J3 run from all 16 feedback slots.

    A motion log is never accepted from an SDK/service return code alone.
    Target motion, non-target isolation and cleanup must all be observable.
    """

    selected = {(3, int(joint)) for joint in targets}
    if not selected or any(joint not in (1, 2, 3) for _leg, joint in selected):
        raise ValueError("leg 3 targets must contain one or more of J1/J2/J3")
    if minimum_target_range <= 0:
        raise ValueError("minimum_target_range must be positive")

    stats = parse_sniff_results(output)
    if len(stats) != 16:
        return MotionVerdict(False, f"incomplete_feedback slots={len(stats)}/16", stats)
    if "ISOLATED_MOTION_BEGIN" not in output:
        return MotionVerdict(False, "motion_not_started", stats)
    if not any(marker in output for marker in _CLEANUP_MARKERS):
        return MotionVerdict(False, "runtime_cleanup_unconfirmed", stats)
    for marker in _ABORT_MARKERS:
        if marker in output:
            return MotionVerdict(False, f"guard_abort marker={marker}", stats)
    if "TORQUE_LIMIT_CONTACT" in output and not allow_contact_backoff:
        return MotionVerdict(False, "unexpected_torque_contact", stats)
    if allow_contact_backoff and "TORQUE_LIMIT_CONTACT" in output:
        if "TORQUE_LIMIT_RELEASED" not in output:
            return MotionVerdict(False, "contact_without_confirmed_backoff", stats)

    for target in sorted(selected):
        item = stats[target]
        if item.position_range < minimum_target_range:
            return MotionVerdict(
                False,
                (
                    f"target_no_motion leg={target[0]} joint={target[1]} "
                    f"range={item.position_range:.6f}"
                ),
                stats,
            )
        if item.torque_abs_max > maximum_target_torque:
            return MotionVerdict(
                False,
                (
                    f"target_torque_guard leg={target[0]} joint={target[1]} "
                    f"torque={item.torque_abs_max:.6f}"
                ),
                stats,
            )

    for key, item in sorted(stats.items()):
        if key in selected:
            continue
        limit = maximum_j4_range if item.joint == 4 else maximum_unselected_body_range
        if item.position_range > limit:
            kind = "j4_motion" if item.joint == 4 else "multi_joint_pseudo_motion"
            return MotionVerdict(
                False,
                (
                    f"{kind} leg={item.leg} joint={item.joint} "
                    f"range={item.position_range:.6f} limit={limit:.6f}"
                ),
                stats,
            )

    return MotionVerdict(True, "leg3_isolated_motion_confirmed", stats)
