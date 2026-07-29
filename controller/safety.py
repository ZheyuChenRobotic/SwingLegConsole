from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class MotionSafetyProfile:
    """Conservative software envelope for the package's hip-x target list.

    These are provisional software limits, not CD1 mechanical specifications.
    They intentionally keep the application locked to one leg until per-leg
    zero positions and directions can be calibrated from authoritative data.
    """

    center: float = 0.0
    amplitude: float = 0.04
    soft_min: float = -0.06
    soft_max: float = 0.06
    max_step: float = 0.01
    max_speed: float = 0.08
    motion_seconds: float = 8.0


DEFAULT_SAFETY_PROFILE = MotionSafetyProfile()
MAX_SEQUENCE_POINTS = 64
MIN_SEQUENCE_POINTS = 24


def _finite(name: str, value: Any) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} 必须是数字") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} 必须是有限数字")
    return result


def safety_profile(data: dict[str, Any]) -> MotionSafetyProfile:
    defaults = DEFAULT_SAFETY_PROFILE
    profile = MotionSafetyProfile(
        center=_finite("中心位", data.get("motion_center", defaults.center)),
        amplitude=_finite("摆动幅度", data.get("motion_amplitude", defaults.amplitude)),
        soft_min=_finite("软件下限", data.get("soft_limit_min", defaults.soft_min)),
        soft_max=_finite("软件上限", data.get("soft_limit_max", defaults.soft_max)),
        max_step=_finite("最大单步变化", data.get("max_position_step", defaults.max_step)),
        max_speed=_finite("最大目标速度", data.get("max_target_speed", defaults.max_speed)),
        motion_seconds=_finite("单次运行时间", data.get("motion_seconds", defaults.motion_seconds)),
    )
    if profile.soft_min >= profile.soft_max:
        raise ValueError("软件下限必须小于软件上限")
    if not 0 < profile.amplitude <= 0.25:
        raise ValueError("摆动幅度必须大于 0 且不超过 0.25 rad")
    if not 0 < profile.max_step <= 0.05:
        raise ValueError("最大单步变化必须大于 0 且不超过 0.05 rad")
    if not 0 < profile.max_speed <= 0.25:
        raise ValueError("最大目标速度必须大于 0 且不超过 0.25 rad/s")
    if not 1.0 <= profile.motion_seconds <= 30.0:
        raise ValueError("单次运行时间必须在 1 到 30 秒之间")
    low = profile.center - profile.amplitude
    high = profile.center + profile.amplitude
    if low < profile.soft_min or high > profile.soft_max:
        raise ValueError(
            f"目标范围 {low:.4f}～{high:.4f} rad 超出软件限位 "
            f"{profile.soft_min:.4f}～{profile.soft_max:.4f} rad"
        )
    return profile


def build_smooth_position_sequence(data: dict[str, Any], frequency: float) -> list[float]:
    profile = safety_profile(data)
    frequency = _finite("摆动频率", frequency)
    if not 0.01 <= frequency <= 1.0:
        raise ValueError("限位保护模式下摆动频率必须在 0.01 到 1.0 Hz 之间")
    peak_speed = 2.0 * math.pi * frequency * profile.amplitude
    if peak_speed > profile.max_speed + 1e-12:
        raise ValueError(
            f"目标峰值速度 {peak_speed:.4f} rad/s 超过软件上限 "
            f"{profile.max_speed:.4f} rad/s"
        )

    # Adjacent points of a sampled sine differ by at most
    # 2*A*sin(pi/N). Select enough samples to keep that step bounded.
    points = MIN_SEQUENCE_POINTS
    while points < MAX_SEQUENCE_POINTS:
        worst_step = 2.0 * profile.amplitude * math.sin(math.pi / points)
        if worst_step <= profile.max_step + 1e-12:
            break
        points += 1
    worst_step = 2.0 * profile.amplitude * math.sin(math.pi / points)
    if worst_step > profile.max_step + 1e-12:
        raise ValueError("当前摆幅与最大单步变化无法在 64 个轨迹点内同时满足")

    sequence = [
        profile.center + profile.amplitude * math.sin(2.0 * math.pi * index / points)
        for index in range(points)
    ]
    if any(value < profile.soft_min - 1e-12 or value > profile.soft_max + 1e-12 for value in sequence):
        raise ValueError("生成的轨迹超出软件限位")
    cyclic_steps = [
        abs(sequence[(index + 1) % len(sequence)] - value)
        for index, value in enumerate(sequence)
    ]
    if max(cyclic_steps) > profile.max_step + 1e-12:
        raise ValueError("生成的轨迹单步变化超出软件限速")
    return sequence


def provisional_profile_notice() -> str:
    return "当前为临时保守软件限位；CD1 正式机械限位、各腿零位和方向仍需文档确认。"
