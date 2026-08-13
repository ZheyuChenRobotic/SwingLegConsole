from __future__ import annotations

import base64
import hashlib
import json
import math
import re
import secrets
import shlex
import socket
import tempfile
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath
from typing import Any, Callable, Protocol

import paramiko

from .archive import extract_payload, render_ini
from .compatibility import (
    CD1_EXISTING_FACTORY_HASHES,
    FACTORY_ECAN_ROUTE,
    FACTORY_SINGLE_RUN_OPERATION,
    FATIGUE_RUNTIME_OPERATION,
    LIMIT_EXPLORATION_OPERATION,
    WHEEL_LOW_SPEED_OPERATION,
    CompatibilityProfile,
    NodeEvidence,
    PcNetworkProfile,
    build_compatibility_profile,
    companion_host_for,
    companion_probe_script,
    identity_probe_script,
    parse_node_probe,
    unavailable_node,
)
from .reference_runtime import (
    DebugTraceRecorder,
    FatiguePlan,
    LimitProbePlan,
    ReferenceOperationTarget,
    ReferenceSegmentContract,
    WheelLowSpeedPlan,
    create_fatigue_plan,
    create_limit_probe_plan,
    create_reference_operation_schedule,
    create_wheel_low_speed_plan,
)
from .power_guard import PcAwakeGuard
from .runtime_package import (
    DEVICE_MODEL_CD1,
    FALLBACK_PARAMETERS,
    JOINT_KEYS,
    M20S_PARAMETER_DEFAULTS,
    REMOTE_RUNTIME_DIR,
    RUNTIME_BINARY_NAME,
    RUNTIME_INI_NAME,
    RuntimePackageError,
    SUPPORTED_DEVICE_MODELS,
    inspect_runtime_package,
)


CD1_REQUIRED_SERVICES = ("motion_master.service", "robot_server.service")
CD1_STOP_SERVICES = ("motion_master.service",)
CD1_RESTORE_SERVICES = ("motion_master.service", "robot_server.service")
SERVICE_TOPOLOGY_STANDARD = "standard_services"
SERVICE_TOPOLOGY_RUNTIME7_DIRECT = "runtime7_direct"
SERVICE_TOPOLOGY_MIXED = "mixed_services"
SERVICE_TOPOLOGY_UNKNOWN = "unknown"
# This project now treats the robot image as read-only.  Legacy staging helpers
# remain present only so historic investigations stay reviewable, but every
# public write path is hard-disabled on the PC before it opens SFTP or executes
# a remote mkdir/compiler command.
REMOTE_PERSISTENT_WRITES_ENABLED = False
COMPATIBILITY_PROFILE_MAX_AGE_SECONDS = 120.0
COMMAND_SNAPSHOT_SOURCE_SHA256 = (
    "0647efa7ab7dcb0ed7479470ca0bed67cd74c49ce5e6439cb54f204eae9f89fe"
)
COMMAND_SNAPSHOT_HEREDOC = "CD1_COMMAND_SNAPSHOT_PY_9B2D71"
FACTORY_OUTPUT_MAX_LINE_BYTES = 64 * 1024
SHARED_FEEDBACK_FRAME_BYTES = 2072
TEMPERATURE_TAP_LIBRARY_NAME = "libcd1_temperature_tap.so"
TEMPERATURE_TAP_STAMP_NAME = ".cd1_temperature_tap.source.sha256"

# Field-verified independent-joint runtime.  Deployment of the legacy vendor
# archive remains unchanged; motion runs from this already-provisioned pair of
# files and always uses a disposable copy so its source INI is never edited.
MXX5_REMOTE_RUNTIME_DIR = REMOTE_RUNTIME_DIR
MXX5_JOINT_KEYS = JOINT_KEYS
MXX5_DEFAULT_PARAMETERS: dict[str, float] = dict(FALLBACK_PARAMETERS)

_COUNTDOWN_START_LINE = re.compile(r"^\s*\d+\s*s\s*后测试开始", re.IGNORECASE)
_HARD_FUSE_FRAME_LINE = re.compile(
    r"^CD1_HARD_FUSE_FRAME mask=0x([0-9A-Fa-f]{4}) verified=1$"
)
_INSPECTION_PHASE_LINE = re.compile(
    r"^CD1_INSPECTION_PHASE index=(\d+) count=(\d+) "
    r"mask=0x([0-9A-Fa-f]{4}) elapsed_ns=(\d+)$"
)
_INSPECTION_COMPLETE_LINE = re.compile(
    r"^CD1_INSPECTION_COMPLETE count=(\d+) elapsed_ns=(\d+)$"
)
_INSPECTION_FRAME_LINE = "CD1_INSPECTION_FRAME verified=1 inactive_passive=1"
_STAGE_FRAME_LINE = re.compile(
    r"^CD1_STAGE_FRAME mask=0x([0-9A-Fa-f]{4}) verified=1$"
)
_STAGE_HEARTBEAT_LINE = re.compile(
    r"^CD1_STAGE_HEARTBEAT mask=0x([0-9A-Fa-f]{4}) "
    r"frames=(\d+) monotonic_ns=(\d+)$"
)


def normalise_inspection_schedule(
    value: str | None,
) -> tuple[str, tuple[int, ...], int]:
    """Validate a preload schedule without opening a transport."""

    raw = str(value or "").strip()
    if not raw:
        return "", (), 0
    parts = raw.split(",")
    if len(parts) > 64:
        raise RobotError("一键检测阶段数不能超过64")
    masks: list[int] = []
    total_seconds = 0
    normalized: list[str] = []
    for index, item in enumerate(parts, start=1):
        match = re.fullmatch(r"([0-9A-Fa-f]{1,4}):(\d{1,5})", item.strip())
        if match is None:
            raise RobotError(f"一键检测第{index}阶段格式无效")
        mask = int(match.group(1), 16)
        seconds = int(match.group(2))
        if not 1 <= mask <= 0xFFFF:
            raise RobotError(f"一键检测第{index}阶段关节掩码无效")
        if not 1 <= seconds <= 21600:
            raise RobotError(f"一键检测第{index}阶段时长必须为1～21600秒")
        masks.append(mask)
        total_seconds += seconds
        normalized.append(f"{mask:04X}:{seconds}")
    return ",".join(normalized), tuple(masks), total_seconds


def _finite_between(name: str, value: Any, minimum: float, maximum: float) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise RobotError(f"{name} 必须是数字") from exc
    if not math.isfinite(result) or not minimum <= result <= maximum:
        raise RobotError(f"{name} 必须在 {minimum:g} 到 {maximum:g} 之间")
    return result


def build_mxx5_joint_switches(
    legs: list[int] | tuple[int, ...],
    joints: list[int] | tuple[int, ...],
    hard_fused_joints: (
        list[tuple[int, int]] | tuple[tuple[int, int], ...]
    ) = (),
) -> tuple[int, dict[str, int]]:
    """Map GUI selection to 16 keys, with hard fuses as the final veto."""
    selected_legs = tuple(sorted(set(int(value) for value in legs)))
    selected_joints = tuple(sorted(set(int(value) for value in joints)))
    if any(value < 1 or value > 4 for value in selected_legs):
        raise RobotError("腿编号只能是 1～4")
    if any(value < 1 or value > 4 for value in selected_joints):
        raise RobotError("关节编号只能是 1～4")
    fused = normalise_hard_fused_joints(hard_fused_joints)
    # Legs and joints are independently optional.  With no selected leg the
    # mask is always 0x0; with no selected joint every switch remains zero.
    mask = sum(1 << (leg - 1) for leg in selected_legs) if selected_legs else 0
    switches = {
        f"enable_leg{leg}_{joint_name}": int(
            leg in selected_legs
            and joint_index in selected_joints
            and (leg, joint_index) not in fused
        )
        for leg in range(1, 5)
        for joint_index, joint_name in enumerate(MXX5_JOINT_KEYS, 1)
    }
    return mask, switches


def normalise_hard_fused_joints(
    hard_fused_joints: list[tuple[int, int]] | tuple[tuple[int, int], ...],
) -> tuple[tuple[int, int], ...]:
    """Validate and freeze a session-only set of physical joint axes."""
    result: set[tuple[int, int]] = set()
    for axis in hard_fused_joints:
        try:
            leg, joint = axis
            leg = int(leg)
            joint = int(joint)
        except (TypeError, ValueError) as exc:
            raise RobotError("硬熔断关节必须使用(腿,关节)编号") from exc
        if not 1 <= leg <= 4 or not 1 <= joint <= 4:
            raise RobotError("硬熔断腿和关节编号只能是1～4")
        result.add((leg, joint))
    return tuple(sorted(result))


def build_hard_fuse_mask(
    hard_fused_joints: list[tuple[int, int]] | tuple[tuple[int, int], ...],
) -> int:
    """Return the command-frame bit mask (L1J1 bit 0 through L4J4 bit 15)."""
    return sum(
        1 << ((leg - 1) * 4 + joint - 1)
        for leg, joint in normalise_hard_fused_joints(hard_fused_joints)
    )


def build_sdk_motion_args(
    legs: list[int] | tuple[int, ...],
    joints: list[int] | tuple[int, ...],
    parameters: dict[str, Any],
) -> list[str]:
    """Validate GUI values and build arguments for the on-robot SDK controller."""
    selected_legs = tuple(sorted(set(int(value) for value in legs)))
    selected_joints = tuple(sorted(set(int(value) for value in joints)))
    if not selected_legs or any(value < 1 or value > 4 for value in selected_legs):
        raise RobotError("至少选择一条腿，腿编号只能是 1～4")
    if not selected_joints or any(value < 1 or value > 4 for value in selected_joints):
        raise RobotError("至少选择一个关节，关节编号只能是 1～4")
    if 2 in selected_joints and 3 not in selected_joints:
        raise RobotError("关节2必须与关节3同时选择；J2/J3是成对联动轨迹，禁止单独运行J2")

    values = {
        "duration": _finite_between("运行时间", parameters.get("motion_seconds"), 1.0, 15.0),
        "amplitude": _finite_between("腿关节摆幅", parameters.get("motion_amplitude"), 0.001, 0.10),
        "wheel_amplitude": _finite_between(
            "轮关节摆幅", parameters.get("wheel_amplitude"), 0.001, 0.20
        ),
        "frequency": _finite_between("摆动频率", parameters.get("swing_freq"), 0.05, 0.50),
        "kp": _finite_between("腿关节 P", parameters.get("kp"), 0.0, 180.0),
        "kd": _finite_between("腿关节 D", parameters.get("kd"), 0.0, 12.0),
        "wheel_kp": _finite_between("轮关节 P", parameters.get("kp1"), 0.0, 30.0),
        "wheel_kd": _finite_between("轮关节 D", parameters.get("kd1"), 0.0, 3.0),
        "torque_limit": _finite_between(
            "腿关节扭矩观察阈值", parameters.get("torque_limit"), 0.05, 20.0
        ),
        "wheel_torque_limit": _finite_between(
            "轮关节扭矩观察阈值", parameters.get("wheel_torque_limit"), 0.05, 20.0
        ),
        "velocity_limit": _finite_between(
            "速度上限", parameters.get("velocity_limit"), 0.01, 1.0
        ),
        "temperature_limit": _finite_between(
            "温度上限", parameters.get("temperature_limit"), 45.0, 75.0
        ),
        "position_margin": _finite_between(
            "位置保护余量", parameters.get("position_margin"), 0.005, 0.10
        ),
        "feedback_timeout": _finite_between(
            "反馈丢失超时", parameters.get("feedback_timeout", 1.5), 0.3, 5.0
        ),
    }
    ordered = (
        ("--duration", values["duration"]),
        ("--amplitude", values["amplitude"]),
        ("--wheel-amplitude", values["wheel_amplitude"]),
        ("--frequency", values["frequency"]),
        ("--kp", values["kp"]),
        ("--kd", values["kd"]),
        ("--wheel-kp", values["wheel_kp"]),
        ("--wheel-kd", values["wheel_kd"]),
        ("--torque-limit", values["torque_limit"]),
        ("--wheel-torque-limit", values["wheel_torque_limit"]),
        ("--velocity-limit", values["velocity_limit"]),
        ("--temperature-limit", values["temperature_limit"]),
        ("--position-margin", values["position_margin"]),
        ("--feedback-timeout", values["feedback_timeout"]),
    )
    result = ["--legs", ",".join(map(str, selected_legs)), "--joints", ",".join(map(str, selected_joints))]
    for flag, value in ordered:
        result.extend((flag, f"{value:g}"))
    result.extend(("--sdk-rate", "200"))
    return result


def build_direct_cycle_args(
    legs: list[int] | tuple[int, ...],
    joints: list[int] | tuple[int, ...],
    parameters: dict[str, Any],
) -> list[str]:
    """Build the forgiving direct-ECAN cycle controller command line."""
    selected_legs = tuple(sorted(set(int(value) for value in legs)))
    selected_joints = tuple(sorted(set(int(value) for value in joints)))
    if not selected_legs or any(value < 1 or value > 4 for value in selected_legs):
        raise RobotError("至少选择一条腿，腿编号只能是 1～4")
    if not selected_joints or any(value < 1 or value > 4 for value in selected_joints):
        raise RobotError("至少选择一个关节，关节编号只能是 1～4")

    def forgiving_value(
        key: str,
        fallback: float,
        minimum: float,
        maximum: float,
    ) -> float:
        try:
            value = float(parameters.get(key, fallback))
        except (TypeError, ValueError):
            value = fallback
        if not math.isfinite(value):
            value = fallback
        return max(minimum, min(maximum, value))

    try:
        raw_count = float(parameters.get("cycle_count", 10))
        count_value = int(raw_count) if math.isfinite(raw_count) and raw_count.is_integer() else 10
    except (TypeError, ValueError):
        count_value = 10
    count_value = max(1, min(1000, count_value))

    values = {
        "max_travel": forgiving_value("motion_amplitude", 0.10, 0.002, 1.50),
        "frequency": forgiving_value("swing_freq", 0.10, 0.02, 0.50),
        "kp": forgiving_value("kp", 80.0, 0.0, 200.0),
        "kd": forgiving_value("kd", 4.0, 0.0, 20.0),
        "torque_limit": forgiving_value("torque_limit", 3.0, 0.05, 30.0),
        "stall_velocity": forgiving_value("velocity_limit", 0.03, 0.001, 0.20),
        "tracking_error": forgiving_value("tracking_error", 0.01, 0.002, 0.20),
        "backoff": forgiving_value("position_margin", 0.015, 0.002, 0.10),
        "wheel_speed": forgiving_value("wheel_speed", 0.50, 0.05, 3.0),
        "wheel_kd": forgiving_value("kd1", 1.0, 0.0, 10.0),
        "wheel_torque_limit": forgiving_value(
            "wheel_torque_limit", 2.0, 0.05, 30.0
        ),
        "feedback_timeout": forgiving_value("feedback_timeout", 1.5, 0.10, 5.0),
    }
    result = [
        "--cycle",
        "--legs",
        ",".join(map(str, selected_legs)),
        "--joints",
        ",".join(map(str, selected_joints)),
        "--count",
        str(count_value),
    ]
    for flag, key in (
        ("--max-travel", "max_travel"),
        ("--frequency", "frequency"),
        ("--kp", "kp"),
        ("--kd", "kd"),
        ("--torque-limit", "torque_limit"),
        ("--stall-velocity", "stall_velocity"),
        ("--tracking-error", "tracking_error"),
        ("--backoff", "backoff"),
        ("--wheel-speed", "wheel_speed"),
        ("--wheel-kd", "wheel_kd"),
        ("--wheel-torque-limit", "wheel_torque_limit"),
        ("--feedback-timeout", "feedback_timeout"),
    ):
        result.extend((flag, f"{values[key]:g}"))
    return result


def build_factory_motion_settings(
    legs: list[int] | tuple[int, ...],
    joints: list[int] | tuple[int, ...],
    parameters: dict[str, Any],
) -> dict[str, float | int]:
    """Build the first-release settings for the proven vendor motion path."""
    selected_legs = tuple(sorted(set(int(value) for value in legs)))
    selected_joints = tuple(sorted(set(int(value) for value in joints)))
    if not selected_legs or any(value < 1 or value > 4 for value in selected_legs):
        raise RobotError("至少选择一条腿，腿编号只能是 1～4")
    if not selected_joints or any(value < 1 or value > 4 for value in selected_joints):
        raise RobotError("至少选择一个关节，关节编号只能是 1～4")

    def finite_value(key: str, fallback: float, minimum: float, maximum: float) -> float:
        try:
            value = float(parameters.get(key, fallback))
        except (TypeError, ValueError):
            value = fallback
        if not math.isfinite(value):
            value = fallback
        return max(minimum, min(maximum, value))

    try:
        count = int(float(parameters.get("cycle_count", 10)))
    except (TypeError, ValueError):
        count = 10
    count = max(1, min(1000, count))
    frequency = finite_value("swing_freq", 0.05, 0.01, 0.50)
    # Keep the pending transport settings consistent with the visible PC-side
    # J4 low-speed plan.  This does not unlock the sender: start_factory_motion
    # still requires an explicitly live-verified route.
    requested_wheel_speed = finite_value("wheel_speed", 0.10, 0.01, 3.0)
    wheel_resistance_torque = finite_value(
        "wheel_torque_limit", 2.0, 0.05, 30.0
    )
    wheel_emergency_torque = max(
        wheel_resistance_torque + 0.05,
        finite_value("wheel_emergency_torque_limit", 4.0, 0.10, 40.0),
    )
    wheel_emergency_torque = min(40.0, wheel_emergency_torque)
    try:
        contact_confirmation_samples = int(
            float(parameters.get("contact_confirmation_samples", 3))
        )
    except (TypeError, ValueError):
        contact_confirmation_samples = 3
    contact_confirmation_samples = max(
        2, min(10, contact_confirmation_samples)
    )
    limit_speed_value = finite_value("limit_speed", 0.05, 0.01, 0.25)
    limit_acceleration_value = finite_value(
        "limit_acceleration", 0.02, 0.001, 0.20
    )
    motion_amplitude_fallback = finite_value(
        "motion_amplitude", 0.25, 0.005, 2.50
    )
    limit_max_travel = finite_value(
        "limit_max_travel",
        motion_amplitude_fallback,
        0.005,
        1.50,
    )
    limit_backoff_distance = finite_value(
        "position_margin", 0.015, 0.002, 0.20
    )
    wheel_sync_enabled = 4 in selected_joints and len(selected_legs) > 1
    wheel_position_servo_enabled = bool(
        parameters.get("wheel_position_servo_enabled", 4 in selected_joints)
    )
    # The user-selected target is shared by every selected J4.  The integrated
    # default advances a feedback-clamped position target at that speed instead
    # of relying on the unstable control=60 velocity loop.  Do not silently cap
    # a deliberate 0.01..3.0 rad/s request.
    wheel_speed = requested_wheel_speed

    # J2/J3 are mechanically coupled.  A user-selected J2/J3 pair keeps the
    # vendor paired trajectory.  A J3-only request adds J2 to the transmitted
    # mask as an active position hold, so J3 cannot unload through a passive
    # thigh joint; J2 remains absent from the user's acceptance-result set.
    j23_coupled = 2 in selected_joints and 3 in selected_joints
    j23_companion_hold = 3 in selected_joints and 2 not in selected_joints
    reference_primary_joint = parameters.get("_reference_primary_joint")
    reference_hold_companion = bool(
        parameters.get("_reference_hold_coupled_companion", False)
    )
    reference_limit_bounce = bool(
        parameters.get("_reference_limit_bounce", False)
    )
    reference_runtime = parameters.get("_reference_runtime", False) is True
    try:
        fixture_mode = int(parameters.get("_reference_fixture_mode", 0))
    except (TypeError, ValueError) as exc:
        raise RobotError("reference fixture mode must be an integer") from exc
    fixture_acknowledged = (
        parameters.get("_reference_fixture_acknowledged", False) is True
    )
    if reference_runtime and (
        fixture_mode not in (1, 2, 3) or not fixture_acknowledged
    ):
        raise RobotError(
            "reference runtime requires an acknowledged compatible fixture mode"
        )
    limit_torque_confirm_value = finite_value(
        "torque_limit", 3.0, 0.05, 30.0
    )
    reference_emergency_torque = max(
        limit_torque_confirm_value + 0.05,
        finite_value(
            "emergency_torque_limit",
            min(
                40.0,
                max(
                    limit_torque_confirm_value + 0.05,
                    limit_torque_confirm_value * 1.5,
                ),
            ),
            0.10,
            40.0,
        ),
    )
    reference_emergency_torque = min(40.0, reference_emergency_torque)
    reference_guard_release_torque = max(
        0.10,
        min(
            reference_emergency_torque,
            limit_torque_confirm_value * 0.80,
            reference_emergency_torque * 0.50,
        ),
    )
    reference_guard_backoff_speed = max(0.01, limit_speed_value)
    reference_guard_backoff_timeout = min(
        3.0,
        max(
            0.30,
            limit_backoff_distance / reference_guard_backoff_speed + 0.30,
        ),
    )
    unselected_hold_max_excursion = finite_value(
        "unselected_hold_max_excursion", 0.010, 0.005, 0.100
    )
    unselected_hold_body_soft_nm = finite_value(
        "unselected_hold_body_soft_nm", 18.0, 1.0, 100.0
    )
    unselected_hold_body_hard_nm = finite_value(
        "unselected_hold_body_hard_nm", 25.0, 1.0, 100.0
    )
    unselected_hold_wheel_soft_nm = finite_value(
        "unselected_hold_wheel_soft_nm", 5.0, 0.1, 30.0
    )
    unselected_hold_wheel_hard_nm = finite_value(
        "unselected_hold_wheel_hard_nm", 8.0, 0.1, 30.0
    )
    unselected_hold_wheel_overspeed = finite_value(
        "unselected_hold_wheel_overspeed", 0.15, 0.05, 1.0
    )
    if unselected_hold_body_hard_nm <= unselected_hold_body_soft_nm:
        raise RobotError(
            "unselected body hard torque must exceed its soft torque"
        )
    if unselected_hold_wheel_hard_nm <= unselected_hold_wheel_soft_nm:
        raise RobotError(
            "unselected wheel hard torque must exceed its soft torque"
        )
    leg1_j3_verified_profile = (
        selected_legs == (1,) and selected_joints == (3,)
    )
    # NEXT LIVE SESSION: route this exact profile through
    # tools/run_verified_leg1_j3_baseline.py from the UI after the 029
    # compatibility preflight.  Do not substitute the older stop-service/raw
    # sniffer launcher, and do not raise speed/effort until a new live round
    # establishes those parameters.
    leg3_protected_combo = (
        selected_legs == (3,) and selected_joints == (1, 2, 3)
    )
    calibrated_ranges: dict[int, dict[str, float]] = {}
    if leg3_protected_combo:
        complete = parameters.get("leg3_calibration_complete", False)
        if not (
            complete is True
            or str(complete).strip().lower() in {"1", "true", "yes", "on"}
        ):
            raise RobotError(
                "腿3 J1/J2/J3组合运动前必须先逐轴完成双侧校准；"
                "不得在未知安全区内同时寻找限位"
            )
        for joint in (1, 2, 3):
            prefix = f"leg3_j{joint}_safe"
            actual_min = _finite_between(
                f"腿3 J{joint}实际安全下限",
                parameters.get(f"{prefix}_actual_min"),
                -20.0,
                20.0,
            )
            actual_max = _finite_between(
                f"腿3 J{joint}实际安全上限",
                parameters.get(f"{prefix}_actual_max"),
                -20.0,
                20.0,
            )
            command_min = _finite_between(
                f"腿3 J{joint}命令安全下限",
                parameters.get(f"{prefix}_command_min"),
                -20.0,
                20.0,
            )
            command_max = _finite_between(
                f"腿3 J{joint}命令安全上限",
                parameters.get(f"{prefix}_command_max"),
                -20.0,
                20.0,
            )
            if actual_max - actual_min < 0.04:
                raise RobotError(f"腿3 J{joint}实际安全区宽度不足0.04 rad")
            if command_max - command_min < 0.04:
                raise RobotError(f"腿3 J{joint}命令安全区宽度不足0.04 rad")
            calibrated_ranges[joint] = {
                "actual_min": actual_min,
                "actual_max": actual_max,
                "command_min": command_min,
                "command_max": command_max,
            }
        frequency = min(frequency, 0.10)
    effective_joints = tuple(
        sorted(set(selected_joints) | ({2} if j23_companion_hold else set()))
    )
    if reference_primary_joint is not None:
        try:
            target_joint = int(reference_primary_joint)
        except (TypeError, ValueError) as exc:
            raise RobotError("reference primary joint must be an integer") from exc
        if target_joint not in selected_joints:
            raise RobotError("reference primary joint is absent from the command mask")
    else:
        target_joint = (
            3 if 3 in selected_joints
            else 2 if 2 in selected_joints
            else 1 if 1 in selected_joints
            else 4
        )

    legs_mask = sum(1 << (leg - 1) for leg in selected_legs)
    joints_mask = sum(1 << (joint - 1) for joint in effective_joints)
    if "_reference_segment_seconds" in parameters:
        base_seconds = finite_value(
            "_reference_segment_seconds", 2.0, 2.0, 21600.0
        )
    else:
        base_seconds = (
            finite_value("motion_seconds", 20.0, 20.0, 3600.0)
            if leg1_j3_verified_profile
            else finite_value("motion_seconds", 12.0, 2.0, 15.0)
        )
    combo_amplitude = (
        min(
            0.10,
            0.45
            * min(
                item["command_max"] - item["command_min"]
                for item in calibrated_ranges.values()
            ),
        )
        if leg3_protected_combo
        else (0.50 if leg1_j3_verified_profile else 0.25)
    )
    return {
        "legs_mask": legs_mask,
        "joints_mask": joints_mask,
        "reference_runtime": int(reference_runtime),
        "fixture_mode": fixture_mode if reference_runtime else 0,
        "fixture_acknowledged": int(
            reference_runtime and fixture_acknowledged
        ),
        "j23_coupled": int(j23_coupled),
        "count": count,
        # The 029 leg-1/J3 baseline completed a full 20-second physical run
        # at 0.10 Hz.  Keep that reproducible profile distinct from future
        # faster settings, which still need their own guarded live evidence.
        "frequency": 0.10 if leg1_j3_verified_profile else frequency,
        "seconds": base_seconds,
        # Preserve the gain pair selected for this project.  The isolator
        # still owns single/multi-joint selection; it must not silently
        # retune the required 80/4 body-joint response.
        "amplitude": combo_amplitude,
        "joint1_kp": 80,
        "joint1_kd": 4,
        "joint23_kp": 80,
        "joint23_kd": 4,
        # The safe integrated J4 path uses control=4 with a tiny, feedback-
        # clamped position lead.  control=60 remains available only when an
        # explicit diagnostic caller disables the position servo.
        "wheel_control": 4 if wheel_position_servo_enabled else 60,
        "wheel_speed": wheel_speed,
        "wheel_kd": 100,
        "wheel_sync_enabled": int(wheel_sync_enabled),
        # Same target speed, different effort.  Live observation is the source
        # of truth for J4: legs 1/2 are the near-stalled pair, while legs 3/4
        # are the visibly fast pair.  The absolute J4 feedback values do not
        # match the physical wheel speed and must not be used to invert them.
        "wheel_kd_leg1": int(
            finite_value("wheel_kd_leg1", 300, 0, 1000)
        ),
        "wheel_kd_leg2": int(
            finite_value("wheel_kd_leg2", 300, 0, 1000)
        ),
        "wheel_kd_leg3": int(
            finite_value("wheel_kd_leg3", 60, 0, 1000)
        ),
        "wheel_kd_leg4": int(
            finite_value("wheel_kd_leg4", 60, 0, 1000)
        ),
        "wheel_kd_ramp_enabled": int(
            bool(parameters.get("wheel_kd_ramp_enabled", False))
        ),
        "wheel_kd_ramp_start": int(
            finite_value("wheel_kd_ramp_start", 300, 0, 1000)
        ),
        "wheel_kd_ramp_end": int(
            finite_value("wheel_kd_ramp_end", 60, 0, 1000)
        ),
        "wheel_speed_ramp_enabled": int(
            bool(parameters.get("wheel_speed_ramp_enabled", False))
        ),
        "wheel_speed_ramp_start": finite_value(
            "wheel_speed_ramp_start", 0.30, 0.05, 3.0
        ),
        "wheel_speed_ramp_end": finite_value(
            "wheel_speed_ramp_end", 0.06, 0.05, 3.0
        ),
        "wheel_pulse_enabled": int(
            bool(parameters.get("wheel_pulse_enabled", False))
        ),
        "wheel_pulse_period": finite_value(
            "wheel_pulse_period", 0.50, 0.10, 2.0
        ),
        "wheel_pulse_duty": finite_value(
            "wheel_pulse_duty", 0.10, 0.02, 1.0
        ),
        "wheel_position_servo_enabled": int(
            wheel_position_servo_enabled
        ),
        "wheel_position_kp_leg1": int(
            finite_value("wheel_position_kp_leg1", 40, 0, 1000)
        ),
        "wheel_position_kp_leg2": int(
            finite_value("wheel_position_kp_leg2", 40, 0, 1000)
        ),
        "wheel_position_kp_leg3": int(
            finite_value("wheel_position_kp_leg3", 10, 0, 1000)
        ),
        "wheel_position_kp_leg4": int(
            finite_value("wheel_position_kp_leg4", 10, 0, 1000)
        ),
        "wheel_position_kd": int(
            finite_value("wheel_position_kd", 2, 0, 100)
        ),
        "wheel_position_max_error": finite_value(
            "wheel_position_max_error", 0.010, 0.002, 0.100
        ),
        "wheel_position_overspeed": finite_value(
            "wheel_position_overspeed", 0.15, 0.02, 0.50
        ),
        "wheel_position_feedback_timeout": finite_value(
            "wheel_position_feedback_timeout", 0.25, 0.05, 2.0
        ),
        "wheel_acceleration": finite_value(
            "wheel_acceleration", 0.03, 0.005, 0.20
        ),
        "wheel_resistance_torque": wheel_resistance_torque,
        "wheel_emergency_torque": wheel_emergency_torque,
        "wheel_stall_speed": finite_value(
            "stall_velocity", 0.02, 0.001, 0.10
        ),
        "wheel_stop_speed": finite_value(
            "wheel_stop_speed", 0.005, 0.001, 0.10
        ),
        "wheel_stop_confirm_seconds": finite_value(
            "wheel_stop_confirmation_seconds", 0.60, 0.20, 5.0
        ),
        "wheel_contact_frames": contact_confirmation_samples,
        "wheel_alternate": int(bool(parameters.get("wheel_alternate", True))),
        "limit_bounce": int(reference_limit_bounce),
        "limit_speed": limit_speed_value,
        "limit_acceleration": limit_acceleration_value,
        "joint1_limit_speed": limit_speed_value,
        "joint1_limit_max_travel": limit_max_travel,
        "joint23_limit_max_travel": limit_max_travel,
        "limit_stall_velocity": finite_value(
            "stall_velocity", 0.02, 0.001, 0.10
        ),
        "limit_backoff_seconds": max(
            0.20,
            finite_value(
                "_reference_limit_backoff_seconds",
                min(
                    600.0,
                    limit_speed_value / limit_acceleration_value
                    + limit_backoff_distance / limit_speed_value
                    + finite_value("limit_settle_seconds", 0.30, 0.10, 10.0),
                ),
                0.20,
                600.0,
            ),
        ),
        "limit_backoff_distance": limit_backoff_distance,
        "limit_contact_frames": contact_confirmation_samples,
        "limit_max_hits": max(2, min(200000, count * 2)),
        "limit_torque_confirm_nm": limit_torque_confirm_value,
        "limit_torque_rise_nm": finite_value(
            "torque_rise_nm", 0.20, 0.02, 10.0
        ),
        "limit_tracking_error": finite_value(
            "tracking_error", 0.01, 0.001, 0.30
        ),
        "limit_arm_delay": 0.0,
        "limit_approach_seconds": max(
            2.0,
            finite_value(
                "_reference_limit_approach_seconds",
                min(
                    21600.0,
                    limit_max_travel / limit_speed_value
                    + limit_speed_value / limit_acceleration_value
                    + finite_value("limit_settle_seconds", 0.30, 0.10, 10.0),
                ),
                2.0,
                21600.0,
            ),
        ),
        "limit_return_seconds": max(
            2.0,
            finite_value(
                "_reference_limit_return_seconds",
                min(
                    21600.0,
                    limit_max_travel / limit_speed_value
                    + limit_speed_value / limit_acceleration_value
                    + finite_value("limit_settle_seconds", 0.30, 0.10, 10.0),
                ),
                2.0,
                21600.0,
            ),
        ),
        "start_reverse": int(leg1_j3_verified_profile),
        "j1_one_sided": int(1 in effective_joints),
        "position_center_shift": 0.0,
        "use_feedback_center": int(1 in effective_joints),
        "use_factory_trajectory": 0,
        "use_factory_j23": int(
            2 in effective_joints or 3 in effective_joints
        ),
        "target_joint": target_joint,
        "hold_selected_leg_companions": int(
            j23_companion_hold or reference_hold_companion
        ),
        "hold_unselected_joints": int(reference_runtime),
        "preserve_unselected_control_codes": 0,
        # Known experimental switches are always pinned off by the desktop
        # launcher.  In particular, burst=2 worsened feedback competition on
        # S10 PRO-029 and the gain-gate bypass never became a verified route.
        # Do not let an inherited service/shell environment silently revive
        # either experiment beneath an otherwise immutable plan.
        "observe_only": 0,
        "treat_control60_as_active": 0,
        "bypass_vendor_gain_gate": 0,
        "use_vendor_home_sequence": 0,
        "vendor_home_reverse": 0,
        "hold_companion_joint": 0,
        "factory_j23_reverse": 0,
        "dry_run": 0,
        "active_command_burst": 1,
        "trajectory_blend_seconds": (
            0.0
            if leg1_j3_verified_profile
            else (5.0 if leg3_protected_combo else 3.0)
        ),
        "factory_j23_range_scale": (
            0.10 if leg3_protected_combo else (0.25 if j23_coupled else 1.0)
        ),
        "j23_return_on_stall": 1,
        "torque_guard": int(any(joint <= 3 for joint in effective_joints)),
        "torque_guard_arm_seconds": (
            0.0 if (reference_limit_bounce or leg3_protected_combo) else 0.10
        ),
        "torque_guard_soft_nm": (
            reference_emergency_torque
            if reference_limit_bounce
            else (
                14.0
                if leg1_j3_verified_profile
                else (8.0 if (j23_companion_hold or leg3_protected_combo) else 10.0)
            )
        ),
        "torque_guard_hard_nm": (
            reference_emergency_torque
            if reference_limit_bounce
            else (
                20.0
                if leg1_j3_verified_profile
                else (14.0 if (j23_companion_hold or leg3_protected_combo) else 18.0)
            )
        ),
        "torque_guard_soft_samples": 2,
        "torque_guard_release_nm": (
            reference_guard_release_torque if reference_limit_bounce else 5.0
        ),
        "torque_guard_backoff_speed": (
            reference_guard_backoff_speed
            if reference_limit_bounce
            else (0.06 if leg3_protected_combo else 0.12)
        ),
        "torque_guard_backoff_distance": (
            limit_backoff_distance
            if reference_limit_bounce
            else (0.04 if leg3_protected_combo else 0.10)
        ),
        "torque_guard_backoff_timeout": (
            reference_guard_backoff_timeout if reference_limit_bounce else 1.50
        ),
        "torque_guard_feedback_timeout": finite_value(
            "feedback_timeout", 0.75, 0.20, 3.0
        ),
        "unselected_hold_max_excursion": unselected_hold_max_excursion,
        "unselected_hold_body_soft_nm": unselected_hold_body_soft_nm,
        "unselected_hold_body_hard_nm": unselected_hold_body_hard_nm,
        "unselected_hold_wheel_soft_nm": unselected_hold_wheel_soft_nm,
        "unselected_hold_wheel_hard_nm": unselected_hold_wheel_hard_nm,
        "unselected_hold_wheel_overspeed": (
            unselected_hold_wheel_overspeed
        ),
        "calibrated_safe_ranges": int(leg3_protected_combo),
        **{
            f"j{joint}_safe_{coordinate}_{bound}": (
                calibrated_ranges[joint][f"{coordinate}_{bound}"]
                if leg3_protected_combo
                else 0.0
            )
            for joint in (1, 2, 3)
            for coordinate in ("actual", "command")
            for bound in ("min", "max")
        },
    }


def _is_motion_start_marker(line: str) -> bool:
    """识别真正的动作开始行，不把 5～1 秒倒计时当成开始。"""
    text = line.strip()
    return "测试开始" in text and not _COUNTDOWN_START_LINE.search(text)


class RobotError(RuntimeError):
    pass


class HostKeyConfirmationRequired(RobotError):
    def __init__(self, host: str, key_type: str, fingerprint: str):
        super().__init__(f"首次连接 {host}，需要确认主机密钥 {fingerprint}")
        self.host = host
        self.key_type = key_type
        self.fingerprint = fingerprint


class HostKeyMismatch(RobotError):
    pass


class ReferenceRuntimeAdapter(Protocol):
    """A code-installed adapter for one explicitly verified motion route."""

    route_name: str
    verified_operations: frozenset[str]

    def start(
        self,
        connection: "RobotConnection",
        *,
        remote_dir: str,
        fatigue_plan: FatiguePlan,
        limit_plan: LimitProbePlan | None,
        wheel_plan: WheelLowSpeedPlan | None,
        operation_schedule: tuple[ReferenceOperationTarget, ...],
        parameters: dict[str, Any],
        sudo_password: str,
        trace: DebugTraceRecorder,
        cancel_requested: Callable[[], bool],
    ) -> None: ...


@dataclass(frozen=True)
class FactoryRunResult:
    exit_code: int
    markers: tuple[str, ...]
    reached_motion: bool
    reached_end: bool
    exclusive_ok: bool
    feedback_lost: bool
    output_summary: str
    target_position_range_rad: float | None = None
    target_peak_torque_nm: float | None = None
    target_min_position_range_rad: float | None = None
    target_feedback_complete: bool = False
    unselected_max_position_range_rad: float | None = None
    unselected_max_position_joint: tuple[int, int] | None = None
    # (leg, joint, position_range_rad, peak_absolute_torque_nm).  Keeping all
    # 16 external-sniffer slots lets the PC prove both target effectiveness
    # and non-target isolation instead of accepting controller markers alone.
    joint_motion_stats: tuple[tuple[int, int, float, float], ...] = ()
    limit_contact_count: int = 0
    limit_backoff_confirmed_count: int = 0
    limit_scan_complete_hits: int | None = None
    wheel_scheduled_reverse_count: int = 0
    wheel_completed_reverse_count: int = 0
    sniffer_result_line_count: int = 0
    sniffer_duplicate_slot_count: int = 0


@dataclass(frozen=True)
class RuntimeServiceTopology:
    """Read-only description of the two robot service units and vendor owner.

    Runtime7 images encountered in the field legitimately omit both legacy
    units.  That is a supported direct-launch topology, not an installation
    failure.  A one-unit-only image is different: ownership is ambiguous, so
    motion must remain locked until the image is repaired or identified.
    """

    mode: str
    motion_master_load_state: str = "unknown"
    robot_server_load_state: str = "unknown"
    motion_master_active_state: str = "unknown"
    robot_server_active_state: str = "unknown"
    active_vendor_pids: tuple[int, ...] = ()
    probe_detail: str = ""

    @property
    def motion_allowed(self) -> bool:
        return self.mode in {
            SERVICE_TOPOLOGY_STANDARD,
            SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
        }

    @property
    def feedback_mode(self) -> str:
        if self.active_vendor_pids:
            return "vendor_process"
        if self.mode == SERVICE_TOPOLOGY_STANDARD:
            return "standard_services"
        if self.mode == SERVICE_TOPOLOGY_RUNTIME7_DIRECT:
            return "runtime7_process_only"
        return "unavailable"

    def as_dict(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "motion_master_load_state": self.motion_master_load_state,
            "robot_server_load_state": self.robot_server_load_state,
            "motion_master_active_state": self.motion_master_active_state,
            "robot_server_active_state": self.robot_server_active_state,
            "active_vendor_pids": list(self.active_vendor_pids),
            "feedback_mode": self.feedback_mode,
            "motion_allowed": self.motion_allowed,
            "probe_detail": self.probe_detail,
        }

    def operator_summary(self) -> str:
        if self.mode == SERVICE_TOPOLOGY_STANDARD:
            return "标准服务模式（motion_master/robot_server 均存在）"
        if self.mode == SERVICE_TOPOLOGY_RUNTIME7_DIRECT:
            return "Runtime7直连模式（两个旧服务均不存在，运动进程自行提供反馈）"
        if self.mode == SERVICE_TOPOLOGY_MIXED:
            return "服务混合异常（两个旧服务仅存在一个，运动已安全闭锁）"
        return "服务拓扑无法确认（运动已安全闭锁）"


def _remote_dir(value: str) -> str:
    value = value.strip()
    if not re.fullmatch(r"/[A-Za-z0-9._/-]+", value):
        raise RobotError("远程目录必须是仅含字母、数字、点、横线和下划线的绝对路径")
    if ".." in PurePosixPath(value).parts or value == "/":
        raise RobotError("远程目录不能是根目录，也不能包含 ..")
    return value.rstrip("/")


def _sha256_fingerprint(key: paramiko.PKey) -> str:
    digest = hashlib.sha256(key.asbytes()).digest()
    return "SHA256:" + base64.b64encode(digest).decode("ascii").rstrip("=")


class RobotConnection:
    """One SSH connection and one controlled swing-leg process."""

    def __init__(
        self,
        known_hosts_path: Path,
        command_snapshot_source_path: Path | None = None,
        temperature_tap_source_path: Path | None = None,
    ):
        self.known_hosts_path = known_hosts_path
        self._client: paramiko.SSHClient | None = None
        self._host_label = ""
        self._lock = threading.RLock()
        self._vendor_stop_lock = threading.Lock()
        self._run_channel: paramiko.Channel | None = None
        self._sdk_daemon_channel: paramiko.Channel | None = None
        self._sdk_daemon_ready = threading.Event()
        self._sdk_daemon_dir = ""
        self._sdk_command_seq = 0
        self._running = False
        self._run_exit_code: int | None = None
        # The vendor executable can exit with status 0 even when the selected
        # leg mask never enters a motion cycle.  Keep a small amount of local
        # run evidence so that the GUI never presents that as a completed test.
        self._vendor_run_started_monotonic: float | None = None
        self._vendor_test_started_seen = False
        self._vendor_countdown_seen = False
        self._vendor_startup_event = threading.Event()
        self._vendor_reader_done = threading.Event()
        self._vendor_reader_done.set()
        # Process exit and standard-service recovery are separate milestones.
        # Reports use the former; the next stage waits for the latter. Runtime7
        # direct images never enter the service-recovery path.
        self._vendor_process_exit_monotonic_ns: int | None = None
        self._vendor_service_restore_error = ""
        self._vendor_hard_fuse_expected_mask = 0
        self._vendor_hard_fuse_frame_seen = False
        self._vendor_hard_fuse_event = threading.Event()
        self._inspection_expected_masks: tuple[int, ...] = ()
        self._inspection_phase_index = 0
        self._inspection_complete_seen = False
        self._inspection_violation = ""
        self._inspection_frame_event = threading.Event()
        self._stage_expected_mask = 0
        self._stage_frame_event = threading.Event()
        self._stage_last_heartbeat_monotonic: float | None = None
        self._stage_heartbeat_frames = 0
        self._stage_violation = ""
        # Only the GUI preview is bounded. Formal runtime logs are written
        # through ``_log_sink`` before an item can leave this display buffer.
        self._logs: deque[tuple[int, str]] = deque(maxlen=4000)
        self._log_sequence = 0
        self._log_sink: Callable[[str], None] | None = None
        self._telemetry: deque[tuple[int, str]] = deque()
        self._telemetry_sequence = 0
        self._deployed_dir = ""
        self._runtime_parameter_defaults = dict(MXX5_DEFAULT_PARAMETERS)
        self._runtime_service_topology: RuntimeServiceTopology | None = None
        self._connected_host = ""
        self._connection_options: dict[str, Any] = {}
        self._compatibility_profile: CompatibilityProfile | None = None
        self._exclusive_control = False
        self._exclusive_ready = threading.Event()
        self._stop_requested = threading.Event()
        # No live adapter is installed by default.  Route-specific code may be
        # registered only after its operation names appear in the freshly
        # generated CompatibilityProfile.
        self._reference_runtime_adapter: ReferenceRuntimeAdapter | None = None
        self._reference_runtime_running = False
        self._reference_runtime_cancel = threading.Event()
        self._reference_runtime_done = threading.Event()
        self._reference_runtime_done.set()
        self._reference_runtime_thread: threading.Thread | None = None
        self._reference_runtime_error = ""
        self._factory_run_done = threading.Event()
        self._factory_run_done.set()
        self._factory_run_result: FactoryRunResult | None = None
        self._factory_motion_lock_acquired = threading.Event()
        self._factory_runner_identity_observed = threading.Event()
        self._factory_reference_cancel_path = ""
        self._latest_temperature_max_celsius: float | None = None
        self._latest_temperature_monotonic: float | None = None
        self._command_snapshot_source_path = (
            Path(command_snapshot_source_path)
            if command_snapshot_source_path is not None
            else Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_raw_command_snapshot.py"
        )
        self._temperature_tap_source_path = (
            Path(temperature_tap_source_path)
            if temperature_tap_source_path is not None
            else Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_temperature_tap.cpp"
        )

    def _reference_command_snapshot_source(self) -> tuple[str, str]:
        """Load and freeze the PC-owned read-only command-frame collector."""
        try:
            raw = self._command_snapshot_source_path.read_bytes()
        except OSError as exc:
            raise RobotError(
                "PC command snapshot helper is unavailable; reference motion remains locked"
            ) from exc
        try:
            source = raw.decode("utf-8").replace("\r\n", "\n")
        except UnicodeDecodeError as exc:
            raise RobotError("PC command snapshot helper is not UTF-8") from exc
        digest = hashlib.sha256(source.encode("utf-8")).hexdigest()
        if digest != COMMAND_SNAPSHOT_SOURCE_SHA256:
            raise RobotError(
                "PC command snapshot helper hash changed; review before reference motion"
            )
        if COMMAND_SNAPSHOT_HEREDOC in source or len(raw) > 64 * 1024:
            raise RobotError("PC command snapshot helper failed its stream boundary check")
        return source.rstrip("\n") + "\n", digest

    @property
    def connected(self) -> bool:
        client = self._client
        transport = client.get_transport() if client else None
        return bool(transport and transport.is_active())

    @property
    def running(self) -> bool:
        with self._lock:
            return bool(
                self._running
                or self._reference_runtime_running
                or not self._vendor_reader_done.is_set()
            )

    @property
    def factory_segment_active(self) -> bool:
        """True only while this connection still owns a live factory channel."""
        with self._lock:
            return bool(self._running and self._run_channel is not None)

    @property
    def runtime_service_topology(self) -> RuntimeServiceTopology | None:
        with self._lock:
            return self._runtime_service_topology

    @property
    def vendor_process_exit_monotonic_ns(self) -> int | None:
        """PC timestamp at owned vendor-process exit, before service recovery."""

        with self._lock:
            return self._vendor_process_exit_monotonic_ns

    @property
    def vendor_service_restore_error(self) -> str:
        with self._lock:
            return self._vendor_service_restore_error

    @property
    def inspection_phase_index(self) -> int:
        with self._lock:
            return self._inspection_phase_index

    @property
    def inspection_complete_seen(self) -> bool:
        with self._lock:
            return self._inspection_complete_seen

    @property
    def inspection_violation(self) -> str:
        with self._lock:
            return self._inspection_violation

    @property
    def stage_command_frame_seen(self) -> bool:
        with self._lock:
            return self._stage_frame_event.is_set() and not self._stage_violation

    @property
    def stage_command_heartbeat_age(self) -> float | None:
        """Age of the latest verified per-stage command frame heartbeat."""
        with self._lock:
            observed = self._stage_last_heartbeat_monotonic
            violation = self._stage_violation
        if observed is None or violation:
            return None
        return max(0.0, time.monotonic() - observed)

    @property
    def stage_violation(self) -> str:
        with self._lock:
            return self._stage_violation

    @property
    def host_label(self) -> str:
        return self._host_label

    @property
    def compatibility_profile(self) -> CompatibilityProfile | None:
        return self._compatibility_profile

    def _route_operation_verified(self, operation: str) -> bool:
        """Read operation authority only from the generated profile evidence."""
        profile = self._compatibility_profile
        if profile is None or not profile.motion_allowed:
            return False
        route_lookup = getattr(profile, "route", None)
        if not callable(route_lookup):
            return False
        assessment = route_lookup(profile.selected_motion_route)
        return bool(
            assessment
            and assessment.status == "supported"
            and operation in assessment.verified_operations
        )

    def _require_fresh_compatibility_profile(self) -> CompatibilityProfile:
        profile = self._compatibility_profile
        if profile is None:
            raise RobotError("fresh CompatibilityProfile is required")
        try:
            generated = datetime.fromisoformat(profile.generated_at)
            if generated.tzinfo is None:
                raise ValueError("timezone missing")
            age = (datetime.now(timezone.utc) - generated.astimezone(timezone.utc)).total_seconds()
        except (AttributeError, TypeError, ValueError) as exc:
            raise RobotError("CompatibilityProfile timestamp is invalid") from exc
        if age < -5.0 or age > COMPATIBILITY_PROFILE_MAX_AGE_SECONDS:
            raise RobotError(
                f"CompatibilityProfile is stale (age={age:.1f}s); run a new read-only probe"
            )
        return profile

    def install_reference_runtime_adapter(
        self, adapter: ReferenceRuntimeAdapter
    ) -> None:
        """Install a code-owned adapter; profile evidence still gates every start."""
        self._reference_runtime_adapter = adapter

    def start_reference_runtime(
        self,
        *,
        remote_dir: str,
        fatigue_plan: FatiguePlan,
        limit_plan: LimitProbePlan | None,
        wheel_plan: WheelLowSpeedPlan | None,
        parameters: dict[str, Any],
        sudo_password: str,
        trace: DebugTraceRecorder,
    ) -> None:
        private_parameters = sorted(
            str(key) for key in parameters if str(key).startswith("_reference_")
        )
        if private_parameters:
            raise RobotError(
                "reference runtime private parameters are adapter-owned: "
                + ",".join(private_parameters)
            )
        if self.running:
            raise RobotError("测试已经在运行")
        if trace.run_id != fatigue_plan.run_id:
            raise RobotError(
                "fatigue debug trace run_id does not match the immutable plan"
            )
        profile = self._require_fresh_compatibility_profile()
        if not profile.motion_allowed:
            raise RobotError("fresh CompatibilityProfile does not allow motion")
        plans = tuple(
            plan for plan in (fatigue_plan, limit_plan, wheel_plan) if plan is not None
        )
        blocked = [plan.blocked_reason for plan in plans if not plan.execution_allowed]
        if blocked:
            raise RobotError("reference runtime plan is blocked: " + "; ".join(blocked))
        if any(plan.route_name != profile.selected_motion_route for plan in plans):
            raise RobotError(
                "runtime plan route is stale relative to the fresh CompatibilityProfile"
            )
        operation_schedule = create_reference_operation_schedule(
            fatigue_plan, limit_plan, wheel_plan
        )
        adapter = self._reference_runtime_adapter
        if adapter is None:
            raise RobotError(
                "no code-installed reference runtime adapter is verified for this route"
            )
        if adapter.route_name != profile.selected_motion_route:
            raise RobotError("runtime adapter route does not match CompatibilityProfile")
        required = {FATIGUE_RUNTIME_OPERATION}
        if limit_plan is not None:
            required.add(LIMIT_EXPLORATION_OPERATION)
        if wheel_plan is not None:
            required.add(WHEEL_LOW_SPEED_OPERATION)
        profile_missing = sorted(
            operation
            for operation in required
            if not self._route_operation_verified(operation)
        )
        if profile_missing:
            raise RobotError(
                "fresh CompatibilityProfile lacks verified operations: "
                + ",".join(profile_missing)
            )
        missing = sorted(required - set(adapter.verified_operations))
        if missing:
            raise RobotError(
                "runtime adapter lacks verified operations: " + ",".join(missing)
            )
        normalized_remote_dir = _remote_dir(remote_dir)
        with self._lock:
            if self._running or self._reference_runtime_running:
                raise RobotError("测试已经在运行")
            self._reference_runtime_running = True
            self._reference_runtime_error = ""
            self._reference_runtime_cancel.clear()
            self._reference_runtime_done.clear()
        thread: threading.Thread | None = None
        try:
            # The trace is part of the immutable audit anchor.  If its first
            # write fails, no supervisor may remain advertised as running and
            # no remote command has been opened yet.
            trace.record(
                "runtime.supervisor_started",
                route=profile.selected_motion_route,
                operation_schedule=[item.to_dict() for item in operation_schedule],
                operator_parameter_keys_baked_into_plans=sorted(
                    str(key) for key in parameters
                ),
                raw_operator_parameters_forwarded=0,
            )
            thread = threading.Thread(
                target=self._run_reference_runtime_adapter,
                kwargs={
                    "adapter": adapter,
                    "remote_dir": normalized_remote_dir,
                    "fatigue_plan": fatigue_plan,
                    "limit_plan": limit_plan,
                    "wheel_plan": wheel_plan,
                    "operation_schedule": operation_schedule,
                    # Motion values have already been validated and frozen in
                    # fatigue/limit/wheel plans.  Never forward the mutable raw
                    # GUI dictionary to a transport adapter, where hidden gain
                    # keys could otherwise alter the audited command contract.
                    "parameters": {},
                    "sudo_password": sudo_password,
                    "trace": trace,
                },
                name=f"reference-runtime-{fatigue_plan.run_id}",
                daemon=True,
            )
            with self._lock:
                self._reference_runtime_thread = thread
            thread.start()
        except Exception as exc:
            # ``Thread.start`` does not normally raise after making a thread
            # live.  Keep the ownership flag if an exotic implementation does
            # so that the GUI still exposes Stop instead of falsely reporting
            # an idle controller.
            thread_is_alive = False
            if thread is not None:
                try:
                    thread_is_alive = thread.is_alive() is True
                except Exception:
                    thread_is_alive = False
            if not thread_is_alive:
                with self._lock:
                    self._reference_runtime_running = False
                    self._reference_runtime_thread = None
                    self._reference_runtime_done.set()
            try:
                trace.record(
                    "runtime.supervisor_start_failed",
                    exception_type=exc.__class__.__name__,
                    message=str(exc),
                )
            except Exception:
                pass
            raise

    def _run_reference_runtime_adapter(
        self,
        *,
        adapter: ReferenceRuntimeAdapter,
        remote_dir: str,
        fatigue_plan: FatiguePlan,
        limit_plan: LimitProbePlan | None,
        wheel_plan: WheelLowSpeedPlan | None,
        operation_schedule: tuple[ReferenceOperationTarget, ...],
        parameters: dict[str, Any],
        sudo_password: str,
        trace: DebugTraceRecorder,
    ) -> None:
        awake_guard = PcAwakeGuard()
        try:
            awake_mode = awake_guard.acquire()
            trace.record(
                "runtime.pc_awake_guard_acquired",
                mode=awake_mode,
                active=awake_guard.active,
                scope="reference_supervisor_thread",
            )
            adapter.start(
                self,
                remote_dir=remote_dir,
                fatigue_plan=fatigue_plan,
                limit_plan=limit_plan,
                wheel_plan=wheel_plan,
                operation_schedule=operation_schedule,
                parameters=parameters,
                sudo_password=sudo_password,
                trace=trace,
                cancel_requested=self._reference_runtime_cancel.is_set,
            )
        except Exception as exc:
            # An adapter bug or a diagnostic/logging failure must never strand
            # an already-started factory segment.  Retry only the exact
            # route-owned cancellation token; never fall back to process-name
            # cleanup that could stop another page's sender.
            cleanup_detail = ""
            if self.factory_segment_active:
                try:
                    cleanup_output = self.stop_reference_factory_segment(
                        remote_dir, sudo_password
                    )
                    cleanup_detail = f"; exact_cleanup={cleanup_output}"
                except Exception as cleanup_exc:
                    cleanup_detail = (
                        "; exact_cleanup_failed="
                        f"{cleanup_exc.__class__.__name__}: {cleanup_exc}"
                    )
            reason = f"{exc.__class__.__name__}: {exc}{cleanup_detail}"
            with self._lock:
                self._reference_runtime_error = reason
            self._append_log(f"[疲劳运行] 适配器异常退出：{reason}")
            try:
                trace.record(
                    "runtime.adapter_failed",
                    exception_type=exc.__class__.__name__,
                    message=str(exc),
                )
            except Exception:
                pass
        else:
            self._append_log("[疲劳运行] 适配器已完成并返回")
            try:
                trace.record("runtime.adapter_finished")
            except Exception:
                pass
        finally:
            try:
                release_state = awake_guard.release()
            except Exception as exc:
                self._append_log(
                    "[疲劳安全] PC 防休眠请求释放异常；工作线程退出后 Windows "
                    f"会自动清除线程状态：{exc.__class__.__name__}: {exc}"
                )
                try:
                    trace.record(
                        "runtime.pc_awake_guard_release_failed",
                        exception_type=exc.__class__.__name__,
                        message=str(exc),
                    )
                except Exception:
                    pass
            else:
                try:
                    trace.record(
                        "runtime.pc_awake_guard_released",
                        state=release_state,
                    )
                except Exception:
                    pass
            with self._lock:
                self._reference_runtime_running = False
                self._reference_runtime_thread = None
                self._reference_runtime_done.set()

    def wait_reference_runtime(self, timeout: float | None = None) -> bool:
        """Wait only for tests/controlled shutdown; the GUI never blocks here."""
        return self._reference_runtime_done.wait(timeout)

    @property
    def reference_runtime_error(self) -> str:
        with self._lock:
            return self._reference_runtime_error

    def request_reference_runtime_cancel(self) -> bool:
        """Request a cooperative stop without waiting for the long-run adapter."""
        with self._lock:
            active = self._reference_runtime_running
        if not active:
            return False
        already_requested = self._reference_runtime_cancel.is_set()
        self._reference_runtime_cancel.set()
        if not already_requested:
            self._append_log("[疲劳运行] 已请求安全取消，正在等待当前控制段清理")
        return True

    def update_reference_temperature(
        self,
        maximum_celsius: float,
        *,
        observed_monotonic: float | None = None,
    ) -> None:
        """Mirror existing read-only telemetry into the fatigue safety gate."""
        value = float(maximum_celsius)
        observed = (
            time.monotonic()
            if observed_monotonic is None
            else float(observed_monotonic)
        )
        if not math.isfinite(value) or not math.isfinite(observed):
            raise RobotError("temperature checkpoint must be finite")
        with self._lock:
            previous = self._latest_temperature_monotonic
            if previous is not None and observed < previous:
                raise RobotError("temperature checkpoint clock regressed")
            self._latest_temperature_max_celsius = value
            self._latest_temperature_monotonic = observed

    def reference_temperature(self, *, maximum_age_seconds: float = 15.0) -> float | None:
        age_limit = float(maximum_age_seconds)
        if not math.isfinite(age_limit) or age_limit <= 0.0:
            raise RobotError("temperature maximum age must be positive")
        with self._lock:
            value = self._latest_temperature_max_celsius
            observed = self._latest_temperature_monotonic
        if value is None or observed is None:
            return None
        age = time.monotonic() - observed
        if age < 0.0 or age > age_limit:
            return None
        return value

    def _append_log(self, line: str) -> None:
        line = line.rstrip("\r\n")
        if not line:
            return
        with self._lock:
            self._log_sequence += 1
            self._logs.append((self._log_sequence, line))
            sink = self._log_sink
        if sink is not None:
            sink(line)

    def set_log_sink(self, sink: Callable[[str], None] | None) -> None:
        """Install the durable PC-local sink for every complete SSH line."""

        if sink is not None and not callable(sink):
            raise TypeError("log sink must be callable or None")
        with self._lock:
            self._log_sink = sink

    def logs_after(self, sequence: int) -> tuple[int, list[str]]:
        with self._lock:
            rows = [line for seq, line in self._logs if seq > sequence]
            return self._log_sequence, rows

    def _append_telemetry(self, line: str) -> None:
        line = line.rstrip("\r\n")
        if not line.startswith("CD1_TEMPERATURE_V1 "):
            return
        with self._lock:
            self._telemetry_sequence += 1
            self._telemetry.append((self._telemetry_sequence, line))

    def telemetry_after(self, sequence: int) -> tuple[int, list[str]]:
        with self._lock:
            rows = [line for seq, line in self._telemetry if seq > sequence]
            return self._telemetry_sequence, rows

    def discard_telemetry_through(self, sequence: int) -> None:
        """Release telemetry already consumed by the sole preload observer."""

        with self._lock:
            while self._telemetry and self._telemetry[0][0] <= sequence:
                self._telemetry.popleft()

    @staticmethod
    def _reject_remote_persistent_write(operation: str) -> None:
        if not REMOTE_PERSISTENT_WRITES_ENABLED:
            raise RobotError(
                f"{operation} is disabled: robot persistent files are read-only; "
                "use the existing-file CompatibilityProfile path instead"
            )

    def build_reference_fatigue_plan(
        self,
        archive_path: Path,
        legs: list[int] | tuple[int, ...],
        joints: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
    ) -> FatiguePlan:
        """Build a local fatigue schedule without touching the robot.

        The schedule is anchored to the original vendor archive and inherits
        the current CompatibilityProfile gate.  It does not deploy, modify, or
        invoke the reference executable; a later executor must still complete
        its own fresh compatibility and feedback checks.
        """
        profile = self._compatibility_profile
        body_joints = tuple(int(joint) for joint in joints if int(joint) in (1, 2, 3))
        minimum_cycle_seconds = 2.0
        adjustment_reasons: list[str] = []
        if body_joints:
            preview = self.build_reference_limit_probe_plan(
                legs, body_joints, parameters
            )
            # One complete contact cycle is centre -> side A -> side B ->
            # midpoint.  Add bounded acceleration and settling allowance so
            # the vendor process cannot time out midway through a safe return.
            minimum_cycle_seconds = (
                4.0 * preview.maximum_travel / preview.approach_speed
                + 4.0 * preview.approach_speed / preview.approach_acceleration
                + 2.0 * preview.settle_seconds
            )
            adjustment_reasons.append(
                "raised_to_cover_center_to_both_limits_midpoint_return_"
                "plus_acceleration_and_settle"
            )
        if 4 in {int(joint) for joint in joints}:
            wheel_preview = self.build_reference_wheel_low_speed_plan(
                legs, parameters
            )
            # One wheel cycle contains two coordinated zero-speed handoffs.
            # Each half-cycle must have enough room to ramp, decelerate, and
            # prove every selected J4 is stopped before reversing direction.
            wheel_minimum_cycle_seconds = (
                4.0
                * wheel_preview.target_speed_rad_s
                / wheel_preview.acceleration_rad_s2
                + 2.0 * wheel_preview.stop_confirmation_seconds
            )
            if wheel_minimum_cycle_seconds > 200.0:
                raise RobotError(
                    "wheel speed/acceleration requires a cycle longer than the "
                    "200 second verified contract bound"
                )
            minimum_cycle_seconds = max(
                minimum_cycle_seconds, wheel_minimum_cycle_seconds
            )
            adjustment_reasons.append(
                "raised_to_cover_two_wheel_ramps_and_feedback_proven_stops"
            )
        return create_fatigue_plan(
            archive_path,
            legs=legs,
            joints=joints,
            cycle_count=parameters.get("cycle_count", 1),
            cycle_seconds=parameters.get("motion_seconds", 8.0),
            minimum_cycle_seconds=minimum_cycle_seconds,
            cycle_seconds_adjustment_reason=";".join(adjustment_reasons),
            segment_cycles=parameters.get("fatigue_segment_cycles", 20),
            pause_seconds=parameters.get("fatigue_pause_seconds", 5.0),
            maximum_hours=parameters.get("fatigue_maximum_hours", 8.0),
            temperature_limit_celsius=parameters.get("temperature_limit", 65.0),
            route_motion_allowed=bool(profile and profile.motion_allowed),
            route_name=profile.selected_motion_route if profile else "none",
            fatigue_route_verified=self._route_operation_verified(
                FATIGUE_RUNTIME_OPERATION
            ),
            test_environment_mode=parameters.get(
                "test_environment_mode", "unconfirmed"
            ),
            test_environment_acknowledged=parameters.get(
                "test_environment_acknowledged", False
            ),
        )

    def build_reference_limit_probe_plan(
        self,
        legs: list[int] | tuple[int, ...],
        joints: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
    ) -> LimitProbePlan:
        """Build the PC-only approach/confirm/backoff contract for a route adapter."""
        profile = self._compatibility_profile
        selected_joints = {int(joint) for joint in joints}
        torque_limit = parameters.get(
            "wheel_torque_limit" if selected_joints == {4} else "torque_limit",
            2.0 if selected_joints == {4} else 3.0,
        )
        reverse_cycles = parameters.get("maximum_reverse_cycles")
        if reverse_cycles is None:
            try:
                requested_cycles = float(parameters.get("cycle_count", 1))
                segment_cycles = float(
                    parameters.get("fatigue_segment_cycles", 20)
                )
                # One low-level contract executes only one bounded segment.
                # Sizing this guard from the full multi-hour cycle count can
                # reject an otherwise valid 200000-cycle *plan* before the
                # 24-hour duration gate has a chance to explain the real
                # problem.  Keep the reversal budget exact to the largest
                # segment that can actually reach one vendor process.
                reverse_cycles = 2.0 * min(
                    requested_cycles, segment_cycles
                )
            except (TypeError, ValueError):
                reverse_cycles = parameters.get("cycle_count", 1)
        return create_limit_probe_plan(
            legs=legs,
            joints=joints,
            approach_speed=parameters.get("limit_speed", 0.05),
            approach_acceleration=parameters.get("limit_acceleration", 0.02),
            settle_seconds=parameters.get("limit_settle_seconds", 0.30),
            maximum_travel=parameters.get("limit_max_travel", parameters.get("motion_amplitude", 0.25)),
            torque_confirm_nm=torque_limit,
            torque_rise_nm=parameters.get("torque_rise_nm", 0.20),
            stall_speed=parameters.get("stall_velocity", parameters.get("velocity_limit", 0.03)),
            tracking_error=parameters.get("tracking_error", 0.01),
            backoff_distance=parameters.get("position_margin", 0.015),
            feedback_timeout_seconds=parameters.get("feedback_timeout", 0.75),
            contact_confirmation_samples=parameters.get("contact_confirmation_samples", 3),
            emergency_torque_nm=parameters.get("emergency_torque_limit"),
            maximum_reverse_cycles=reverse_cycles,
            route_motion_allowed=bool(profile and profile.motion_allowed),
            route_name=profile.selected_motion_route if profile else "none",
            limit_route_verified=self._route_operation_verified(
                LIMIT_EXPLORATION_OPERATION
            ),
        )

    def build_reference_wheel_low_speed_plan(
        self,
        legs: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
    ) -> WheelLowSpeedPlan:
        """Build a human-speed-controlled, feedback-clamped J4 plan on the PC."""
        profile = self._compatibility_profile
        return create_wheel_low_speed_plan(
            legs=legs,
            target_speed_rad_s=parameters.get("wheel_speed", 0.05),
            acceleration_rad_s2=parameters.get("wheel_acceleration", 0.03),
            maximum_position_lead_rad=parameters.get("wheel_position_lead", 0.05),
            feedback_timeout_seconds=parameters.get("feedback_timeout", 0.75),
            resistance_torque_nm=parameters.get("wheel_torque_limit", 2.0),
            emergency_torque_nm=parameters.get("wheel_emergency_torque_limit"),
            stall_speed_rad_s=parameters.get("stall_velocity", 0.02),
            overspeed_limit_rad_s=parameters.get("wheel_position_overspeed"),
            stop_speed_threshold_rad_s=parameters.get("wheel_stop_speed", 0.005),
            stop_confirmation_seconds=parameters.get("wheel_stop_confirmation_seconds", 0.60),
            contact_confirmation_samples=parameters.get("contact_confirmation_samples", 3),
            route_motion_allowed=bool(profile and profile.motion_allowed),
            route_name=profile.selected_motion_route if profile else "none",
            wheel_route_verified=self._route_operation_verified(
                WHEEL_LOW_SPEED_OPERATION
            ),
        )

    def _probe_server_key(self, host: str, port: int, timeout: float = 8.0) -> paramiko.PKey:
        sock = socket.create_connection((host, port), timeout=timeout)
        transport = paramiko.Transport(sock)
        try:
            transport.start_client(timeout=timeout)
            return transport.get_remote_server_key()
        finally:
            transport.close()
            sock.close()

    def connect(
        self,
        host: str,
        port: int,
        username: str,
        auth_mode: str,
        password: str = "",
        key_path: str = "",
        accept_host_key: bool = False,
    ) -> dict[str, str]:
        host = host.strip()
        username = username.strip()
        if not host or not username:
            raise RobotError("IP/主机名和 SSH 用户不能为空")
        if not 1 <= int(port) <= 65535:
            raise RobotError("SSH 端口必须在 1 到 65535 之间")

        self.disconnect()
        alias = host if int(port) == 22 else f"[{host}]:{int(port)}"
        host_keys = paramiko.HostKeys()
        if self.known_hosts_path.exists():
            host_keys.load(str(self.known_hosts_path))
        known = host_keys.lookup(alias)
        if not known:
            server_key = self._probe_server_key(host, int(port))
            if not accept_host_key:
                raise HostKeyConfirmationRequired(
                    alias,
                    server_key.get_name(),
                    _sha256_fingerprint(server_key),
                )
            self.known_hosts_path.parent.mkdir(parents=True, exist_ok=True)
            host_keys.add(alias, server_key.get_name(), server_key)
            host_keys.save(str(self.known_hosts_path))

        client = paramiko.SSHClient()
        client.load_host_keys(str(self.known_hosts_path))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        kwargs: dict[str, Any] = {
            "hostname": host,
            "port": int(port),
            "username": username,
            "timeout": 10,
            "banner_timeout": 10,
            "auth_timeout": 12,
        }
        if auth_mode == "password":
            if not password:
                raise RobotError("密码认证时 SSH 密码不能为空")
            kwargs.update(password=password, allow_agent=False, look_for_keys=False)
        elif auth_mode == "key":
            local_key = Path(key_path).expanduser()
            if not local_key.is_file():
                raise RobotError("找不到 SSH 私钥文件")
            kwargs.update(
                key_filename=str(local_key),
                passphrase=password or None,
                allow_agent=False,
                look_for_keys=False,
            )
        elif auth_mode == "agent":
            kwargs.update(allow_agent=True, look_for_keys=True)
        else:
            raise RobotError("不支持的 SSH 认证方式")
        try:
            client.connect(**kwargs)
        except paramiko.BadHostKeyException as exc:
            client.close()
            raise HostKeyMismatch(
                f"{alias} 的 SSH 主机密钥与历史记录不一致；为防止误连设备，已拒绝连接"
            ) from exc
        except Exception:
            client.close()
            raise
        self._client = client
        self._connected_host = host
        self._connection_options = {
            "port": int(port),
            "username": username,
            "auth_mode": auth_mode,
            "password": password,
            "key_path": key_path,
        }
        self._compatibility_profile = None
        self._runtime_service_topology = None
        self._vendor_process_exit_monotonic_ns = None
        self._vendor_service_restore_error = ""
        self._host_label = f"{username}@{host}:{int(port)}"
        self._append_log(f"[连接] 已连接 {self._host_label}")
        transport = client.get_transport()
        assert transport is not None
        # A Runtime7 motion may intentionally remain active for hours.  Keep
        # the controlling SSH transport alive across otherwise quiet network
        # intervals so an idle NAT/switch entry cannot look like a user stop.
        transport.set_keepalive(15)
        return {
            "host": self._host_label,
            "fingerprint": _sha256_fingerprint(transport.get_remote_server_key()),
        }

    def disconnect(self) -> None:
        with self._lock:
            # A reference fatigue run can be between short motion segments, so
            # ``_run_channel`` is not its sole ownership proof.  Never let a
            # reconnect, window callback, or third-party caller erase the
            # unique cancel token / exact runner handle while any part of the
            # supervised run is still active or awaiting acknowledged cleanup.
            runtime_owned = bool(
                self._running
                or self._reference_runtime_running
                or not self._vendor_reader_done.is_set()
                or self._run_channel is not None
                or self._factory_reference_cancel_path
                or self._factory_motion_lock_acquired.is_set()
            )
            if runtime_owned:
                raise RobotError(
                    "motion runtime still owns this connection; request the "
                    "route-owned stop and wait for acknowledged cleanup before "
                    "disconnecting"
                )
            channel = self._run_channel
            self._run_channel = None
            daemon_channel = self._sdk_daemon_channel
            self._sdk_daemon_channel = None
            self._running = False
        if channel:
            channel.close()
        if daemon_channel:
            try:
                daemon_channel.sendall((json.dumps({"action": "shutdown"}) + "\n").encode("utf-8"))
                time.sleep(0.25)
            except Exception:
                pass
            daemon_channel.close()
        if self._client:
            self._client.close()
        self._client = None
        self._host_label = ""
        self._deployed_dir = ""
        self._connected_host = ""
        self._connection_options = {}
        self._compatibility_profile = None
        self._runtime_service_topology = None
        self._vendor_process_exit_monotonic_ns = None
        self._vendor_service_restore_error = ""
        self._sdk_daemon_dir = ""
        self._sdk_daemon_ready.clear()
        self._exclusive_control = False
        self._exclusive_ready.clear()
        self._factory_motion_lock_acquired.clear()
        self._stop_requested.set()

    def _transport(self) -> paramiko.Transport:
        if not self.connected:
            raise RobotError("尚未连接机器人")
        assert self._client is not None
        transport = self._client.get_transport()
        assert transport is not None
        return transport

    def _run(self, script: str, timeout: float = 20, stdin_text: str = "") -> tuple[int, str]:
        command = "sh -lc " + shlex.quote(script)
        channel = self._transport().open_session(timeout=timeout)
        channel.settimeout(timeout)
        channel.exec_command(command)
        if stdin_text:
            channel.sendall(stdin_text.encode("utf-8"))
        channel.shutdown_write()
        stdout = bytearray()
        stderr = bytearray()
        deadline = time.monotonic() + timeout
        try:
            while True:
                if channel.recv_ready():
                    stdout.extend(channel.recv(65536))
                if channel.recv_stderr_ready():
                    stderr.extend(channel.recv_stderr(65536))
                if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                    break
                if time.monotonic() >= deadline:
                    raise RobotError("远程命令执行超时")
                time.sleep(0.02)
            code = channel.recv_exit_status()
        finally:
            channel.close()
        combined = (stdout + stderr).decode("utf-8", errors="replace").strip()
        return code, combined

    @staticmethod
    def _run_with_client(
        client: paramiko.SSHClient,
        script: str,
        *,
        timeout: float,
    ) -> tuple[int, str]:
        transport = client.get_transport()
        if transport is None or not transport.is_active():
            raise RobotError("只读探针SSH连接不可用")
        command = "sh -lc " + shlex.quote(script)
        channel = transport.open_session(timeout=timeout)
        channel.settimeout(timeout)
        channel.exec_command(command)
        channel.shutdown_write()
        stdout = bytearray()
        stderr = bytearray()
        deadline = time.monotonic() + timeout
        try:
            while True:
                if channel.recv_ready():
                    stdout.extend(channel.recv(65536))
                if channel.recv_stderr_ready():
                    stderr.extend(channel.recv_stderr(65536))
                if (
                    channel.exit_status_ready()
                    and not channel.recv_ready()
                    and not channel.recv_stderr_ready()
                ):
                    break
                if time.monotonic() >= deadline:
                    raise RobotError("只读探针执行超时")
                time.sleep(0.02)
            code = channel.recv_exit_status()
        finally:
            channel.close()
        return code, (stdout + stderr).decode("utf-8", errors="replace").strip()

    def _connect_read_only_peer(
        self,
        host: str,
        *,
        accept_host_key: bool,
    ) -> tuple[paramiko.SSHClient, str]:
        options = self._connection_options
        if not options:
            raise RobotError("缺少当前SSH认证参数，无法核验伴随节点")
        port = int(options["port"])
        alias = host if port == 22 else f"[{host}]:{port}"
        host_keys = paramiko.HostKeys()
        if self.known_hosts_path.exists():
            host_keys.load(str(self.known_hosts_path))
        known = host_keys.lookup(alias)
        if not known:
            server_key = self._probe_server_key(host, port)
            if not accept_host_key:
                raise HostKeyConfirmationRequired(
                    alias,
                    server_key.get_name(),
                    _sha256_fingerprint(server_key),
                )
            self.known_hosts_path.parent.mkdir(parents=True, exist_ok=True)
            host_keys.add(alias, server_key.get_name(), server_key)
            host_keys.save(str(self.known_hosts_path))

        client = paramiko.SSHClient()
        client.load_host_keys(str(self.known_hosts_path))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        kwargs: dict[str, Any] = {
            "hostname": host,
            "port": port,
            "username": str(options["username"]),
            "timeout": 8,
            "banner_timeout": 8,
            "auth_timeout": 10,
        }
        auth_mode = str(options["auth_mode"])
        if auth_mode == "password":
            kwargs.update(
                password=str(options["password"]),
                allow_agent=False,
                look_for_keys=False,
            )
        elif auth_mode == "key":
            kwargs.update(
                key_filename=str(Path(str(options["key_path"])).expanduser()),
                passphrase=str(options["password"]) or None,
                allow_agent=False,
                look_for_keys=False,
            )
        else:
            kwargs.update(allow_agent=True, look_for_keys=True)
        try:
            client.connect(**kwargs)
        except Exception:
            client.close()
            raise
        transport = client.get_transport()
        assert transport is not None
        return client, _sha256_fingerprint(transport.get_remote_server_key())

    def detect_compatibility(
        self,
        pc_network: PcNetworkProfile,
        remote_dir: str,
        *,
        accept_companion_host_key: bool = False,
        _reference_runtime_owned: bool = False,
    ) -> CompatibilityProfile:
        """Build a PC-side profile using only read-only remote probes."""
        with self._lock:
            low_level_running = self._running
            reference_running = self._reference_runtime_running
        if low_level_running or (reference_running and not _reference_runtime_owned):
            raise RobotError("测试运行中，不能执行兼容性探测")
        if _reference_runtime_owned and not reference_running:
            raise RobotError("reference runtime profile refresh has no active supervisor")
        remote_dir = _remote_dir(remote_dir)
        identity_host = self._connected_host
        if not identity_host:
            raise RobotError("尚未连接identity/ECAN节点")
        identity_code, identity_output = self._run(
            identity_probe_script(remote_dir),
            timeout=15,
        )
        identity_transport = self._transport()
        identity = parse_node_probe(
            identity_host,
            "identity_ecan",
            identity_output,
            reachable=True,
            authenticated=True,
            fingerprint=_sha256_fingerprint(
                identity_transport.get_remote_server_key()
            ),
        )
        if identity_code != 0:
            identity = NodeEvidence(
                **{
                    **identity.__dict__,
                    "errors": identity.errors
                    + (f"identity_probe_exit={identity_code}",),
                }
            )

        companion_host = companion_host_for(identity_host, pc_network)
        if not companion_host or companion_host == identity_host:
            companion = unavailable_node(
                companion_host,
                "ros_sdk_companion",
                "没有独立的106伴随节点候选",
            )
        else:
            peer: paramiko.SSHClient | None = None
            try:
                peer, peer_fingerprint = self._connect_read_only_peer(
                    companion_host,
                    accept_host_key=accept_companion_host_key,
                )
                companion_code, companion_output = self._run_with_client(
                    peer,
                    companion_probe_script(),
                    timeout=28,
                )
                companion = parse_node_probe(
                    companion_host,
                    "ros_sdk_companion",
                    companion_output,
                    reachable=True,
                    authenticated=True,
                    fingerprint=peer_fingerprint,
                )
                if companion_code != 0:
                    companion = NodeEvidence(
                        **{
                            **companion.__dict__,
                            "errors": companion.errors
                            + (f"companion_probe_exit={companion_code}",),
                        }
                    )
            except HostKeyConfirmationRequired:
                raise
            except Exception as exc:
                companion = unavailable_node(
                    companion_host,
                    "ros_sdk_companion",
                    f"{exc.__class__.__name__}: {exc}",
                )
            finally:
                if peer is not None:
                    peer.close()
        profile = build_compatibility_profile(
            pc_network,
            identity,
            companion,
            wifi_entry_host=pc_network.wifi_entry_host,
        )
        self._compatibility_profile = profile
        self._append_log(
            "[兼容性] "
            f"class={profile.device_class} topology={profile.topology} "
            f"feedback={profile.feedback_state} "
            f"route={profile.selected_motion_route} "
            f"allowed={int(profile.motion_allowed)}"
        )
        if not profile.motion_allowed:
            self._deployed_dir = ""
        return profile

    def refresh_reference_runtime_profile(self, remote_dir: str) -> CompatibilityProfile:
        """Run the same read-only probe between supervised fatigue segments."""
        current = self._compatibility_profile
        if current is None:
            raise RobotError("reference runtime has no CompatibilityProfile to refresh")
        return self.detect_compatibility(
            current.pc_network,
            remote_dir,
            _reference_runtime_owned=True,
        )

    def select_existing_factory_controller(self, remote_dir: str) -> dict[str, str]:
        """Select an already-installed, exact verified controller read-only.

        This performs no upload, compile, rename, chmod, configuration edit or
        cleanup. A changed robot image is rejected so compatibility can be
        reviewed on the PC instead of silently overwriting the robot.
        """
        if self.running:
            raise RobotError("测试运行中，不能切换控制器")
        profile = self._compatibility_profile
        if profile is not None and not profile.motion_allowed:
            raise RobotError(
                "CompatibilityProfile未选出安全发送路线，运动入口失败闭锁："
                + profile.block_reason
            )
        remote_dir = _remote_dir(remote_dir)
        checks = []
        for name, digest in CD1_EXISTING_FACTORY_HASHES.items():
            target = f"{remote_dir}/{name}"
            checks.append(
                f"test \"$(sha256sum {shlex.quote(target)} 2>/dev/null "
                f"| awk '{{print $1}}')\" = {shlex.quote(digest)}"
            )
        script = (
            "set -e; "
            f"cd -- {shlex.quote(remote_dir)}; "
            "test -x swing_leg_run; "
            "test -r swing_leg_run.ini; "
            "test -r libcd1_factory_joint_isolator.so; "
            "test -x cd1_feedback_sniffer; "
            + "; ".join(checks)
            + "; "
            "grep -Eq '^enable_legs_mask=0x1$' swing_leg_run.ini; "
            "strings libcd1_factory_joint_isolator.so "
            "| grep -q 'CD1_REQUIRE_EXCLUSIVE_GATE'; "
            "strings libcd1_factory_joint_isolator.so "
            "| grep -q 'ISOLATOR_FEEDBACK_STREAM_ACTIVE'; "
            "strings libcd1_factory_joint_isolator.so "
            "| grep -q 'TORQUE_LIMIT_CONTACT'; "
            "printf 'EXISTING_FACTORY_READY dir=%s persistent_write=0\\n' \"$PWD\"; "
            "sha256sum swing_leg_run swing_leg_run.ini "
            "libcd1_factory_joint_isolator.so cd1_feedback_sniffer"
        )
        code, output = self._run(script, timeout=20)
        if code != 0 or "EXISTING_FACTORY_READY" not in output:
            raise RobotError(
                "机器狗上现有控制器与电脑端已验证版本不一致；"
                "为遵守只读原则，已拒绝覆盖或运行。\n"
                + output
            )
        self._deployed_dir = remote_dir
        self._append_log(
            f"[控制器] 已只读核验现有控制器：{remote_dir}（未部署、未改文件）"
        )
        return {"remote_dir": remote_dir, "verification": output}

    def preflight(self) -> list[dict[str, Any]]:
        checks: list[dict[str, Any]] = []

        def check(name: str, script: str, expected: str = "") -> None:
            code, output = self._run(script, timeout=12)
            ok = code == 0 and (not expected or expected in output)
            checks.append({"name": name, "ok": ok, "detail": output or f"exit={code}"})

        ros_prefix = "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
        check("CPU 架构", "uname -m", "aarch64")
        check(
            "ROS 关节接口",
            "bash -lc "
            + shlex.quote(
                ros_prefix
                + "python3 -c 'from drdds.msg import JointsData,JointsDataCmd; from drdds.srv import StdSrvInt32; print(\"ready\")'"
            ),
            "ready",
        )
        check(
            "/SDK_MODE 服务",
            "bash -lc "
            + shlex.quote(ros_prefix + "ros2 service type /SDK_MODE 2>/dev/null"),
            "drdds/srv/StdSrvInt32",
        )
        check(
            "/JOINTS/POWER service",
            "bash -lc "
            + shlex.quote(ros_prefix + "ros2 service type /JOINTS/POWER 2>/dev/null"),
            "drdds/srv/StdSrvInt32",
        )
        check(
            "/JOINTS_DATA 反馈",
            "bash -lc "
            + shlex.quote(
                ros_prefix
                + "sample=$(timeout 8 ros2 topic echo /JOINTS_DATA_10HZ --once 2>/dev/null || true); "
                "count=$(printf '%s\\n' \"$sample\" | grep -c 'status_word:'); "
                "test \"$count\" -eq 16 && "
                "echo \"ready topic=/JOINTS_DATA_10HZ joints=$count\""
            ),
            "ready",
        )
        check(
            "控制进程互斥",
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "conflicts=$(ps -eo comm=,args= | awk "
            "'$1 == \"python3\" && "
            "$0 ~ /cd1_joint_motion_test[.]txt/ && "
            "$0 !~ / --server$/ {print}'); "
            "test -z \"$conflicts\" && echo ready",
            "ready",
        )
        ok_count = sum(1 for item in checks if item["ok"])
        self._append_log(f"[预检] {ok_count}/{len(checks)} 项通过")
        return checks

    def deploy_sdk_program(self, local_program: Path, remote_dir: str) -> dict[str, str]:
        """Upload the feedback-guarded ROS 2 controller used by the one-click UI."""
        self._reject_remote_persistent_write("deploy_sdk_program")
        if self.running:
            raise RobotError("测试运行中，不能覆盖控制程序")
        if not local_program.is_file():
            raise RobotError(f"找不到 SDK 控制程序: {local_program}")
        remote_dir = _remote_dir(remote_dir)
        remote_program = f"{remote_dir}/cd1_joint_motion_test.txt"
        expected_hash = hashlib.sha256(local_program.read_bytes()).hexdigest()
        code, output = self._run(f"umask 077 && mkdir -p -- {shlex.quote(remote_dir)}")
        if code != 0:
            raise RobotError(f"创建远程目录失败: {output}")
        code, output = self._run(
            f"test -f {shlex.quote(remote_program)} && "
            f"test \"$(sha256sum {shlex.quote(remote_program)} | awk '{{print $1}}')\" = "
            f"{shlex.quote(expected_hash)} && echo ready",
            timeout=5,
        )
        if code == 0 and "ready" in output:
            self._deployed_dir = remote_dir
            self._append_log("[部署] 远端控制程序已是当前版本，跳过重复上传")
            return {"remote_dir": remote_dir, "program": remote_program, "sha256": expected_hash}
        assert self._client is not None
        sftp = self._client.open_sftp()
        temporary = remote_program + ".upload"
        try:
            sftp.put(str(local_program), temporary)
            sftp.chmod(temporary, 0o700)
            try:
                sftp.posix_rename(temporary, remote_program)
            except OSError:
                code, output = self._run(
                    f"mv -f -- {shlex.quote(temporary)} {shlex.quote(remote_program)}"
                )
                if code != 0:
                    raise RobotError(f"替换远程 SDK 控制程序失败: {output}")
        finally:
            sftp.close()
        validate = (
            f"test \"$(sha256sum {shlex.quote(remote_program)} | awk '{{print $1}}')\" = "
            f"{shlex.quote(expected_hash)} && "
            f"python3 -c \"compile(open('{remote_program}', encoding='utf-8').read(), "
            f"'{remote_program}', 'exec')\" && echo ready"
        )
        code, output = self._run(validate, timeout=15)
        if code != 0 or "ready" not in output:
            raise RobotError(f"SDK 控制程序校验失败: {output}")
        self._deployed_dir = remote_dir
        self._append_log(f"[部署] 安全 SDK 控制程序已上传到 {remote_program}")
        return {"remote_dir": remote_dir, "program": remote_program, "sha256": expected_hash}

    def prepare_direct_cycle_controller(
        self,
        local_base_source: Path,
        local_cycle_source: Path,
        remote_dir: str,
    ) -> dict[str, str]:
        """Upload and compile the direct ECAN cycle controller on the CD1."""
        self._reject_remote_persistent_write("prepare_direct_cycle_controller")
        if self.running:
            raise RobotError("测试运行中，不能覆盖控制程序")
        for source in (local_base_source, local_cycle_source):
            if not source.is_file():
                raise RobotError(f"找不到直连控制器源码: {source}")
        remote_dir = _remote_dir(remote_dir)
        remote_base = f"{remote_dir}/cd1_direct_controller.cpp"
        remote_cycle = f"{remote_dir}/cd1_cycle_controller.cpp"
        remote_binary = f"{remote_dir}/cd1_cycle_controller"
        remote_stamp = f"{remote_dir}/.cd1_cycle.sha256"
        expected_hash = hashlib.sha256(
            local_base_source.read_bytes() + b"\0" + local_cycle_source.read_bytes()
        ).hexdigest()

        code, output = self._run(f"umask 077 && mkdir -p -- {shlex.quote(remote_dir)}")
        if code != 0:
            raise RobotError(f"创建远程目录失败: {output}")
        code, output = self._run(
            f"test -x {shlex.quote(remote_binary)} && "
            f"test \"$(cat {shlex.quote(remote_stamp)} 2>/dev/null)\" = "
            f"{shlex.quote(expected_hash)} && echo ready",
            timeout=8,
        )
        if code == 0 and "ready" in output:
            self._deployed_dir = remote_dir
            self._append_log("[控制器] 直连循环控制器已是当前版本")
            return {
                "remote_dir": remote_dir,
                "program": remote_binary,
                "sha256": expected_hash,
            }

        assert self._client is not None
        sftp = self._client.open_sftp()
        temporary_files = (
            (local_base_source, remote_base + ".upload", remote_base),
            (local_cycle_source, remote_cycle + ".upload", remote_cycle),
        )
        try:
            for local_source, temporary, target in temporary_files:
                sftp.put(str(local_source), temporary)
                sftp.chmod(temporary, 0o600)
                try:
                    sftp.posix_rename(temporary, target)
                except OSError:
                    move_code, move_output = self._run(
                        f"mv -f -- {shlex.quote(temporary)} {shlex.quote(target)}"
                    )
                    if move_code != 0:
                        raise RobotError(f"替换远程控制器源码失败: {move_output}")
        finally:
            sftp.close()

        build_script = (
            f"cd -- {shlex.quote(remote_dir)} && "
            "g++ -std=c++17 -O2 -Wall -Wextra -pedantic "
            "cd1_cycle_controller.cpp -o cd1_cycle_controller.upload -pthread && "
            "chmod 700 cd1_cycle_controller.upload && "
            "mv -f cd1_cycle_controller.upload cd1_cycle_controller && "
            f"printf '%s' {shlex.quote(expected_hash)} > {shlex.quote(remote_stamp)} && "
            "./cd1_cycle_controller --help"
        )
        code, output = self._run(build_script, timeout=60)
        if code != 0 or "joint 4 is always treated as a wheel" not in output:
            raise RobotError(f"直连控制器编译或校验失败:\n{output}")
        self._deployed_dir = remote_dir
        self._append_log(f"[控制器] 直连循环控制器已部署到 {remote_binary}")
        return {
            "remote_dir": remote_dir,
            "program": remote_binary,
            "sha256": expected_hash,
        }

    def prepare_factory_isolator_controller(
        self,
        archive_path: Path,
        isolator_source: Path,
        sniffer_source: Path,
        remote_dir: str,
        *,
        factory_binary_path: Path | None = None,
        factory_config_path: Path | None = None,
    ) -> dict[str, str]:
        """Deploy the vendor binary plus the tested joint-selection filter."""
        self._reject_remote_persistent_write(
            "prepare_factory_isolator_controller"
        )
        if self.running:
            raise RobotError("测试运行中，不能覆盖控制程序")
        sources = [archive_path, isolator_source, sniffer_source]
        if (factory_binary_path is None) != (factory_config_path is None):
            raise RobotError("快速原厂程序和已验证配置必须同时提供")
        if factory_binary_path is not None and factory_config_path is not None:
            sources.extend((factory_binary_path, factory_config_path))
        for source in sources:
            if not source.is_file():
                raise RobotError(f"找不到原厂控制载荷: {source}")
        remote_dir = _remote_dir(remote_dir)
        remote_binary = f"{remote_dir}/swing_leg_run"
        remote_ini = f"{remote_dir}/swing_leg_run.ini"
        remote_isolator_source = f"{remote_dir}/cd1_factory_joint_isolator.cpp"
        remote_isolator = f"{remote_dir}/libcd1_factory_joint_isolator.so"
        remote_sniffer_source = f"{remote_dir}/cd1_direct_controller.cpp"
        remote_sniffer = f"{remote_dir}/cd1_feedback_sniffer"
        remote_stamp = f"{remote_dir}/.factory_isolator.sha256"

        with tempfile.TemporaryDirectory(prefix="swing-leg-factory-") as temp_dir:
            if factory_binary_path is not None and factory_config_path is not None:
                binary, ini = factory_binary_path, factory_config_path
            else:
                binary, ini = extract_payload(archive_path, Path(temp_dir))
            expected_hash = hashlib.sha256(
                binary.read_bytes()
                + b"\0"
                + ini.read_bytes()
                + b"\0"
                + isolator_source.read_bytes()
                + b"\0"
                + sniffer_source.read_bytes()
            ).hexdigest()

            code, output = self._run(
                f"umask 077 && mkdir -p -- {shlex.quote(remote_dir)} && "
                f"if test -x {shlex.quote(remote_binary)} && "
                f"test -x {shlex.quote(remote_sniffer)} && "
                f"test -r {shlex.quote(remote_isolator)} && "
                f"test \"$(cat {shlex.quote(remote_stamp)} 2>/dev/null)\" = "
                f"{shlex.quote(expected_hash)}; then echo ready; fi",
                timeout=15,
            )
            if code != 0:
                raise RobotError(f"检查远程控制器失败: {output}")
            if code == 0 and "ready" in output:
                self._deployed_dir = remote_dir
                self._append_log("[控制器] 原厂隔离控制器已是当前版本")
                return {
                    "remote_dir": remote_dir,
                    "program": remote_binary,
                    "sha256": expected_hash,
                }

            assert self._client is not None
            sftp = self._client.open_sftp()
            uploads = (
                (binary, remote_binary, 0o700),
                (ini, remote_ini, 0o600),
                (isolator_source, remote_isolator_source, 0o600),
                (sniffer_source, remote_sniffer_source, 0o600),
            )
            try:
                for local_path, target, mode in uploads:
                    temporary = target + ".upload"
                    sftp.put(str(local_path), temporary)
                    sftp.chmod(temporary, mode)
                    try:
                        sftp.posix_rename(temporary, target)
                    except OSError:
                        move_code, move_output = self._run(
                            f"mv -f -- {shlex.quote(temporary)} {shlex.quote(target)}"
                        )
                        if move_code != 0:
                            raise RobotError(
                                f"替换远程原厂控制文件失败: {move_output}"
                            )
            finally:
                sftp.close()

        build_script = (
            f"cd -- {shlex.quote(remote_dir)} && "
            "g++ -std=c++17 -O2 -Wall -Wextra -pedantic -shared -fPIC "
            "cd1_factory_joint_isolator.cpp "
            "-o libcd1_factory_joint_isolator.upload.so -ldl -pthread && "
            "chmod 700 libcd1_factory_joint_isolator.upload.so && "
            "mv -f libcd1_factory_joint_isolator.upload.so "
            "libcd1_factory_joint_isolator.so && "
            "g++ -std=c++17 -O2 -Wall -Wextra -pedantic "
            "cd1_direct_controller.cpp -o cd1_feedback_sniffer.upload -pthread && "
            "chmod 700 cd1_feedback_sniffer.upload && "
            "mv -f cd1_feedback_sniffer.upload cd1_feedback_sniffer && "
            f"printf '%s' {shlex.quote(expected_hash)} > {shlex.quote(remote_stamp)} && "
            "env LD_PRELOAD=./libcd1_factory_joint_isolator.so /bin/true && "
            "file swing_leg_run libcd1_factory_joint_isolator.so "
            "cd1_feedback_sniffer"
        )
        code, output = self._run(build_script, timeout=70)
        if (
            code != 0
            or "ARM aarch64" not in output
            or "shared object" not in output
        ):
            raise RobotError(f"原厂隔离控制器编译或校验失败:\n{output}")
        self._deployed_dir = remote_dir
        self._append_log(f"[控制器] 原厂隔离控制器已部署到 {remote_dir}")
        return {
            "remote_dir": remote_dir,
            "program": remote_binary,
            "sha256": expected_hash,
        }

    def ensure_sdk_controller(self, remote_dir: str) -> None:
        raise RobotError(
            "official_global_sdk=unsupported_for_isolated_joint; "
            "the legacy SDK daemon entry is permanently disabled"
        )
        remote_dir = _remote_dir(remote_dir)
        if self._deployed_dir != remote_dir:
            raise RobotError("常驻控制程序尚未部署")
        with self._lock:
            channel = self._sdk_daemon_channel
            if channel is not None and not channel.exit_status_ready() and self._sdk_daemon_ready.is_set():
                return
        remote_program = f"{remote_dir}/cd1_joint_motion_test.txt"
        root_script = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            f"cd -- {shlex.quote(remote_dir)}; "
            f"exec python3 -u {shlex.quote(remote_program)} --server"
        )
        channel = self._transport().open_session(timeout=10)
        channel.exec_command("bash -lc " + shlex.quote(root_script))
        self._sdk_daemon_ready.clear()
        with self._lock:
            self._sdk_daemon_channel = channel
            self._sdk_daemon_dir = remote_dir
        threading.Thread(target=self._read_sdk_daemon_output, args=(channel,), daemon=True).start()
        if not self._sdk_daemon_ready.wait(8.0):
            channel.close()
            with self._lock:
                if self._sdk_daemon_channel is channel:
                    self._sdk_daemon_channel = None
            raise RobotError("常驻控制器启动超时")

    def prepare_sdk_controller(self, local_program: Path, remote_dir: str) -> None:
        # This legacy routine first killed a remote service before reaching the
        # deployment guard.  Keep the hard lock first so even a direct caller
        # cannot alter a robot process while persistent-file writes are banned.
        self._reject_remote_persistent_write("prepare_sdk_controller")
        remote_dir = _remote_dir(remote_dir)
        remote_program = f"{remote_dir}/cd1_joint_motion_test.txt"
        pattern = f"^python3 -u {remote_program} --server$"
        code, output = self._run(
            f"pids=$(pgrep -f {shlex.quote(pattern)} 2>/dev/null || true); "
            "if test -n \"$pids\"; then "
            "kill -TERM $pids 2>/dev/null || true; "
            "i=0; while test -n \"$(pgrep -f "
            f"{shlex.quote(pattern)}"
            " 2>/dev/null)\" && test $i -lt 20; do "
            "sleep 0.05; i=$((i+1)); done; "
            "fi; "
            "test -z \"$(pgrep -f "
            f"{shlex.quote(pattern)}"
            " 2>/dev/null)\" && echo ready",
            timeout=5,
        )
        if code != 0 or "ready" not in output:
            raise RobotError("无法清理设备上的旧控制器进程")
        self.deploy_sdk_program(local_program, remote_dir)
        self.ensure_sdk_controller(remote_dir)

    def _read_sdk_daemon_output(self, channel: paramiko.Channel) -> None:
        stdout_pending = b""
        stderr_pending = b""

        def handle_line(line: str, prefix: str = "") -> None:
            text = prefix + line.rstrip("\r")
            if not text:
                return
            self._append_log(text)
            if line == "SERVER_READY":
                self._sdk_daemon_ready.set()
            elif line.startswith("RUN_STARTED "):
                with self._lock:
                    self._running = True
            elif line.startswith("RUN_FINISHED "):
                match = re.search(r"code=(\d+)", line)
                code = int(match.group(1)) if match else -1
                with self._lock:
                    self._run_exit_code = code
                    self._running = False
                if code == 0:
                    self._append_log("[结果] 关节反馈确认成功")
                elif code == 3:
                    self._append_log("[结果] 有指令但反馈幅度不足")
                elif code == 130:
                    self._append_log("[结果] 测试已停止")
                else:
                    self._append_log(f"[结果] 测试失败，exit={code}")

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                handle_line(raw.decode("utf-8", errors="replace"), prefix)
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(channel.recv_stderr(65536), stderr_pending, "[stderr] ")
                if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                    break
                time.sleep(0.02)
            if stdout_pending:
                handle_line(stdout_pending.decode("utf-8", errors="replace"))
            if stderr_pending:
                handle_line(stderr_pending.decode("utf-8", errors="replace"), "[stderr] ")
        except Exception as exc:
            self._append_log(f"[控制器] 日志通道中断: {exc}")
        finally:
            self._sdk_daemon_ready.clear()
            with self._lock:
                if self._sdk_daemon_channel is channel:
                    self._sdk_daemon_channel = None
                    self._sdk_daemon_dir = ""
                self._running = False
            channel.close()

    def start_sdk_motion(
        self,
        remote_dir: str,
        legs: list[int] | tuple[int, ...],
        joints: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
    ) -> None:
        raise RobotError(
            "official_global_sdk=unsupported_for_isolated_joint; "
            "no SDK motion fallback is permitted"
        )
        remote_dir = _remote_dir(remote_dir)
        if self.running:
            raise RobotError("测试已经在运行")
        if self.connected:
            raise RobotError(
                "official_global_sdk=unsupported_for_isolated_joint；"
                "底层SDK发送入口已锁死，任何页面均不得绕过"
            )
        if self._deployed_dir != remote_dir:
            raise RobotError("安全 SDK 控制程序尚未部署")
        args = build_sdk_motion_args(legs, joints, parameters)
        duration = float(parameters["motion_seconds"])
        self.ensure_sdk_controller(remote_dir)
        with self._lock:
            channel = self._sdk_daemon_channel
            if channel is None or channel.exit_status_ready():
                raise RobotError("常驻控制器连接已断开")
            self._sdk_command_seq += 1
            seq = self._sdk_command_seq
            self._running = True
            self._run_exit_code = None
            self._exclusive_control = False
        self._stop_requested.clear()
        payload = json.dumps({"action": "run", "seq": seq, "argv": args}, separators=(",", ":")) + "\n"
        try:
            channel.sendall(payload.encode("utf-8"))
        except Exception as exc:
            with self._lock:
                self._running = False
                self._run_exit_code = -1
            self._stop_requested.set()
            raise RobotError("动作参数发送失败，控制器连接已中断") from exc
        self._append_log(
            f"[运行] SDK 测试已启动：腿 {','.join(map(str, legs))}；"
            f"关节 {','.join(map(str, joints))}；{duration:g} 秒后自动停止"
        )

    def _start_factory_motion_original_disabled(
        self,
        remote_dir: str,
        legs: list[int] | tuple[int, ...],
        joints: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
        sudo_password: str,
    ) -> None:
        """Archived original-binary whole-leg route; intentionally has no caller."""
        remote_dir = _remote_dir(remote_dir)
        if self.running:
            raise RobotError("测试已经在运行")
        if self._deployed_dir != remote_dir:
            raise RobotError("原厂安全控制器尚未部署")
        values = build_factory_motion_settings(legs, joints, parameters)
        selected_joints = tuple(sorted(set(int(value) for value in joints)))
        if selected_joints != (1,):
            raise RobotError(
                "当前接入的是原厂单腿轨迹，UI 暂挂在 J1 入口；"
                "实测为腿内 J2/J3 联动，并非独立 J1。"
                "须完成数据包映射后再开放 J2/J3/J4 独立选择"
            )
        try:
            seconds = float(parameters.get("motion_seconds", 8.0))
        except (TypeError, ValueError):
            seconds = 8.0
        if not math.isfinite(seconds):
            seconds = 8.0
        seconds = max(1.0, min(15.0, seconds))
        sniff_timeout = int(math.ceil(seconds)) + 6
        safe_frequency = 0.20
        remote_binary = f"{remote_dir}/swing_leg_run"
        remote_ini = f"{remote_dir}/swing_leg_run.ini"
        remote_sniffer = f"{remote_dir}/cd1_feedback_sniffer"
        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        safe_ini = (
            "# S10-26 high-output mapping profile generated by SwingLegConsole\n"
            "kp=200.0\n"
            "kd=10.0\n"
            "kp1=0.0\n"
            "kd1=0.0\n"
            f"swing_freq={safe_frequency:g}\n"
            "hipx_pos_list=0.173,0.323,0.173,0.023,0.173\n"
            f"enable_legs_mask=0x{int(values['legs_mask']):X}\n"
        )

        root_script = (
            f"cd -- {shlex.quote(remote_dir)}; "
            "factory_pid=''; sniff_pid=''; "
            "cleanup() { "
            "if test -n \"$factory_pid\"; then "
            "kill -INT \"$factory_pid\" 2>/dev/null || true; sleep 0.2; "
            "kill -TERM \"$factory_pid\" 2>/dev/null || true; "
            "wait \"$factory_pid\" 2>/dev/null || true; fi; "
            "if test -n \"$sniff_pid\"; then "
            "kill -INT \"$sniff_pid\" 2>/dev/null || true; "
            "wait \"$sniff_pid\" 2>/dev/null || true; fi; "
            "systemctl start robot_server.service motion_master.service "
            ">/dev/null 2>&1 || true; "
            "i=0; while test -z \"$(pgrep -x motion_master 2>/dev/null)\" "
            "&& test $i -lt 30; do sleep 1; i=$((i+1)); done; "
            "if test \"$(systemctl is-active motion_master.service)\" = active "
            "&& test \"$(systemctl is-active robot_server.service)\" = active "
            "&& test -n \"$(pgrep -x motion_master 2>/dev/null)\"; then "
            "echo SAFE_ORIGINAL_CONTROL_RESTORED motion_master=active "
            "robot_server=active; else "
            "echo SAFE_ORIGINAL_FAILED stage=service_restore; fi; "
            "}; trap cleanup EXIT INT TERM; "
            "test \"$(systemctl is-active motion_master.service)\" = active "
            "|| { echo SAFE_ORIGINAL_FAILED stage=motion_master_preflight; exit 21; }; "
            "test \"$(systemctl is-active robot_server.service)\" = active "
            "|| { echo SAFE_ORIGINAL_FAILED stage=robot_server_preflight; exit 22; }; "
            "ip -brief link show eth1 | grep -q LOWER_UP "
            "|| { echo SAFE_ORIGINAL_FAILED stage=eth1; exit 23; }; "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" "
            "|| { echo SAFE_ORIGINAL_FAILED stage=stale_factory; exit 24; }; "
            f"printf %s {shlex.quote(safe_ini)} > {shlex.quote(remote_ini)}; "
            "rm -f .factory_output.log .factory_feedback.log; "
            f"timeout --signal=INT --kill-after=3s {sniff_timeout}s "
            f"{shlex.quote(remote_sniffer)} --sniff {sniff_timeout - 1} "
            ">.factory_feedback.log 2>&1 & sniff_pid=$!; "
            "sleep 0.5; "
            f"stdbuf -oL -eL {shlex.quote(remote_binary)} "
            ">.factory_output.log 2>&1 & factory_pid=$!; "
            "deadline=$(( $(date +%s) + 9 )); "
            "while ! grep -q '测试开始' .factory_output.log 2>/dev/null "
            "&& kill -0 \"$factory_pid\" 2>/dev/null "
            "&& test $(date +%s) -lt $deadline; do sleep 0.02; done; "
            "grep -q '测试开始' .factory_output.log 2>/dev/null "
            "|| { echo SAFE_ORIGINAL_FAILED stage=motion_marker; "
            "cat .factory_output.log; exit 31; }; "
            "echo SAFE_ORIGINAL_MARKER_REACHED; "
            "systemctl stop motion_master.service "
            "|| { echo SAFE_ORIGINAL_FAILED stage=exclusive_stop; exit 32; }; "
            "test \"$(systemctl is-active motion_master.service)\" != active "
            "|| { echo SAFE_ORIGINAL_FAILED stage=exclusive_state; exit 33; }; "
            "test \"$(systemctl is-active robot_server.service)\" = active "
            "|| { echo SAFE_ORIGINAL_FAILED stage=robot_server_during_motion; exit 34; }; "
            "echo SAFE_ORIGINAL_EXCLUSIVE motion_master=inactive robot_server=active; "
            f"echo SAFE_ORIGINAL_MOTION_BEGIN seconds={seconds:.3f} "
            f"legs_mask=0x{int(values['legs_mask']):X} joint=1 "
            f"frequency={safe_frequency:g} position_min=0.023 position_max=0.323 "
            "kp=200 kd=10; "
            f"sleep {seconds:.3f}; "
            "echo SAFE_ORIGINAL_MOTION_END; "
            "kill -INT \"$factory_pid\" 2>/dev/null || true; "
            "i=0; while kill -0 \"$factory_pid\" 2>/dev/null "
            "&& test $i -lt 30; do sleep 0.1; i=$((i+1)); done; "
            "kill -TERM \"$factory_pid\" 2>/dev/null || true; "
            "wait \"$factory_pid\" 2>/dev/null; factory_rc=$?; factory_pid=''; "
            "kill -INT \"$sniff_pid\" 2>/dev/null || true; "
            "wait \"$sniff_pid\" 2>/dev/null; sniff_rc=$?; sniff_pid=''; "
            "echo SAFE_ORIGINAL_FACTORY_EXIT=$factory_rc "
            "SAFE_ORIGINAL_SNIFFER_EXIT=$sniff_rc; "
            "echo SAFE_ORIGINAL_FACTORY_LOG_BEGIN; cat .factory_output.log; "
            "echo SAFE_ORIGINAL_FACTORY_LOG_END; "
            "echo SAFE_ORIGINAL_FEEDBACK_LOG_BEGIN; cat .factory_feedback.log; "
            "echo SAFE_ORIGINAL_FEEDBACK_LOG_END; "
            "exit 0"
        )
        command = "sh -lc " + shlex.quote(
            f"exec {sudo_runner} sh -c {shlex.quote(root_script)}"
        )
        channel = self._transport().open_session(timeout=15)
        channel.exec_command(command)
        if sudo_password:
            channel.sendall((sudo_password + "\n").encode("utf-8"))
        channel.shutdown_write()
        with self._lock:
            self._run_channel = channel
            self._running = True
            self._run_exit_code = None
            self._exclusive_control = False
        self._stop_requested.clear()
        self._append_log(
            f"[运行] 原厂低速单腿轨迹已启动：腿 {','.join(map(str, legs))}；"
            f"UI=J1入口但实机关节映射待确认；{seconds:g} 秒；"
            f"{safe_frequency:g} Hz；"
            "kp/kd=200/10；位置 0.023～0.323 rad（指令跨度 0.30 rad）；"
            "原程序输出和反馈抓包均保留"
        )
        threading.Thread(
            target=self._read_factory_output,
            args=(channel, {(int(leg), 1) for leg in legs}, True),
            daemon=True,
        ).start()

    def start_factory_motion(
        self,
        remote_dir: str,
        legs: list[int] | tuple[int, ...],
        joints: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
        sudo_password: str,
        *,
        _reference_runtime_owned: bool = False,
        _required_operation: str = FACTORY_SINGLE_RUN_OPERATION,
        _reference_trace: DebugTraceRecorder | None = None,
    ) -> None:
        """Run isolated J1, coupled J2/J3, and J4 profiles."""
        remote_dir = _remote_dir(remote_dir)
        with self._lock:
            low_level_running = self._running
            reference_running = self._reference_runtime_running
        if low_level_running or (reference_running and not _reference_runtime_owned):
            raise RobotError("测试已经在运行")
        if _reference_runtime_owned and not reference_running:
            raise RobotError("reference factory segment has no active supervisor")
        allowed_internal_operations = {
            FATIGUE_RUNTIME_OPERATION,
            LIMIT_EXPLORATION_OPERATION,
            WHEEL_LOW_SPEED_OPERATION,
        }
        if _reference_runtime_owned:
            if _required_operation not in allowed_internal_operations:
                raise RobotError("reference factory segment operation is invalid")
            if _reference_trace is None:
                raise RobotError("reference factory segment requires a debug trace")
        elif _required_operation != FACTORY_SINGLE_RUN_OPERATION:
            raise RobotError("non-reference factory call cannot request a fatigue operation")
        elif _reference_trace is not None:
            raise RobotError("non-reference factory call cannot attach a fatigue trace")
        elif any(str(key).startswith("_reference_") for key in parameters):
            raise RobotError(
                "reference-only motion parameters require the supervised adapter"
            )
        if self.connected:
            profile = self._require_fresh_compatibility_profile()
            if (
                not profile.motion_allowed
                or profile.selected_motion_route != FACTORY_ECAN_ROUTE
            ):
                reason = (
                    profile.block_reason
                    if profile.block_reason
                    else "CompatibilityProfile未选中厂家ECAN路线"
                )
                raise RobotError(
                    "底层厂家发送入口已由CompatibilityProfile闭锁，"
                    "任何页面均不得绕过："
                    + reason
                )
            required_operations = {_required_operation}
            if _reference_runtime_owned:
                required_operations.add(FATIGUE_RUNTIME_OPERATION)
            missing_operations = sorted(
                operation
                for operation in required_operations
                if not self._route_operation_verified(operation)
            )
            if missing_operations:
                raise RobotError(
                    "factory route lacks an explicit live-verification record for: "
                    + ",".join(missing_operations)
                    + "; remote motion remains locked"
                )
        if self._deployed_dir != remote_dir:
            raise RobotError("原厂隔离控制器尚未部署")
        selected_joints = tuple(sorted(set(int(value) for value in joints)))
        if 2 in selected_joints and 3 not in selected_joints:
            raise RobotError(
                "J2单轴映射正在修复；主程序当前只允许J2与J3成对运行，"
                "不能把尚未稳定复现的J2单轴路径当作已接入"
            )
        values = build_factory_motion_settings(legs, joints, parameters)
        seconds = float(values["seconds"])
        # Feedback readiness now fails closed inside the isolator after eight
        # seconds.  Keep only a bounded vendor-countdown/cleanup allowance;
        # the old 60/90-second waits amplified driver retry and journal load
        # when a sleeping robot supplied no joint frames.
        wheel_release_allowance = 0.0
        if int(values["wheel_position_servo_enabled"]):
            wheel_release_allowance = (
                float(values["wheel_speed"])
                / float(values["wheel_acceleration"])
                + float(values["wheel_stop_confirm_seconds"])
                + 5.0
            )
        command_timeout = int(
            math.ceil(seconds + wheel_release_allowance)
        ) + 25
        sniff_timeout = command_timeout + 2
        remote_binary = f"{remote_dir}/swing_leg_run"
        remote_isolator = f"{remote_dir}/libcd1_factory_joint_isolator.so"
        remote_sniffer = f"{remote_dir}/cd1_feedback_sniffer"
        artifact_checks = []
        for name, digest in CD1_EXISTING_FACTORY_HASHES.items():
            target = f"{remote_dir}/{name}"
            artifact_checks.append(
                f"test \"$(sha256sum {shlex.quote(target)} 2>/dev/null "
                f"| awk '{{print $1}}')\" = {shlex.quote(digest)}"
            )
        artifact_guard = " && ".join(artifact_checks)
        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        runtime_lock = "/run/lock/cd1-motion.lock"
        runtime_feedback = "/dev/shm/cd1_joint_feedback_v1"
        hold_reference = "/dev/shm/cd1_motion_master_command_v1"
        exclusive_ready = "/tmp/cd1_factory_isolator.ready"
        exclusive_go = "/tmp/cd1_factory_isolator.go"
        reference_run_id = secrets.token_hex(16)
        reference_cancel = (
            "/tmp/cd1_factory_reference."
            + reference_run_id
            + ".cancel"
        )
        reference_runner = reference_cancel.removesuffix(".cancel") + ".runner"
        command_snapshot = ""
        if int(values["hold_unselected_joints"]):
            snapshot_source, snapshot_digest = (
                self._reference_command_snapshot_source()
            )
            command_snapshot = (
                f"rm -f {shlex.quote(hold_reference)}; "
                "command -v python3 >/dev/null 2>&1 || "
                "{ echo MOTION_COMMAND_SNAPSHOT_FAILED reason=python3_missing; "
                "exit 46; }; "
                "echo MOTION_COMMAND_SNAPSHOT_SOURCE "
                f"sha256={snapshot_digest} bytes="
                f"{len(snapshot_source.encode('utf-8'))} send_count=0; "
                "python3 -u - --interface eth1 --seconds 2 "
                f"--output {shlex.quote(hold_reference)} "
                f"<<'{COMMAND_SNAPSHOT_HEREDOC}'\n"
                + snapshot_source
                + f"{COMMAND_SNAPSHOT_HEREDOC}\n"
                + f"test -s {shlex.quote(hold_reference)} || "
                "{ echo MOTION_COMMAND_SNAPSHOT_MISSING; exit 47; }; "
            )

        root_script = (
            f"set -eu; cd -- {shlex.quote(remote_dir)}; "
            # /run/lock is volatile, but is commonly sticky with
            # fs.protected_regular enabled.  Opening a user-owned lock as root
            # with O_CREAT (9<>) can be rejected even when the inode exists.
            # Create it only when absent, validate the existing inode, then
            # open it read-only before the exclusive flock.
            f"if test ! -e {shlex.quote(runtime_lock)}; then "
            f"install -m 0664 -o user -g user /dev/null "
            f"{shlex.quote(runtime_lock)}; fi; "
            f"test -f {shlex.quote(runtime_lock)} "
            f"&& test ! -L {shlex.quote(runtime_lock)} "
            f"&& test \"$(stat -c %u {shlex.quote(runtime_lock)})\" = "
            "\"$(id -u user)\" "
            f"&& test \"$(stat -c %g {shlex.quote(runtime_lock)})\" = "
            "\"$(id -g user)\" "
            f"&& test \"$(stat -c %a {shlex.quote(runtime_lock)})\" = 664 "
            f"&& test \"$(stat -c %h {shlex.quote(runtime_lock)})\" = 1 || "
            "{ echo MOTION_LOCK_INVALID; exit 21; }; "
            f"exec 9< {shlex.quote(runtime_lock)}; "
            "if ! flock -n 9; then "
            "echo MOTION_LOCK_REFUSED owner=another_test; exit 22; fi; "
            # Profile detection occurs before lock acquisition.  Recheck the
            # exact four immutable artifacts while holding the shared motion
            # lock so a concurrent stage/replace cannot win the small gap
            # between read-only detection and the first service handoff.
            f"if ! ( {artifact_guard} ); then "
            "echo EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED "
            "reason=hash_or_inode_changed persistent_write=0; exit 25; fi; "
            "test \"$(systemctl is-active motion_master.service)\" = active; "
            "test \"$(systemctl is-active robot_server.service)\" = active; "
            "ip -brief link show eth1 | grep -q LOWER_UP; "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
            "test -z \"$(pgrep -f '[c]d1_feedback_sniffer --sniff' "
            "2>/dev/null)\"; "
            "load1=$(cut -d' ' -f1 /proc/loadavg); cpus=$(nproc); "
            "cpu_idle=$(vmstat 1 2 | tail -1 | awk '{print $15}'); "
            "available=$(awk '/MemAvailable:/{print int($2/1024)}' "
            "/proc/meminfo); "
            "if ! awk -v idle=\"$cpu_idle\" "
            "'BEGIN { exit !(idle >= 25.0) }'; then "
            "echo RESOURCE_GUARD_REFUSED load1=$load1 cpus=$cpus "
            "cpu_idle=$cpu_idle; exit 23; fi; "
            "if test \"$available\" -lt 2048; then "
            "echo MEMORY_GUARD_REFUSED available_mb=$available; exit 24; fi; "
            "last_critical=$(journalctl -b -u motion_master.service "
            "-u robot_server.service --since '-5 min' --no-pager "
            "2>/dev/null | "
            "grep -Ea 'Critical errors detected|All critical errors resolved' "
            "| tail -1 || true); "
            "case \"$last_critical\" in "
            "*'Critical errors detected'*) "
            "echo HARDWARE_GUARD_REFUSED reason=critical_error; exit 27;; esac; "
            "remove_owned_reference_file() { "
            "ref_path=$1; "
            "if test ! -e \"$ref_path\"; then return 0; fi; "
            "test -f \"$ref_path\" && test ! -L \"$ref_path\" "
            "&& test \"$(stat -c %u \"$ref_path\")\" = 0 "
            "&& test \"$(stat -c %g \"$ref_path\")\" = 0 "
            "&& test \"$(stat -c %a \"$ref_path\")\" = 600 "
            "&& test \"$(stat -c %h \"$ref_path\")\" = 1 "
            "|| return 1; "
            "rm -f -- \"$ref_path\"; "
            "}; "
            "cleanup() { "
            "rc=$?; "
            "trap - EXIT INT TERM HUP; "
            "cleanup_rc=0; "
            "if test -n \"${cancel_watch_pid:-}\"; then "
            "kill -TERM \"$cancel_watch_pid\" 2>/dev/null || true; "
            "wait \"$cancel_watch_pid\" 2>/dev/null || true; fi; "
            "if test -n \"${factory_pid:-}\" "
            "&& kill -0 \"$factory_pid\" 2>/dev/null; then "
            "echo OWNED_FACTORY_CLEANUP action=interrupt_runner; "
            "kill -INT \"$factory_pid\" 2>/dev/null || true; "
            "i=0; while kill -0 \"$factory_pid\" 2>/dev/null "
            "&& test \"$i\" -lt 30; do sleep 0.1; i=$((i+1)); done; "
            "if kill -0 \"$factory_pid\" 2>/dev/null; then "
            "kill -TERM \"$factory_pid\" 2>/dev/null || true; fi; "
            "wait \"$factory_pid\" 2>/dev/null || true; fi; "
            "if test -n \"${gate_pid:-}\" "
            "&& kill -0 \"$gate_pid\" 2>/dev/null; then "
            "kill -TERM \"$gate_pid\" 2>/dev/null || true; "
            "wait \"$gate_pid\" 2>/dev/null || true; fi; "
            # The raw sniffer is the temporary single owner of ECAN feedback
            # during the handoff.  It must be gone before motion_master is
            # restarted; restoring the service first creates a short dual-
            # receiver window and has already been associated with feedback
            # loss on 029 hardware.
            "if test -n \"${sniff_pid:-}\"; then "
            "kill -INT \"$sniff_pid\" 2>/dev/null || true; "
            "wait \"$sniff_pid\" 2>/dev/null || true; "
            "if kill -0 \"$sniff_pid\" 2>/dev/null; then "
            "echo NO_DEPLOY_SNIFFER_REMAINS pid=$sniff_pid; cleanup_rc=46; fi; fi; "
            f"rm -f {shlex.quote(runtime_feedback)} "
            f"{shlex.quote(hold_reference)} "
            f"{shlex.quote(exclusive_ready)} {shlex.quote(exclusive_go)} "
            "|| cleanup_rc=47; "
            "if test \"$(systemctl is-active motion_master.service "
            "2>/dev/null || true)\" != active; then "
            "if systemctl start motion_master.service 2>/dev/null "
            "&& test \"$(systemctl is-active motion_master.service "
            "2>/dev/null || true)\" = active; then "
            "echo EXCLUSIVE_CONTROL_RESTORED motion_master=started; "
            "else echo EXCLUSIVE_CONTROL_RESTORE_FAILED "
            "motion_master=inactive; cleanup_rc=45; fi; fi; "
            "if test \"$(systemctl is-active motion_master.service "
            "2>/dev/null || true)\" = active "
            "&& test \"$(systemctl is-active robot_server.service "
            "2>/dev/null || true)\" = active "
            "&& test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" "
            f"&& test ! -e {shlex.quote(runtime_feedback)} "
            f"&& test ! -e {shlex.quote(hold_reference)} "
            f"&& test ! -e {shlex.quote(exclusive_ready)} "
            f"&& test ! -e {shlex.quote(exclusive_go)} "
            "&& test \"$cleanup_rc\" -eq 0; then "
            f"remove_owned_reference_file {shlex.quote(reference_runner)} "
            "|| cleanup_rc=49; "
            f"remove_owned_reference_file {shlex.quote(reference_cancel)} "
            "|| cleanup_rc=49; "
            f"if test ! -e {shlex.quote(reference_runner)} "
            f"&& test ! -e {shlex.quote(reference_cancel)} "
            "&& test \"$cleanup_rc\" -eq 0; then "
            "echo NO_DEPLOY_RUNTIME_CLEAN rc=$rc cleanup_rc=0 persistent_write=0; "
            "else echo NO_DEPLOY_RUNTIME_DIRTY rc=$rc cleanup_rc=$cleanup_rc; "
            "test \"$cleanup_rc\" -ne 0 || cleanup_rc=48; fi; "
            "else "
            f"remove_owned_reference_file {shlex.quote(reference_runner)} "
            "|| cleanup_rc=49; "
            "echo NO_DEPLOY_RUNTIME_DIRTY rc=$rc cleanup_rc=$cleanup_rc; "
            "test \"$cleanup_rc\" -ne 0 || cleanup_rc=48; fi; "
            "final_rc=$rc; if test \"$final_rc\" -eq 0 "
            "&& test \"$cleanup_rc\" -ne 0; then final_rc=$cleanup_rc; fi; "
            "exit \"$final_rc\"; "
            "}; "
            "trap cleanup EXIT INT TERM HUP; "
            f"test ! -e {shlex.quote(reference_cancel)} || "
            "{ echo REFERENCE_CANCELLED stage=preexisting_token; exit 130; }; "
            "echo MOTION_LOCK_ACQUIRED owner=this_factory_segment; "
            f"test ! -e {shlex.quote(reference_runner)} || "
            "{ echo REFERENCE_RUNNER_REFUSED reason=preexisting; exit 50; }; "
            f"( umask 077; set -C; : > {shlex.quote(reference_runner)} ) || "
            "{ echo REFERENCE_RUNNER_REFUSED reason=create; exit 50; }; "
            f"test -f {shlex.quote(reference_runner)} "
            f"&& test ! -L {shlex.quote(reference_runner)} "
            f"&& test \"$(stat -c %u {shlex.quote(reference_runner)})\" = 0 "
            f"&& test \"$(stat -c %g {shlex.quote(reference_runner)})\" = 0 "
            f"&& test \"$(stat -c %a {shlex.quote(reference_runner)})\" = 600 "
            f"&& test \"$(stat -c %h {shlex.quote(reference_runner)})\" = 1 || "
            "{ echo REFERENCE_RUNNER_REFUSED reason=metadata; exit 50; }; "
            f"rm -f {shlex.quote(runtime_feedback)} "
            f"{shlex.quote(exclusive_ready)} {shlex.quote(exclusive_go)}; "
            f"timeout --signal=INT --kill-after=3s {sniff_timeout}s "
            f"{shlex.quote(remote_sniffer)} --sniff {sniff_timeout - 1} "
            "& sniff_pid=$!; "
            "sleep 0.5; "
            "feedback_deadline=$(( $(date +%s) + 5 )); "
            f"while test ! -e {shlex.quote(runtime_feedback)} "
            "&& kill -0 \"$sniff_pid\" 2>/dev/null "
            "&& test \"$(date +%s)\" -lt \"$feedback_deadline\"; do "
            "sleep 0.05; done; "
            f"test -f {shlex.quote(runtime_feedback)} "
            f"&& test ! -L {shlex.quote(runtime_feedback)} "
            f"&& test \"$(stat -c %u {shlex.quote(runtime_feedback)})\" = 0 "
            f"&& test \"$(stat -c %g {shlex.quote(runtime_feedback)})\" = 0 "
            f"&& test \"$(stat -c %a {shlex.quote(runtime_feedback)})\" = 600 "
            f"&& test \"$(stat -c %h {shlex.quote(runtime_feedback)})\" = 1 "
            f"&& test \"$(stat -c %s {shlex.quote(runtime_feedback)})\" = "
            f"{SHARED_FEEDBACK_FRAME_BYTES} "
            "&& kill -0 \"$sniff_pid\" 2>/dev/null || "
            "{ echo SHARED_FEEDBACK_REFUSED stage=metadata; exit 53; }; "
            "echo SHARED_FEEDBACK_METADATA_OK owner=root mode=600 "
            f"bytes={SHARED_FEEDBACK_FRAME_BYTES}; "
            "( gate_deadline=$(( $(date +%s) + 15 )); "
            f"while test ! -e {shlex.quote(exclusive_ready)} "
            "&& test \"$(date +%s)\" -lt \"$gate_deadline\"; do "
            "sleep 0.02; done; "
            f"test -e {shlex.quote(exclusive_ready)} || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
            "stage=ready_timeout; exit 41; }; "
            f"test -f {shlex.quote(exclusive_ready)} "
            f"&& test ! -L {shlex.quote(exclusive_ready)} "
            f"&& test \"$(stat -c %u {shlex.quote(exclusive_ready)})\" = 0 "
            f"&& test \"$(stat -c %g {shlex.quote(exclusive_ready)})\" = 0 "
            f"&& test \"$(stat -c %a {shlex.quote(exclusive_ready)})\" = 600 "
            f"&& test \"$(stat -c %h {shlex.quote(exclusive_ready)})\" = 1 || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
            "stage=ready_metadata; exit 42; }; "
            f"test ! -e {shlex.quote(reference_cancel)} || "
            "{ echo REFERENCE_CANCELLED stage=exclusive_gate; exit 130; }; "
            f"{command_snapshot}"
            f"test ! -e {shlex.quote(reference_cancel)} || "
            "{ echo REFERENCE_CANCELLED stage=command_snapshot; exit 130; }; "
            "systemctl stop motion_master.service; "
            "test \"$(systemctl is-active motion_master.service "
            "2>/dev/null || true)\" != active || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
            "stage=motion_master_stop; exit 43; }; "
            "test \"$(systemctl is-active robot_server.service)\" = active || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
            "stage=robot_server; exit 44; }; "
            f"( umask 077; set -C; : > {shlex.quote(exclusive_go)} ) || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
            "stage=go_create; exit 51; }; "
            f"test -f {shlex.quote(exclusive_go)} "
            f"&& test ! -L {shlex.quote(exclusive_go)} "
            f"&& test \"$(stat -c %u {shlex.quote(exclusive_go)})\" = 0 "
            f"&& test \"$(stat -c %g {shlex.quote(exclusive_go)})\" = 0 "
            f"&& test \"$(stat -c %a {shlex.quote(exclusive_go)})\" = 600 "
            f"&& test \"$(stat -c %h {shlex.quote(exclusive_go)})\" = 1 || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
            "stage=go_metadata; exit 52; }; "
            "echo EXCLUSIVE_CONTROL_READY motion_master=stopped "
            "robot_server=active "
            ") & gate_pid=$!; "
            f"test ! -e {shlex.quote(reference_cancel)} || "
            "{ echo REFERENCE_CANCELLED stage=factory_start; exit 130; }; "
            # Repeat the immutable-artifact proof immediately before exec.
            # The first check protects all handoff preparation; this second
            # check closes the remaining resource/snapshot setup window if an
            # older external staging tool does not honor the shared lock.
            f"if ! ( {artifact_guard} ); then "
            "echo EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED "
            "reason=hash_or_inode_changed stage=pre_exec "
            "persistent_write=0; exit 25; fi; "
            "set +e; "
            f"timeout --signal=INT --kill-after=4s {command_timeout}s "
            "env "
            f"CD1_REFERENCE_RUN_ID={reference_run_id} "
            f"LD_PRELOAD={shlex.quote(remote_isolator)} "
            "CD1_REQUIRE_EXCLUSIVE_GATE=1 "
            "CD1_REPLAY_HANDSHAKE_AFTER_GATE=1 "
            "CD1_RAW_FEEDBACK_FALLBACK="
            f"{0 if int(values['reference_runtime']) else 1} "
            "CD1_FEEDBACK_READY_TIMEOUT=8 "
            f"CD1_REFERENCE_RUNTIME={int(values['reference_runtime'])} "
            f"CD1_FIXTURE_MODE={int(values['fixture_mode'])} "
            f"CD1_FIXTURE_ACKNOWLEDGED={int(values['fixture_acknowledged'])} "
            f"CD1_LEGS_MASK={int(values['legs_mask'])} "
            f"CD1_JOINTS_MASK={int(values['joints_mask'])} "
            f"CD1_TARGET_JOINT={int(values['target_joint'])} "
            f"CD1_HOLD_SELECTED_LEG_COMPANIONS={int(values['hold_selected_leg_companions'])} "
            f"CD1_HOLD_UNSELECTED_JOINTS={int(values['hold_unselected_joints'])} "
            f"CD1_PRESERVE_UNSELECTED_CONTROL_CODES={int(values['preserve_unselected_control_codes'])} "
            f"CD1_OBSERVE_ONLY={int(values['observe_only'])} "
            f"CD1_TREAT_CONTROL60_AS_ACTIVE={int(values['treat_control60_as_active'])} "
            f"CD1_BYPASS_VENDOR_GAIN_GATE={int(values['bypass_vendor_gain_gate'])} "
            f"CD1_USE_VENDOR_HOME_SEQUENCE={int(values['use_vendor_home_sequence'])} "
            f"CD1_VENDOR_HOME_REVERSE={int(values['vendor_home_reverse'])} "
            f"CD1_HOLD_COMPANION_JOINT={int(values['hold_companion_joint'])} "
            f"CD1_FACTORY_J23_REVERSE={int(values['factory_j23_reverse'])} "
            f"CD1_DRY_RUN={int(values['dry_run'])} "
            f"CD1_ACTIVE_COMMAND_BURST={int(values['active_command_burst'])} "
            f"CD1_TEST_SECONDS={seconds:.3f} "
            f"CD1_POSITION_AMPLITUDE={float(values['amplitude']):.3f} "
            f"CD1_POSITION_FREQUENCY={float(values['frequency']):.3f} "
            f"CD1_TRAJECTORY_BLEND_SECONDS={float(values['trajectory_blend_seconds']):.3f} "
            f"CD1_FACTORY_J23_RANGE_SCALE={float(values['factory_j23_range_scale']):.3f} "
            f"CD1_BODY_KP={int(values['joint1_kp'])} "
            f"CD1_BODY_KD={int(values['joint1_kd'])} "
            "CD1_BODY_TORQUE_FF=0 "
            f"CD1_J23_KP={int(values['joint23_kp'])} "
            f"CD1_J23_KD={int(values['joint23_kd'])} "
            f"CD1_WHEEL_SPEED={float(values['wheel_speed']):.3f} "
            f"CD1_WHEEL_KD={int(values['wheel_kd'])} "
            f"CD1_WHEEL_SYNC={int(values['wheel_sync_enabled'])} "
            f"CD1_WHEEL_KD_LEG1={int(values['wheel_kd_leg1'])} "
            f"CD1_WHEEL_KD_LEG2={int(values['wheel_kd_leg2'])} "
            f"CD1_WHEEL_KD_LEG3={int(values['wheel_kd_leg3'])} "
            f"CD1_WHEEL_KD_LEG4={int(values['wheel_kd_leg4'])} "
            f"CD1_WHEEL_KD_RAMP={int(values['wheel_kd_ramp_enabled'])} "
            f"CD1_WHEEL_KD_RAMP_START={int(values['wheel_kd_ramp_start'])} "
            f"CD1_WHEEL_KD_RAMP_END={int(values['wheel_kd_ramp_end'])} "
            f"CD1_WHEEL_SPEED_RAMP={int(values['wheel_speed_ramp_enabled'])} "
            f"CD1_WHEEL_SPEED_RAMP_START={float(values['wheel_speed_ramp_start']):.3f} "
            f"CD1_WHEEL_SPEED_RAMP_END={float(values['wheel_speed_ramp_end']):.3f} "
            f"CD1_WHEEL_PULSE={int(values['wheel_pulse_enabled'])} "
            f"CD1_WHEEL_PULSE_PERIOD={float(values['wheel_pulse_period']):.3f} "
            f"CD1_WHEEL_PULSE_DUTY={float(values['wheel_pulse_duty']):.3f} "
            f"CD1_WHEEL_POSITION_SERVO={int(values['wheel_position_servo_enabled'])} "
            f"CD1_WHEEL_POSITION_KP_LEG1={int(values['wheel_position_kp_leg1'])} "
            f"CD1_WHEEL_POSITION_KP_LEG2={int(values['wheel_position_kp_leg2'])} "
            f"CD1_WHEEL_POSITION_KP_LEG3={int(values['wheel_position_kp_leg3'])} "
            f"CD1_WHEEL_POSITION_KP_LEG4={int(values['wheel_position_kp_leg4'])} "
            f"CD1_WHEEL_POSITION_KD={int(values['wheel_position_kd'])} "
            f"CD1_WHEEL_POSITION_MAX_ERROR={float(values['wheel_position_max_error']):.4f} "
            f"CD1_WHEEL_POSITION_OVERSPEED={float(values['wheel_position_overspeed']):.3f} "
            f"CD1_WHEEL_POSITION_FEEDBACK_TIMEOUT={float(values['wheel_position_feedback_timeout']):.3f} "
            f"CD1_WHEEL_ACCELERATION={float(values['wheel_acceleration']):.3f} "
            f"CD1_WHEEL_RESISTANCE_TORQUE={float(values['wheel_resistance_torque']):.3f} "
            f"CD1_WHEEL_EMERGENCY_TORQUE={float(values['wheel_emergency_torque']):.3f} "
            f"CD1_WHEEL_STALL_SPEED={float(values['wheel_stall_speed']):.3f} "
            f"CD1_WHEEL_STOP_SPEED={float(values['wheel_stop_speed']):.3f} "
            f"CD1_WHEEL_STOP_CONFIRM_SECONDS={float(values['wheel_stop_confirm_seconds']):.3f} "
            f"CD1_WHEEL_CONTACT_FRAMES={int(values['wheel_contact_frames'])} "
            f"CD1_WHEEL_ALTERNATE={int(values['wheel_alternate'])} "
            f"CD1_LIMIT_BOUNCE={int(values['limit_bounce'])} "
            f"CD1_LIMIT_SPEED={float(values['limit_speed']):.3f} "
            f"CD1_LIMIT_ACCELERATION={float(values['limit_acceleration']):.3f} "
            f"CD1_J1_LIMIT_SPEED={float(values['joint1_limit_speed']):.3f} "
            f"CD1_J1_LIMIT_MAX_TRAVEL={float(values['joint1_limit_max_travel']):.3f} "
            f"CD1_J23_LIMIT_MAX_TRAVEL={float(values['joint23_limit_max_travel']):.3f} "
            f"CD1_LIMIT_STALL_VELOCITY={float(values['limit_stall_velocity']):.3f} "
            f"CD1_LIMIT_BACKOFF_SECONDS={float(values['limit_backoff_seconds']):.3f} "
            f"CD1_LIMIT_BACKOFF_DISTANCE={float(values['limit_backoff_distance']):.4f} "
            f"CD1_LIMIT_CONTACT_FRAMES={int(values['limit_contact_frames'])} "
            f"CD1_LIMIT_MAX_HITS={int(values['limit_max_hits'])} "
            f"CD1_LIMIT_TORQUE_CONFIRM_NM={float(values['limit_torque_confirm_nm']):.3f} "
            f"CD1_LIMIT_TORQUE_RISE_NM={float(values['limit_torque_rise_nm']):.3f} "
            f"CD1_LIMIT_TRACKING_ERROR={float(values['limit_tracking_error']):.4f} "
            f"CD1_LIMIT_ARM_DELAY={float(values['limit_arm_delay']):.3f} "
            f"CD1_LIMIT_APPROACH_SECONDS={float(values['limit_approach_seconds']):.3f} "
            f"CD1_LIMIT_RETURN_SECONDS={float(values['limit_return_seconds']):.3f} "
            f"CD1_START_REVERSE={int(values['start_reverse'])} "
            f"CD1_J1_ONE_SIDED={int(values['j1_one_sided'])} "
            f"CD1_POSITION_CENTER_SHIFT={float(values['position_center_shift']):.3f} "
            f"CD1_USE_FEEDBACK_CENTER={int(values['use_feedback_center'])} "
            f"CD1_USE_FACTORY_TRAJECTORY={int(values['use_factory_trajectory'])} "
            f"CD1_USE_FACTORY_J23={int(values['use_factory_j23'])} "
            f"CD1_J23_RETURN_ON_STALL={int(values['j23_return_on_stall'])} "
            f"CD1_TORQUE_GUARD={int(values['torque_guard'])} "
            f"CD1_TORQUE_GUARD_ARM_SECONDS={float(values['torque_guard_arm_seconds']):.3f} "
            f"CD1_TORQUE_GUARD_SOFT_NM={float(values['torque_guard_soft_nm']):.3f} "
            f"CD1_TORQUE_GUARD_HARD_NM={float(values['torque_guard_hard_nm']):.3f} "
            f"CD1_TORQUE_GUARD_SOFT_SAMPLES={int(values['torque_guard_soft_samples'])} "
            f"CD1_TORQUE_GUARD_RELEASE_NM={float(values['torque_guard_release_nm']):.3f} "
            f"CD1_TORQUE_GUARD_BACKOFF_SPEED={float(values['torque_guard_backoff_speed']):.3f} "
            f"CD1_TORQUE_GUARD_BACKOFF_DISTANCE={float(values['torque_guard_backoff_distance']):.3f} "
            f"CD1_TORQUE_GUARD_BACKOFF_TIMEOUT={float(values['torque_guard_backoff_timeout']):.3f} "
            f"CD1_TORQUE_GUARD_FEEDBACK_TIMEOUT={float(values['torque_guard_feedback_timeout']):.3f} "
            f"CD1_UNSELECTED_HOLD_MAX_EXCURSION={float(values['unselected_hold_max_excursion']):.3f} "
            f"CD1_UNSELECTED_HOLD_BODY_SOFT_NM={float(values['unselected_hold_body_soft_nm']):.3f} "
            f"CD1_UNSELECTED_HOLD_BODY_HARD_NM={float(values['unselected_hold_body_hard_nm']):.3f} "
            f"CD1_UNSELECTED_HOLD_WHEEL_SOFT_NM={float(values['unselected_hold_wheel_soft_nm']):.3f} "
            f"CD1_UNSELECTED_HOLD_WHEEL_HARD_NM={float(values['unselected_hold_wheel_hard_nm']):.3f} "
            f"CD1_UNSELECTED_HOLD_WHEEL_OVERSPEED={float(values['unselected_hold_wheel_overspeed']):.3f} "
            f"CD1_CALIBRATED_SAFE_RANGES={int(values['calibrated_safe_ranges'])} "
            f"CD1_J1_SAFE_ACTUAL_MIN={float(values['j1_safe_actual_min']):.6f} "
            f"CD1_J1_SAFE_ACTUAL_MAX={float(values['j1_safe_actual_max']):.6f} "
            f"CD1_J1_SAFE_COMMAND_MIN={float(values['j1_safe_command_min']):.6f} "
            f"CD1_J1_SAFE_COMMAND_MAX={float(values['j1_safe_command_max']):.6f} "
            f"CD1_J2_SAFE_ACTUAL_MIN={float(values['j2_safe_actual_min']):.6f} "
            f"CD1_J2_SAFE_ACTUAL_MAX={float(values['j2_safe_actual_max']):.6f} "
            f"CD1_J2_SAFE_COMMAND_MIN={float(values['j2_safe_command_min']):.6f} "
            f"CD1_J2_SAFE_COMMAND_MAX={float(values['j2_safe_command_max']):.6f} "
            f"CD1_J3_SAFE_ACTUAL_MIN={float(values['j3_safe_actual_min']):.6f} "
            f"CD1_J3_SAFE_ACTUAL_MAX={float(values['j3_safe_actual_max']):.6f} "
            f"CD1_J3_SAFE_COMMAND_MIN={float(values['j3_safe_command_min']):.6f} "
            f"CD1_J3_SAFE_COMMAND_MAX={float(values['j3_safe_command_max']):.6f} "
            f"{shlex.quote(remote_binary)} "
            "& factory_pid=$!; "
            f"if ! printf '%s\\n' \"$factory_pid\" > {shlex.quote(reference_runner)}; then "
            "echo REFERENCE_RUNNER_REFUSED reason=pid_write; "
            "if kill -0 \"$gate_pid\" 2>/dev/null; then "
            "kill -TERM \"$gate_pid\" 2>/dev/null || true; "
            "wait \"$gate_pid\" 2>/dev/null || true; fi; gate_pid=''; "
            "kill -INT \"$factory_pid\" 2>/dev/null || true; "
            "i=0; while kill -0 \"$factory_pid\" 2>/dev/null "
            "&& test \"$i\" -lt 30; do sleep 0.1; i=$((i+1)); done; "
            "if kill -0 \"$factory_pid\" 2>/dev/null; then "
            "kill -TERM \"$factory_pid\" 2>/dev/null || true; fi; "
            "wait \"$factory_pid\" 2>/dev/null || true; "
            "factory_pid=''; factory_rc=50; "
            "else "
            "echo REFERENCE_RUNNER_READY pid=$factory_pid "
            f"run_id={reference_run_id}; "
            "( while kill -0 \"$factory_pid\" 2>/dev/null "
            f"&& test ! -e {shlex.quote(reference_cancel)}; do "
            "sleep 0.05; done; "
            f"if test -e {shlex.quote(reference_cancel)} "
            "&& kill -0 \"$factory_pid\" 2>/dev/null; then "
            "echo REFERENCE_CANCEL_ACK stage=factory_runtime "
            "action=interrupt_owned_runner; "
            "kill -INT \"$factory_pid\" 2>/dev/null || true; fi ) "
            "& cancel_watch_pid=$!; "
            "wait \"$factory_pid\"; factory_rc=$?; "
            "kill -TERM \"$cancel_watch_pid\" 2>/dev/null || true; "
            "wait \"$cancel_watch_pid\" 2>/dev/null || true; fi; "
            "set -e; "
            "gate_rc=0; if test -n \"$gate_pid\"; then "
            "wait \"$gate_pid\" || gate_rc=$?; fi; "
            "echo EXCLUSIVE_GATE_SUPERVISOR_EXIT=$gate_rc; "
            "echo FACTORY_EXIT=$factory_rc; "
            "test \"$gate_rc\" -eq 0 || exit \"$gate_rc\"; "
            "exit \"$factory_rc\""
        )
        command = "sh -lc " + shlex.quote(
            f"exec {sudo_runner} sh -c {shlex.quote(root_script)}"
        )
        channel = self._transport().open_session(timeout=15)
        self._factory_motion_lock_acquired.clear()
        self._factory_runner_identity_observed.clear()
        # Claim the channel and its unguessable cancellation identity before
        # the first byte can start a remote shell.  Any exec/send/shutdown
        # exception is therefore still recoverable through the exact owned
        # token and can never fall through to broad process-name cleanup.
        with self._lock:
            self._run_channel = channel
            self._running = True
            self._factory_reference_cancel_path = reference_cancel
            self._run_exit_code = None
            self._exclusive_control = True
            self._factory_run_result = None
            self._factory_run_done.clear()
        self._stop_requested.clear()
        channel.exec_command(command)
        if sudo_password:
            channel.sendall((sudo_password + "\n").encode("utf-8"))
        channel.shutdown_write()
        self._append_log(
            f"[运行] 保护隔离路径：腿 {','.join(map(str, legs))}；"
            f"关节 {','.join(map(str, joints))}；{seconds:g} 秒；"
            f"腿部速度={float(values['frequency']):g}Hz；"
            f"J1=反馈起点/{int(values['joint1_kp'])}/"
            f"{int(values['joint1_kd'])}/单侧0.25rad；"
            f"J2/J3=厂家成对轨迹/{int(values['joint23_kp'])}/"
            f"{int(values['joint23_kd'])}/行程比例"
            f"{float(values['factory_j23_range_scale']):g}；"
            + (
                "J3单轴时J2主动保持；"
                if int(values["hold_selected_leg_companions"])
                else ""
            )
            + f"扭矩保护={float(values['torque_guard_soft_nm']):g}/"
            f"{float(values['torque_guard_hard_nm']):g}N·m并立即反向卸载；"
            + (
                "J4=反馈限速位置斜坡"
                if int(values["wheel_position_servo_enabled"])
                else "J4=旧control60诊断"
            )
            + f"/共同目标{float(values['wheel_speed']):g}rad/s"
            + (
                f"/逐轮位置P={int(values['wheel_position_kp_leg1'])},"
                f"{int(values['wheel_position_kp_leg2'])},"
                f"{int(values['wheel_position_kp_leg3'])},"
                f"{int(values['wheel_position_kp_leg4'])}"
                if int(values["wheel_position_servo_enabled"])
                else (
                    f"/逐轮Kd={int(values['wheel_kd_leg1'])},"
                    f"{int(values['wheel_kd_leg2'])},"
                    f"{int(values['wheel_kd_leg3'])},"
                    f"{int(values['wheel_kd_leg4'])}"
                    if int(values["wheel_sync_enabled"])
                    else f"/Kd={int(values['wheel_kd'])}"
                )
            )
        )
        reader = threading.Thread(
            target=self._read_factory_output,
            args=(
                channel,
                {
                    (
                        int(leg),
                        int(parameters.get("_reference_primary_joint", joint)),
                    )
                    for leg in legs
                    for joint in joints
                },
                True,
            ),
            kwargs={"trace": _reference_trace},
            daemon=True,
        )
        try:
            reader.start()
        except Exception:
            # The remote route has already been launched.  Preserve its unique
            # cancellation identity and local ownership state so the
            # supervisor can stop that exact runner; clearing the state here
            # would strand a possibly active segment until its long timeout.
            channel.close()
            with self._lock:
                self._run_exit_code = -1
                self._factory_run_result = FactoryRunResult(
                    -1,
                    (),
                    False,
                    False,
                    False,
                    False,
                    "reader_thread_start_failed",
                )
                self._factory_run_done.set()
            raise

    def start_reference_factory_segment(
        self,
        contract: ReferenceSegmentContract,
        parameters: dict[str, Any],
        *,
        remote_dir: str,
        sudo_password: str,
        trace: DebugTraceRecorder,
    ) -> None:
        """Translate one audited PC contract into the existing no-deploy route."""
        target = contract.target
        environment = contract.environment_dict()
        if target.kind not in {"body_limit_cycle", "wheel_low_speed_cycle"}:
            raise RobotError(f"unsupported reference target kind={target.kind}")
        if environment.get("CD1_REFERENCE_RUNTIME") != "1":
            raise RobotError("reference contract is missing its runtime marker")
        try:
            fixture_mode = int(environment["CD1_FIXTURE_MODE"])
            fixture_acknowledged = int(
                environment["CD1_FIXTURE_ACKNOWLEDGED"]
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise RobotError("reference contract fixture fields are invalid") from exc
        if fixture_mode not in (1, 2, 3) or fixture_acknowledged != 1:
            raise RobotError("reference contract fixture is not acknowledged")
        # Defense in depth for direct/internal callers: every executable value
        # comes from the immutable ReferenceSegmentContract below.  Raw
        # operator dictionaries are diagnostic input only and cannot override
        # gains, masks, torque limits, feedback gates, or fixture policy.
        values: dict[str, Any] = {}
        values.update(
            {
                "cycle_count": contract.requested_cycles,
                "motion_seconds": contract.maximum_seconds,
                "_reference_segment_seconds": contract.maximum_seconds,
                "_reference_primary_joint": target.primary_joint,
                "_reference_hold_coupled_companion": (
                    target.hold_coupled_companion
                ),
                "_reference_runtime": True,
                "_reference_fixture_mode": fixture_mode,
                "_reference_fixture_acknowledged": True,
                "unselected_hold_max_excursion": float(
                    environment["CD1_UNSELECTED_HOLD_MAX_EXCURSION"]
                ),
                "unselected_hold_body_soft_nm": float(
                    environment["CD1_UNSELECTED_HOLD_BODY_SOFT_NM"]
                ),
                "unselected_hold_body_hard_nm": float(
                    environment["CD1_UNSELECTED_HOLD_BODY_HARD_NM"]
                ),
                "unselected_hold_wheel_soft_nm": float(
                    environment["CD1_UNSELECTED_HOLD_WHEEL_SOFT_NM"]
                ),
                "unselected_hold_wheel_hard_nm": float(
                    environment["CD1_UNSELECTED_HOLD_WHEEL_HARD_NM"]
                ),
                "unselected_hold_wheel_overspeed": float(
                    environment["CD1_UNSELECTED_HOLD_WHEEL_OVERSPEED"]
                ),
            }
        )
        if target.kind == "body_limit_cycle":
            values.update(
                {
                    "_reference_limit_bounce": True,
                    "limit_speed": float(environment["CD1_LIMIT_SPEED"]),
                    "limit_acceleration": float(
                        environment["CD1_LIMIT_ACCELERATION"]
                    ),
                    "limit_max_travel": float(
                        environment[
                            "CD1_J1_LIMIT_MAX_TRAVEL"
                            if target.primary_joint == 1
                            else "CD1_J23_LIMIT_MAX_TRAVEL"
                        ]
                    ),
                    "position_margin": float(
                        environment["CD1_LIMIT_BACKOFF_DISTANCE"]
                    ),
                    "_reference_limit_backoff_seconds": float(
                        environment["CD1_LIMIT_BACKOFF_SECONDS"]
                    ),
                    "_reference_limit_approach_seconds": float(
                        environment["CD1_LIMIT_APPROACH_SECONDS"]
                    ),
                    "_reference_limit_return_seconds": float(
                        environment["CD1_LIMIT_RETURN_SECONDS"]
                    ),
                    "stall_velocity": float(
                        environment["CD1_LIMIT_STALL_VELOCITY"]
                    ),
                    "torque_limit": float(
                        environment["CD1_LIMIT_TORQUE_CONFIRM_NM"]
                    ),
                    "torque_rise_nm": float(
                        environment["CD1_LIMIT_TORQUE_RISE_NM"]
                    ),
                    "tracking_error": float(
                        environment["CD1_LIMIT_TRACKING_ERROR"]
                    ),
                    "contact_confirmation_samples": int(
                        environment["CD1_LIMIT_CONTACT_FRAMES"]
                    ),
                    "emergency_torque_limit": float(
                        environment["CD1_TORQUE_GUARD_HARD_NM"]
                    ),
                    "feedback_timeout": float(
                        environment["CD1_TORQUE_GUARD_FEEDBACK_TIMEOUT"]
                    ),
                }
            )
            required_operation = LIMIT_EXPLORATION_OPERATION
        else:
            values.update(
                {
                    "_reference_limit_bounce": False,
                    "wheel_position_servo_enabled": True,
                    "wheel_speed": float(environment["CD1_WHEEL_SPEED"]),
                    "wheel_acceleration": float(
                        environment["CD1_WHEEL_ACCELERATION"]
                    ),
                    "wheel_position_max_error": float(
                        environment["CD1_WHEEL_POSITION_MAX_ERROR"]
                    ),
                    "wheel_position_feedback_timeout": float(
                        environment["CD1_WHEEL_POSITION_FEEDBACK_TIMEOUT"]
                    ),
                    "wheel_torque_limit": float(
                        environment["CD1_WHEEL_RESISTANCE_TORQUE"]
                    ),
                    "wheel_emergency_torque_limit": float(
                        environment["CD1_WHEEL_EMERGENCY_TORQUE"]
                    ),
                    "stall_velocity": float(
                        environment["CD1_WHEEL_STALL_SPEED"]
                    ),
                    "wheel_position_overspeed": float(
                        environment["CD1_WHEEL_POSITION_OVERSPEED"]
                    ),
                    "wheel_stop_speed": float(
                        environment["CD1_WHEEL_STOP_SPEED"]
                    ),
                    "wheel_stop_confirmation_seconds": float(
                        environment["CD1_WHEEL_STOP_CONFIRM_SECONDS"]
                    ),
                    "contact_confirmation_samples": int(
                        environment["CD1_WHEEL_CONTACT_FRAMES"]
                    ),
                    "wheel_alternate": True,
                    "swing_freq": float(
                        environment["CD1_POSITION_FREQUENCY"]
                    ),
                }
            )
            required_operation = WHEEL_LOW_SPEED_OPERATION
        trace.record(
            "runtime.contract_dispatch",
            contract=contract.to_dict(),
            ignored_raw_parameter_keys=sorted(str(key) for key in parameters),
            remote_write=0,
        )
        self.start_factory_motion(
            remote_dir,
            list(target.legs),
            list(target.command_joints),
            values,
            sudo_password,
            _reference_runtime_owned=True,
            _required_operation=required_operation,
            _reference_trace=trace,
        )

    def wait_reference_factory_segment(
        self,
        *,
        deadline_monotonic: float,
        cancel_requested: Callable[[], bool],
        temperature_limit_celsius: float | None = None,
    ) -> FactoryRunResult:
        """Wait responsively for one route-owned process and return its evidence."""
        deadline = float(deadline_monotonic)
        if not math.isfinite(deadline):
            raise RobotError("reference segment deadline must be finite")
        if temperature_limit_celsius is None:
            raise RobotError(
                "active reference segment requires an immutable temperature limit"
            )
        temperature_limit = float(temperature_limit_celsius)
        if not math.isfinite(temperature_limit) or not 45.0 <= temperature_limit <= 75.0:
            raise RobotError(
                "active reference segment temperature limit is invalid"
            )
        while True:
            try:
                cancelled = bool(cancel_requested())
            except Exception as exc:
                raise RobotError(
                    f"reference cancel check failed: {exc.__class__.__name__}"
                ) from exc
            if cancelled:
                raise RobotError("operator_cancel_requested")
            temperature = self.reference_temperature(
                maximum_age_seconds=5.0
            )
            if temperature is None:
                raise RobotError(
                    "active_segment_temperature_unavailable_or_stale"
                )
            if temperature > temperature_limit:
                raise RobotError(
                    "active_segment_temperature_limit_exceeded "
                    f"max={temperature:.1f} limit={temperature_limit:.1f}"
                )
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise RobotError("reference segment deadline exceeded")
            if self._factory_run_done.wait(min(0.20, remaining)):
                break
        with self._lock:
            result = self._factory_run_result
        if result is None:
            raise RobotError("factory segment ended without an evidence result")
        return result

    def _read_factory_output(
        self,
        channel: paramiko.Channel,
        target_joints: set[tuple[int, int]] | None = None,
        require_exclusive: bool = False,
        *,
        trace: DebugTraceRecorder | None = None,
    ) -> None:
        stdout_pending = b""
        stderr_pending = b""
        reached_motion = False
        reached_end = False
        exclusive_ready = False
        exclusive_restored = False
        exclusive_failed = False
        exclusive_ok = False
        torque_guard_contact = False
        feedback_lost = False
        observed_markers: set[str] = set()
        max_target_range: float | None = None
        max_target_torque: float | None = None
        joint_motion_stats: dict[tuple[int, int], tuple[float, float]] = {}
        limit_contact_count = 0
        limit_backoff_confirmed_count = 0
        limit_scan_complete_hits: int | None = None
        wheel_scheduled_reverse_count = 0
        wheel_completed_reverse_count = 0
        sniffer_result_line_count = 0
        sniffer_duplicate_slot_count = 0
        reader_failed = False

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            nonlocal reached_motion, reached_end
            nonlocal exclusive_ready, exclusive_restored, exclusive_failed
            nonlocal torque_guard_contact, feedback_lost
            nonlocal max_target_range, max_target_torque
            nonlocal limit_contact_count, limit_backoff_confirmed_count
            nonlocal limit_scan_complete_hits
            nonlocal wheel_scheduled_reverse_count, wheel_completed_reverse_count
            nonlocal sniffer_result_line_count, sniffer_duplicate_slot_count
            merged = pending + data
            if len(merged) > FACTORY_OUTPUT_MAX_LINE_BYTES and b"\n" not in merged:
                raise RobotError("factory output line exceeded the PC safety bound")
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                if len(raw) > FACTORY_OUTPUT_MAX_LINE_BYTES:
                    raise RobotError("factory output line exceeded the PC safety bound")
                line = raw.decode("utf-8", errors="replace").rstrip("\r")
                stripped_line = line.strip()
                first_token = (
                    stripped_line.split(maxsplit=1)[0]
                    if stripped_line
                    else ""
                )
                # Ownership markers must be processed before the PC trace is
                # written.  A full/damaged log volume may itself throw, but it
                # must not erase proof that this exact route acquired the
                # shared lock and is eligible for route-owned cancellation.
                if first_token == "MOTION_LOCK_ACQUIRED":
                    self._factory_motion_lock_acquired.set()
                runner_identity = re.fullmatch(
                    r"REFERENCE_RUNNER_READY pid=\d+ "
                    r"run_id=([0-9a-f]{32})",
                    stripped_line,
                )
                if runner_identity is not None:
                    # This marker is emitted only after the root-owned runner
                    # inode contains the exact timeout PID.  A later
                    # postflight-clean fallback is safe only with this proof;
                    # otherwise a delayed SSH exec could start after an early
                    # cancellation token had already been removed.
                    expected_cancel = (
                        "/tmp/cd1_factory_reference."
                        + runner_identity.group(1)
                        + ".cancel"
                    )
                    with self._lock:
                        identity_matches = (
                            self._factory_reference_cancel_path
                            == expected_cancel
                        )
                    if identity_matches:
                        self._factory_runner_identity_observed.set()
                if trace is not None:
                    trace.record(
                        "factory.output",
                        stream="stderr" if prefix else "stdout",
                        line=line,
                    )
                if re.fullmatch(r"[A-Z][A-Z0-9_]+", first_token):
                    observed_markers.add(first_token)
                if first_token in {
                    "ISOLATED_MOTION_BEGIN",
                    "SAFE_ORIGINAL_MOTION_BEGIN",
                }:
                    reached_motion = True
                if first_token in {
                    "ISOLATED_MOTION_END",
                    "SAFE_ORIGINAL_MOTION_END",
                }:
                    reached_end = True
                if (
                    first_token == "EXCLUSIVE_CONTROL_READY"
                    and re.search(
                        r"(?:^|\s)motion_master=(?:paused|stopped)(?:\s|$)",
                        stripped_line,
                    )
                ) or (
                    first_token == "SAFE_ORIGINAL_EXCLUSIVE"
                    and re.search(
                        r"(?:^|\s)motion_master=inactive(?:\s|$)",
                        stripped_line,
                    )
                ):
                    exclusive_ready = True
                if (
                    first_token == "EXCLUSIVE_CONTROL_RESTORED"
                    and re.search(
                        r"(?:^|\s)motion_master=(?:continued|started)(?:\s|$)",
                        stripped_line,
                    )
                ) or (
                    first_token == "SAFE_ORIGINAL_CONTROL_RESTORED"
                    and re.search(
                        r"(?:^|\s)motion_master=active(?:\s|$)",
                        stripped_line,
                    )
                ):
                    exclusive_restored = True
                if first_token in {
                    "EXCLUSIVE_GATE_FAILED",
                    "EXCLUSIVE_GATE_SUPERVISOR_FAILED",
                    "EXCLUSIVE_HANDSHAKE_REPLAY_FAILED",
                    "EXCLUSIVE_HANDSHAKE_REPLAY_ABORT",
                    "COMMAND_FRAME_CHECKSUM_FAIL_CLOSED",
                    "REFERENCE_SAFETY_INTERRUPT",
                    "TEST_ENVIRONMENT_REFUSED",
                    "EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED",
                    "EXCLUSIVE_CONTROL_RESTORE_FAILED",
                    "REFERENCE_NORMAL_COMPLETION_FAILED",
                    "NO_DEPLOY_RUNTIME_DIRTY",
                    "NO_DEPLOY_SNIFFER_REMAINS",
                    "SAFE_ORIGINAL_FAILED",
                }:
                    exclusive_failed = True
                if first_token == "TORQUE_LIMIT_CONTACT":
                    torque_guard_contact = True
                if first_token == "LIMIT_CONTACT":
                    limit_contact_count += 1
                if first_token == "LIMIT_BACKOFF_CONFIRMED":
                    limit_backoff_confirmed_count += 1
                if first_token == "LIMIT_SCAN_COMPLETE":
                    complete = re.search(r"\bhits=(\d+)\b", line)
                    if complete:
                        limit_scan_complete_hits = int(complete.group(1))
                if (
                    first_token == "WHEEL_GROUP_STOP_REQUEST"
                    and "reason=scheduled_reverse" in line
                ):
                    wheel_scheduled_reverse_count += 1
                if first_token == "WHEEL_SCHEDULED_REVERSE_CONFIRMED":
                    wheel_completed_reverse_count += 1
                if first_token in {
                    "TORQUE_GUARD_FEEDBACK_LOST",
                    "ISOLATOR_FEEDBACK_READY_TIMEOUT",
                    "WHEEL_POSITION_FEEDBACK_DISCONTINUITY",
                    "WHEEL_GROUP_FEEDBACK_LOST",
                    "WHEEL_GROUP_FEEDBACK_MISSING",
                }:
                    feedback_lost = True
                if (
                    first_token == "WHEEL_POSITION_GUARD_TRIP"
                    and "reason=feedback_missing_or_stale" in stripped_line
                ):
                    feedback_lost = True
                feedback = re.fullmatch(
                    r"SNIFF_RESULT leg=(\d+) joint=(\d+).*?"
                    r"range=([-+0-9.eE]+).*?"
                    r"torque_abs_max=([-+0-9.eE]+).*",
                    line.strip(),
                )
                if feedback:
                    sniffer_result_line_count += 1
                    key = (int(feedback.group(1)), int(feedback.group(2)))
                    travel = abs(float(feedback.group(3)))
                    torque = abs(float(feedback.group(4)))
                    if math.isfinite(travel) and math.isfinite(torque):
                        previous_stats = joint_motion_stats.get(key)
                        if previous_stats is not None:
                            sniffer_duplicate_slot_count += 1
                        joint_motion_stats[key] = (
                            max(travel, previous_stats[0])
                            if previous_stats is not None
                            else travel,
                            max(torque, previous_stats[1])
                            if previous_stats is not None
                            else torque,
                        )
                    if (
                        math.isfinite(travel)
                        and math.isfinite(torque)
                        and (target_joints is None or key in target_joints)
                    ):
                        max_target_range = max(
                            travel,
                            max_target_range if max_target_range is not None else travel,
                        )
                        max_target_torque = max(
                            torque,
                            max_target_torque if max_target_torque is not None else torque,
                        )
                self._append_log(prefix + line)
            if len(lines[-1]) > FACTORY_OUTPUT_MAX_LINE_BYTES:
                raise RobotError("factory output line exceeded the PC safety bound")
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(
                        channel.recv_stderr(65536), stderr_pending, "[stderr] "
                    )
                if (
                    channel.exit_status_ready()
                    and not channel.recv_ready()
                    and not channel.recv_stderr_ready()
                ):
                    break
                time.sleep(0.03)
            if stdout_pending:
                consume(stdout_pending + b"\n", b"")
            if stderr_pending:
                consume(stderr_pending + b"\n", b"", "[stderr] ")
            code = channel.recv_exit_status()
            exclusive_ok = (
                not require_exclusive
                or (exclusive_ready and exclusive_restored)
            ) and not exclusive_failed
            if (
                code == 0
                and reached_motion
                and reached_end
                and exclusive_ok
                and not exclusive_failed
            ):
                if feedback_lost:
                    self._append_log(
                        "[结果] 实时阻力反馈中断，控制器已立即转为被动；"
                        "本轮不判定动作或限位"
                    )
                elif torque_guard_contact:
                    self._append_log(
                        "[结果] 阻力保护已触发并完成反向卸载；"
                        "该事件可能是机械限位或外部障碍，须结合速度与现场观察确认"
                    )
                elif max_target_range is None or max_target_torque is None:
                    self._append_log(
                        "[结果] 没有取得目标关节的有效位移/扭矩数据，不能判定跑通"
                    )
                elif max_target_range < 0.1:
                    self._append_log(
                        f"[结果] 没有跑起来：目标关节位移 "
                        f"{max_target_range:.6f} rad < 0.1 rad；"
                        f"最大反馈扭矩 {max_target_torque:.6f} N·m"
                    )
                elif max_target_range < 0.3:
                    self._append_log(
                        f"[结果] 已有可见动作但不算跑通：目标关节位移 "
                        f"{max_target_range:.6f} rad，未达到 0.3 rad；"
                        f"最大反馈扭矩 {max_target_torque:.6f} N·m"
                    )
                else:
                    self._append_log(
                        f"[结果] 目标关节位移达到 {max_target_range:.6f} rad，"
                        f"最大反馈扭矩 {max_target_torque:.6f} N·m；"
                        "已达到 0.3 rad 数据标准，仍需现场确认关节是否正确"
                    )
            elif code == 0 and reached_motion:
                self._append_log("[结果] 动作已启动，但在完成前结束")
            else:
                self._append_log(
                    f"[结果] 原厂安全控制器退出，exit={code}，"
                    f"motion={int(reached_motion)}"
                )
        except Exception as exc:
            reader_failed = True
            code = -1
            self._append_log(f"[运行] 原厂安全路径日志通道中断: {exc}")
        finally:
            self._stop_requested.set()
            try:
                channel.close()
            except Exception as exc:
                # A failed channel close makes the remote outcome uncertain.
                # Continue publishing an evidence result, but retain the exact
                # cancellation token and local busy state until its remote ACK.
                reader_failed = True
                code = -1
                exclusive_ok = False
                self._append_log(
                    "[fatigue safety] factory channel close failed; "
                    "route-owned cancellation remains required: "
                    f"{exc.__class__.__name__}: {exc}"
                )
            expected_targets = set(target_joints or ())
            target_rows = [
                joint_motion_stats[key]
                for key in sorted(expected_targets)
                if key in joint_motion_stats
            ]
            target_min_range = (
                min(row[0] for row in target_rows)
                if target_rows
                else None
            )
            target_feedback_complete = bool(
                expected_targets and expected_targets <= set(joint_motion_stats)
            )
            unselected_rows = [
                (key, values)
                for key, values in joint_motion_stats.items()
                if key not in expected_targets
            ]
            unselected_max_joint: tuple[int, int] | None = None
            unselected_max_range: float | None = None
            if unselected_rows:
                unselected_max_joint, unselected_values = max(
                    unselected_rows,
                    key=lambda item: (item[1][0], item[0]),
                )
                unselected_max_range = unselected_values[0]
            with self._lock:
                owns_channel = self._run_channel is channel
                if owns_channel and not reader_failed:
                    self._run_channel = None
                    self._factory_reference_cancel_path = ""
                self._run_exit_code = code
                self._factory_run_result = FactoryRunResult(
                    exit_code=code,
                    markers=tuple(sorted(observed_markers)),
                    reached_motion=reached_motion,
                    reached_end=reached_end,
                    exclusive_ok=exclusive_ok,
                    feedback_lost=feedback_lost,
                    output_summary=(
                        f"exit={code} motion={int(reached_motion)} "
                        f"end={int(reached_end)} exclusive={int(exclusive_ok)} "
                        f"feedback_lost={int(feedback_lost)} "
                        f"target_range_rad="
                        f"{max_target_range if max_target_range is not None else 'unavailable'} "
                        f"target_peak_torque_nm="
                        f"{max_target_torque if max_target_torque is not None else 'unavailable'} "
                        f"target_min_range_rad="
                        f"{target_min_range if target_min_range is not None else 'unavailable'} "
                        f"target_feedback_complete={int(target_feedback_complete)} "
                        f"sniffer_slots={len(joint_motion_stats)}/16 "
                        f"unselected_max_range_rad="
                        f"{unselected_max_range if unselected_max_range is not None else 'unavailable'} "
                        f"unselected_max_joint="
                        f"{unselected_max_joint if unselected_max_joint is not None else 'unavailable'} "
                        f"limit_contacts={limit_contact_count} "
                        f"limit_backoffs={limit_backoff_confirmed_count} "
                        f"limit_complete_hits="
                        f"{limit_scan_complete_hits if limit_scan_complete_hits is not None else 'unavailable'} "
                        f"wheel_scheduled_reverses={wheel_scheduled_reverse_count} "
                        f"wheel_completed_reverses={wheel_completed_reverse_count} "
                        f"sniffer_result_lines={sniffer_result_line_count} "
                        f"sniffer_duplicate_slots={sniffer_duplicate_slot_count} "
                        f"markers={','.join(sorted(observed_markers))}"
                    ),
                    target_position_range_rad=max_target_range,
                    target_peak_torque_nm=max_target_torque,
                    target_min_position_range_rad=target_min_range,
                    target_feedback_complete=target_feedback_complete,
                    unselected_max_position_range_rad=unselected_max_range,
                    unselected_max_position_joint=unselected_max_joint,
                    joint_motion_stats=tuple(
                        (leg, joint, values[0], values[1])
                        for (leg, joint), values in sorted(joint_motion_stats.items())
                    ),
                    limit_contact_count=limit_contact_count,
                    limit_backoff_confirmed_count=(
                        limit_backoff_confirmed_count
                    ),
                    limit_scan_complete_hits=limit_scan_complete_hits,
                    wheel_scheduled_reverse_count=(
                        wheel_scheduled_reverse_count
                    ),
                    wheel_completed_reverse_count=(
                        wheel_completed_reverse_count
                    ),
                    sniffer_result_line_count=sniffer_result_line_count,
                    sniffer_duplicate_slot_count=sniffer_duplicate_slot_count,
                )
                # On a reader/trace failure the remote process outcome is
                # unknown.  Keep the closed channel as a local ownership
                # sentinel until the supervisor receives the unique remote
                # cancellation acknowledgement.  Normal EOF/exit still clears
                # the segment immediately.
                self._running = bool(owns_channel and reader_failed)
                self._exclusive_control = bool(owns_channel and reader_failed)
                self._factory_run_done.set()
                if not reader_failed:
                    self._factory_motion_lock_acquired.clear()
                    self._factory_runner_identity_observed.clear()

    def stop_reference_factory_segment(
        self,
        remote_dir: str,
        sudo_password: str,
    ) -> str:
        """Cancel one reference segment through its unguessable owned handle.

        This path never uses process-name cleanup, before or after the shared
        lock marker.  The privileged launcher watches a root-owned cancellation
        token and records the exact ``timeout`` runner PID in another root-owned
        file.  The PC remains locally locked until the launcher removes the
        token after restoring services and proving its runtime objects clean.
        """
        _remote_dir(remote_dir)
        with self._lock:
            if not (self._running and self._run_channel is not None):
                return "reference_segment_inactive remote_cleanup=0"
            cancel_path = self._factory_reference_cancel_path
            allow_postflight_fallback = (
                self._factory_runner_identity_observed.is_set()
            )
        cancel_match = re.fullmatch(
            r"/tmp/cd1_factory_reference\.([0-9a-f]{32})\.cancel",
            cancel_path,
        )
        if cancel_match is None:
            raise RobotError(
                "reference segment has no valid route-owned cancellation token; "
                "broad remote cleanup was not run"
            )
        reference_run_id = cancel_match.group(1)
        runner_path = cancel_path.removesuffix(".cancel") + ".runner"
        if not re.fullmatch(
            r"/tmp/cd1_factory_reference\.[0-9a-f]{32}\.runner",
            runner_path,
        ):
            raise RobotError("reference segment runner identity is invalid")
        runtime_feedback = "/dev/shm/cd1_joint_feedback_v1"
        hold_reference = "/dev/shm/cd1_motion_master_command_v1"
        exclusive_ready = "/tmp/cd1_factory_isolator.ready"
        exclusive_go = "/tmp/cd1_factory_isolator.go"
        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        cancellation_script = (
            "set -eu; "
            f"if test ! -e {shlex.quote(cancel_path)}; then "
            f"( umask 077; set -C; : > {shlex.quote(cancel_path)} ) || "
            "{ echo REFERENCE_CANCEL_REFUSED reason=create; exit 53; }; fi; "
            f"test -f {shlex.quote(cancel_path)} "
            f"&& test ! -L {shlex.quote(cancel_path)} "
            f"&& test \"$(stat -c %u {shlex.quote(cancel_path)})\" = 0 "
            f"&& test \"$(stat -c %g {shlex.quote(cancel_path)})\" = 0 "
            f"&& test \"$(stat -c %a {shlex.quote(cancel_path)})\" = 600 "
            f"&& test \"$(stat -c %h {shlex.quote(cancel_path)})\" = 1 || "
            "{ echo REFERENCE_CANCEL_REFUSED reason=metadata; exit 53; }; "
            "echo REFERENCE_CANCEL_REQUESTED owner=this_factory_segment; "
            "i=0; while test -e "
            f"{shlex.quote(cancel_path)} "
            "&& test \"$i\" -lt 20; do sleep 0.1; i=$((i+1)); done; "
            f"if test \"{int(allow_postflight_fallback)}\" = 1 "
            f"&& test -e {shlex.quote(cancel_path)} "
            f"&& test ! -e {shlex.quote(runner_path)} "
            "&& test \"$(systemctl is-active motion_master.service "
            "2>/dev/null || true)\" = active "
            "&& test \"$(systemctl is-active robot_server.service "
            "2>/dev/null || true)\" = active "
            "&& test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" "
            f"&& test ! -e {shlex.quote(runtime_feedback)} "
            f"&& test ! -e {shlex.quote(hold_reference)} "
            f"&& test ! -e {shlex.quote(exclusive_ready)} "
            f"&& test ! -e {shlex.quote(exclusive_go)}; then "
            f"rm -f -- {shlex.quote(cancel_path)}; "
            "echo REFERENCE_CANCEL_ACK stage=postflight_already_clean; fi; "
            f"if test -e {shlex.quote(cancel_path)} "
            f"&& test -f {shlex.quote(runner_path)} "
            f"&& test ! -L {shlex.quote(runner_path)} "
            f"&& test \"$(stat -c %u {shlex.quote(runner_path)})\" = 0 "
            f"&& test \"$(stat -c %g {shlex.quote(runner_path)})\" = 0 "
            f"&& test \"$(stat -c %a {shlex.quote(runner_path)})\" = 600 "
            f"&& test \"$(stat -c %h {shlex.quote(runner_path)})\" = 1; then "
            f"runner_pid=$(cat -- {shlex.quote(runner_path)}); "
            "case \"$runner_pid\" in ''|*[!0-9]*) "
            "echo REFERENCE_RUNNER_INVALID reason=pid;; *) "
            "runner_exe=$(basename \"$(readlink -f \"/proc/$runner_pid/exe\" "
            "2>/dev/null || true)\"); "
            "runner_cmd=$(tr '\\000' ' ' < \"/proc/$runner_pid/cmdline\" "
            "2>/dev/null || true); "
            "if test \"$runner_exe\" = timeout "
            "&& printf '%s' \"$runner_cmd\" | grep -Fq -- swing_leg_run "
            "&& printf '%s' \"$runner_cmd\" | grep -Fq -- "
            f"{shlex.quote('CD1_REFERENCE_RUN_ID=' + reference_run_id)}; then "
            "echo REFERENCE_CANCEL_ESCALATED target=owned_timeout_runner "
            "action=interrupt; "
            "kill -INT \"$runner_pid\" 2>/dev/null || true; "
            "else echo REFERENCE_RUNNER_INVALID reason=identity; fi;; esac; fi; "
            "i=0; while test -e "
            f"{shlex.quote(cancel_path)} "
            "&& test \"$i\" -lt 100; do sleep 0.1; i=$((i+1)); done; "
            f"if test -e {shlex.quote(cancel_path)}; then "
            "echo REFERENCE_CANCEL_PENDING cleanup=not_acknowledged; exit 52; fi; "
            "echo REFERENCE_CANCEL_ACKNOWLEDGED cleanup=route_owned "
            "broad_process_cleanup=0"
        )
        code, output = self._run(
            "set -eu; "
            "exec sudo -n sh -c "
            + shlex.quote(cancellation_script),
            timeout=20,
            stdin_text=(sudo_password + "\n") if sudo_password else "",
        )
        acknowledgement_ok = bool(
            re.search(
                r"(?m)^REFERENCE_CANCEL_ACKNOWLEDGED "
                r"cleanup=route_owned broad_process_cleanup=0$",
                output,
            )
        )
        if code != 0 or not acknowledgement_ok:
            raise RobotError(
                "route-owned cancellation was not acknowledged; broad "
                "remote cleanup was not run: "
                + (output or f"exit={code}")
            )
        with self._lock:
            channel = self._run_channel
            if self._factory_run_result is None:
                self._factory_run_result = FactoryRunResult(
                    -1,
                    ("REFERENCE_CANCEL_ACKNOWLEDGED",),
                    False,
                    False,
                    True,
                    False,
                    "route_owned_cancel_acknowledged",
                )
            self._run_channel = None
            self._factory_reference_cancel_path = ""
            self._running = False
            self._exclusive_control = False
            self._run_exit_code = -1
            self._factory_run_done.set()
            self._factory_motion_lock_acquired.clear()
            self._factory_runner_identity_observed.clear()
        if channel is not None:
            try:
                channel.close()
            except Exception as exc:
                self._append_log(
                    "[fatigue safety] route-owned remote cleanup completed, "
                    f"but local channel close raised {exc.__class__.__name__}"
                )
        self._append_log(
            "[fatigue safety] route-owned cancellation acknowledged; "
            "broad process cleanup was not used"
        )
        return output

    def start_direct_cycle_motion(
        self,
        remote_dir: str,
        legs: list[int] | tuple[int, ...],
        joints: list[int] | tuple[int, ...],
        parameters: dict[str, Any],
        sudo_password: str,
    ) -> None:
        """Start a direct cycle run without a blocking device preflight."""
        raise RobotError(
            "direct_cycle route is not verified for the supervised reference "
            "operations; use start_reference_runtime"
        )
        remote_dir = _remote_dir(remote_dir)
        if self.running:
            raise RobotError("测试已经在运行")
        if self._deployed_dir != remote_dir:
            raise RobotError("直连循环控制器尚未部署")
        args = build_direct_cycle_args(legs, joints, parameters)
        remote_binary = f"{remote_dir}/cd1_cycle_controller"
        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        quoted_args = " ".join(shlex.quote(item) for item in args)
        root_script = (
            f"cd -- {shlex.quote(remote_dir)}; "
            "old_pid=$(cat .cd1_cycle_controller.pid 2>/dev/null || true); "
            "if test -n \"$old_pid\" && "
            "test \"$(basename \"$(readlink -f \"/proc/$old_pid/exe\" 2>/dev/null)\" 2>/dev/null)\" "
            "= cd1_cycle_controller; then "
            "kill -INT \"$old_pid\" 2>/dev/null || true; sleep 0.2; fi; "
            "printf '%s' \"$$\" > .cd1_cycle_controller.pid; "
            "systemctl stop robot_server.service motion_master.service >/dev/null 2>&1 || "
            "echo 'WARNING 控制服务未完全停止，继续启动直连测试'; "
            "echo 'DIRECT_CONTROL_READY'; "
            f"exec stdbuf -oL -eL {shlex.quote(remote_binary)} {quoted_args}"
        )
        command = "sh -lc " + shlex.quote(
            f"exec {sudo_runner} sh -c {shlex.quote(root_script)}"
        )
        channel = self._transport().open_session(timeout=15)
        channel.exec_command(command)
        if sudo_password:
            channel.sendall((sudo_password + "\n").encode("utf-8"))
        channel.shutdown_write()
        with self._lock:
            self._run_channel = channel
            self._running = True
            self._run_exit_code = None
            self._exclusive_control = True
        self._stop_requested.clear()
        self._append_log(
            f"[运行] 已接受启动：腿 {','.join(map(str, legs))}；"
            f"关节 {','.join(map(str, joints))}；"
            f"{int(float(parameters.get('cycle_count', 10)))} 次"
        )
        threading.Thread(
            target=self._read_direct_cycle_output,
            args=(channel, sudo_password),
            daemon=True,
        ).start()

    def _read_direct_cycle_output(
        self,
        channel: paramiko.Channel,
        sudo_password: str,
    ) -> None:
        stdout_pending = b""
        stderr_pending = b""

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                self._append_log(
                    prefix + raw.decode("utf-8", errors="replace").rstrip("\r")
                )
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(
                        channel.recv_stderr(65536), stderr_pending, "[stderr] "
                    )
                if (
                    channel.exit_status_ready()
                    and not channel.recv_ready()
                    and not channel.recv_stderr_ready()
                ):
                    break
                time.sleep(0.03)
            if stdout_pending:
                self._append_log(stdout_pending.decode("utf-8", errors="replace"))
            if stderr_pending:
                self._append_log(
                    "[stderr] " + stderr_pending.decode("utf-8", errors="replace")
                )
            code = channel.recv_exit_status()
            if code == 0:
                self._append_log("[结果] 所选关节循环完成")
            elif code == 130:
                self._append_log("[结果] 测试已由用户停止")
            else:
                self._append_log(f"[结果] 直连控制器退出，exit={code}")
        except Exception as exc:
            code = -1
            self._append_log(f"[运行] 直连日志通道中断: {exc}")
        finally:
            self._stop_requested.set()
            channel.close()
            with self._lock:
                if self._run_channel is channel:
                    self._run_channel = None
                self._run_exit_code = code
                restore_needed = self._exclusive_control
                self._running = False
                self._exclusive_control = False
            if restore_needed:
                try:
                    self.restore_services(sudo_password)
                    self._append_log("[恢复] 测试结束后已恢复机器人系统服务")
                except Exception as exc:
                    self._append_log(f"[恢复] 自动恢复服务失败: {exc}")

    def _read_sdk_output(self, channel: paramiko.Channel) -> None:
        stdout_pending = b""
        stderr_pending = b""

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                self._append_log(prefix + raw.decode("utf-8", errors="replace").rstrip("\r"))
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(channel.recv_stderr(65536), stderr_pending, "[stderr] ")
                if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                    break
                time.sleep(0.04)
            if stdout_pending:
                self._append_log(stdout_pending.decode("utf-8", errors="replace"))
            if stderr_pending:
                self._append_log("[stderr] " + stderr_pending.decode("utf-8", errors="replace"))
            code = channel.recv_exit_status()
            if code == 0:
                self._append_log("[结果] 关节反馈确认成功")
            elif code == 3:
                self._append_log("[结果] 有指令但反馈幅度不足，本次按失败处理")
            else:
                self._append_log(f"[结果] SDK 测试退出，exit={code}")
        except Exception as exc:
            code = -1
            self._append_log(f"[运行] 日志通道中断: {exc}")
        finally:
            channel.close()
            with self._lock:
                if self._run_channel is channel:
                    self._run_channel = None
                self._run_exit_code = code
                self._running = False
            self._vendor_startup_event.set()
            self._stop_requested.set()

    def ensure_packages_uploaded(
        self,
        package_paths: tuple[Path, ...],
        remote_dir: str,
    ) -> dict[str, str]:
        """Synchronize vendor packages without installing or executing them."""
        if not package_paths:
            raise RobotError("No vendor packages were supplied for upload")
        remote_dir = _remote_dir(remote_dir)
        for package_path in package_paths:
            if not package_path.is_file():
                raise RobotError(f"Missing local upload package: {package_path}")
        code, output = self._run(
            f"umask 077 && mkdir -p -- {shlex.quote(remote_dir)}", timeout=15
        )
        if code != 0:
            raise RobotError(f"Cannot create remote upload directory: {output}")
        assert self._client is not None
        sftp = self._client.open_sftp()
        results: dict[str, str] = {}
        try:
            for package_path in package_paths:
                digest = hashlib.sha256(package_path.read_bytes()).hexdigest()
                remote_path = f"{remote_dir}/{package_path.name}"
                code, output = self._run(
                    f"test -r {shlex.quote(remote_path)} && sha256sum {shlex.quote(remote_path)}",
                    timeout=20,
                )
                remote_digest = (
                    output.split()[0].lower() if code == 0 and output.split() else ""
                )
                if remote_digest == digest:
                    results[package_path.name] = "reused"
                    self._append_log(f"[upload] reused verified package: {remote_path}")
                    continue
                if remote_digest:
                    raise RobotError(
                        f"Remote package name conflict; refusing overwrite: {remote_path}"
                    )
                temporary = remote_path + ".upload"
                sftp.put(str(package_path), temporary)
                sftp.chmod(temporary, 0o600)
                try:
                    sftp.posix_rename(temporary, remote_path)
                except OSError:
                    move_code, move_output = self._run(
                        f"mv -f -- {shlex.quote(temporary)} {shlex.quote(remote_path)}",
                        timeout=20,
                    )
                    if move_code != 0:
                        raise RobotError(f"Cannot finalize uploaded package: {move_output}")
                code, output = self._run(
                    f"sha256sum {shlex.quote(remote_path)}", timeout=20
                )
                verified_digest = (
                    output.split()[0].lower() if code == 0 and output.split() else ""
                )
                if verified_digest != digest:
                    raise RobotError(
                        f"Remote SHA-256 verification failed for: {remote_path}"
                    )
                results[package_path.name] = "uploaded"
                self._append_log(f"[upload] uploaded and verified package: {remote_path}")
        finally:
            sftp.close()
        return results

    def ensure_runtime_directory_uploaded(
        self,
        local_directory: Path,
        remote_directory: str = REMOTE_RUNTIME_DIR,
    ) -> dict[str, str]:
        """Atomically synchronize the validated ``CD1/7`` runtime pair.

        Only the executable and its INI are accepted. Changed files are staged
        under a random name, hash-checked on the robot, then atomically renamed.
        The method never extracts an archive and never removes unrelated files.
        """
        if self.running:
            raise RobotError("测试运行中，不能同步CD1运行包")
        try:
            package = inspect_runtime_package(Path(local_directory))
        except RuntimePackageError as exc:
            raise RobotError(str(exc)) from exc
        remote_directory = _remote_dir(remote_directory)
        code, output = self._run(
            f"umask 077 && mkdir -p -- {shlex.quote(remote_directory)}",
            timeout=8,
        )
        if code != 0:
            raise RobotError(f"无法创建远端CD1运行目录：{output}")
        assert self._client is not None
        sftp = self._client.open_sftp()
        results: dict[str, str] = {}
        files = (package.binary, package.ini)
        try:
            for local_path in files:
                name = local_path.name
                expected = package.file_sha256[name].lower()
                remote_path = f"{remote_directory}/{name}"
                code, output = self._run(
                    f"test -f {shlex.quote(remote_path)} && "
                    f"sha256sum -- {shlex.quote(remote_path)}",
                    timeout=8,
                )
                actual = output.split()[0].lower() if code == 0 and output.split() else ""
                mode = 0o755 if name == RUNTIME_BINARY_NAME else 0o644
                if actual == expected:
                    sftp.chmod(remote_path, mode)
                    results[name] = "reused"
                    self._append_log(f"[上传] 复用已校验文件：{remote_path}")
                    continue

                temporary = f"{remote_path}.upload.{secrets.token_hex(8)}"
                try:
                    sftp.put(str(local_path), temporary)
                    sftp.chmod(temporary, mode)
                    code, output = self._run(
                        f"sha256sum -- {shlex.quote(temporary)}",
                        timeout=8,
                    )
                    staged = (
                        output.split()[0].lower()
                        if code == 0 and output.split()
                        else ""
                    )
                    if staged != expected:
                        raise RobotError(f"远端临时文件校验失败：{remote_path}")
                    try:
                        sftp.posix_rename(temporary, remote_path)
                    except OSError:
                        code, output = self._run(
                            f"mv -f -- {shlex.quote(temporary)} "
                            f"{shlex.quote(remote_path)}",
                            timeout=8,
                        )
                        if code != 0:
                            raise RobotError(f"无法完成远端文件替换：{output}")
                    sftp.chmod(remote_path, mode)
                except Exception:
                    try:
                        sftp.remove(temporary)
                    except OSError:
                        pass
                    raise
                code, output = self._run(
                    f"sha256sum -- {shlex.quote(remote_path)}",
                    timeout=8,
                )
                final = output.split()[0].lower() if code == 0 and output.split() else ""
                if final != expected:
                    raise RobotError(f"远端CD1文件最终校验失败：{remote_path}")
                results[name] = "uploaded" if not actual else "updated"
                self._append_log(f"[上传] 已原子同步并校验：{remote_path}")
        finally:
            sftp.close()
        self._deployed_dir = remote_directory
        # Capture the exact defaults from the same local INI whose hashes were
        # just synchronized.  This prevents any compiled fallback value from
        # overriding a parameter that the operator updated in CD1/7.
        self._runtime_parameter_defaults = dict(package.parameter_defaults)
        return results

    def ensure_temperature_feedback_tap(
        self,
        remote_directory: str = REMOTE_RUNTIME_DIR,
    ) -> dict[str, str]:
        """Build/reuse the Runtime7 telemetry and hard-fuse preload library."""
        if self.running:
            raise RobotError("测试运行中，不能更新温度反馈旁路")
        remote_directory = _remote_dir(remote_directory)
        try:
            source = self._temperature_tap_source_path.read_bytes()
        except OSError as exc:
            raise RobotError("电脑端温度反馈旁路源码不可用") from exc
        if not source or len(source) > 128 * 1024 or b"\x00" in source:
            raise RobotError("电脑端温度反馈旁路源码格式无效")
        source_digest = hashlib.sha256(source).hexdigest()
        remote_library = f"{remote_directory}/{TEMPERATURE_TAP_LIBRARY_NAME}"
        remote_stamp = f"{remote_directory}/{TEMPERATURE_TAP_STAMP_NAME}"
        check = (
            f"test -s {shlex.quote(remote_library)} && "
            f"test \"$(cat {shlex.quote(remote_stamp)} 2>/dev/null)\" = "
            f"{shlex.quote(source_digest)} && "
            f"file {shlex.quote(remote_library)} | grep -Eq "
            f"{shlex.quote('ELF 64-bit LSB shared object, ARM aarch64')}"
        )
        code, _output = self._run(check, timeout=10)
        if code == 0:
            return {TEMPERATURE_TAP_LIBRARY_NAME: "reused"}

        token = secrets.token_hex(8)
        remote_source = (
            f"{remote_directory}/.cd1_temperature_tap.{token}.cpp"
        )
        remote_temporary = f"{remote_library}.upload.{token}"
        assert self._client is not None
        sftp = self._client.open_sftp()
        try:
            sftp.put(str(self._temperature_tap_source_path), remote_source)
            sftp.chmod(remote_source, 0o600)
        finally:
            sftp.close()
        build = (
            "set -eu; command -v g++ >/dev/null 2>&1 || "
            "{ echo TEMPERATURE_TAP_COMPILER_MISSING; exit 41; }; "
            "g++ -std=c++17 -O2 -fPIC -shared "
            "-Wl,-z,relro,-z,now -Wall -Wextra -Werror "
            f"{shlex.quote(remote_source)} -o {shlex.quote(remote_temporary)} "
            "-ldl; "
            f"test -s {shlex.quote(remote_temporary)}; "
            f"chmod 0755 {shlex.quote(remote_temporary)}; "
            f"mv -f -- {shlex.quote(remote_temporary)} "
            f"{shlex.quote(remote_library)}; "
            f"printf '%s' {shlex.quote(source_digest)} > "
            f"{shlex.quote(remote_stamp)}; "
            f"rm -f -- {shlex.quote(remote_source)}; "
            f"file {shlex.quote(remote_library)}; "
            f"sha256sum {shlex.quote(remote_library)}"
        )
        code, output = self._run(build, timeout=40)
        if code != 0:
            sftp = self._client.open_sftp()
            try:
                for path in (remote_source, remote_temporary):
                    try:
                        sftp.remove(path)
                    except OSError:
                        pass
            finally:
                sftp.close()
            raise RobotError("温度反馈旁路编译失败：" + output)
        verify_code, verify_output = self._run(check, timeout=10)
        if verify_code != 0:
            raise RobotError("温度反馈旁路编译完成但最终校验失败：" + verify_output)
        self._append_log(
            "[安全] 已建立Runtime7反馈/硬熔断旁路；反馈保持只读，"
            "仅按本次会话掩码将指定命令槽改写为control=1零增益零力矩。"
        )
        return {TEMPERATURE_TAP_LIBRARY_NAME: "built"}

    def ensure_ecan_runtime(
        self,
        package_path: Path,
        remote_dir: str,
        sudo_password: str,
    ) -> dict[str, str]:
        """Hash-sync the supplied DEB, then install it only when required.

        The installer itself is always kept in ``/home/user`` (or the explicit
        validated upload directory) so reconnecting can prove exactly which
        package is available on the robot.  Uploads use a verified temporary
        file and atomic rename.  ``dpkg`` is skipped when both the package state
        and ``libecanmaster.so`` are already healthy.
        """
        if not package_path.is_file():
            raise RobotError(f"找不到 ECAN 安装包: {package_path}")
        remote_dir = _remote_dir(remote_dir)
        package_digest = hashlib.sha256(package_path.read_bytes()).hexdigest()
        remote_package = f"{remote_dir}/{package_path.name}"
        library_path = "/opt/robot/lib/libecanmaster.so"
        code, output = self._run(f"mkdir -p -- {shlex.quote(remote_dir)}", timeout=15)
        if code != 0:
            raise RobotError(f"无法创建 ECAN 上传目录: {output}")
        code, output = self._run(
            f"test -r {shlex.quote(remote_package)} && sha256sum {shlex.quote(remote_package)}",
            timeout=15,
        )
        remote_digest = output.split()[0].lower() if code == 0 and output.split() else ""
        if remote_digest == package_digest:
            package_state = "reused"
            self._append_log("[ECAN] 复用/home/user下哈希一致的安装包。")
        else:
            assert self._client is not None
            temporary = remote_package + f".upload.{secrets.token_hex(8)}"
            sftp = self._client.open_sftp()
            try:
                sftp.put(str(package_path), temporary)
                sftp.chmod(temporary, 0o600)
                staged_code, staged_output = self._run(
                    f"sha256sum -- {shlex.quote(temporary)}",
                    timeout=15,
                )
                staged_digest = (
                    staged_output.split()[0].lower()
                    if staged_code == 0 and staged_output.split()
                    else ""
                )
                if staged_digest != package_digest:
                    raise RobotError("ECAN安装包远端临时文件SHA256校验失败")
                try:
                    sftp.posix_rename(temporary, remote_package)
                except OSError:
                    move_code, move_output = self._run(
                        f"mv -f -- {shlex.quote(temporary)} {shlex.quote(remote_package)}"
                    )
                    if move_code != 0:
                        raise RobotError(f"ECAN 安装包上传失败: {move_output}")
                sftp.chmod(remote_package, 0o600)
            except Exception:
                try:
                    sftp.remove(temporary)
                except OSError:
                    pass
                raise
            finally:
                sftp.close()
            verify_code, verify_output = self._run(
                f"sha256sum -- {shlex.quote(remote_package)}",
                timeout=15,
            )
            verified_digest = (
                verify_output.split()[0].lower()
                if verify_code == 0 and verify_output.split()
                else ""
            )
            if verified_digest != package_digest:
                raise RobotError("ECAN安装包远端最终SHA256校验失败")
            package_state = "updated" if remote_digest else "uploaded"
            self._append_log(
                "[ECAN] 已原子同步并校验安装包：" + remote_package
            )

        status_command = "dpkg-query -W -f='${db:Status-Status}' ecan-master 2>/dev/null || true"
        code, status = self._run(status_command, timeout=15)
        library_check = f"test -r {shlex.quote(library_path)}"
        library_code, _ = self._run(library_check, timeout=15)
        if code == 0 and status.strip() == "installed" and library_code != 0:
            self._append_log(
                "[ECAN] package state is installed but libecanmaster.so is missing; repairing from the supplied DEB"
            )
        if code == 0 and status.strip() == "installed" and library_code == 0:
            code, output = self._run(
                f"test -r {shlex.quote(library_path)} && ls -lh {shlex.quote(library_path)}",
                timeout=15,
            )
            if code != 0:
                raise RobotError("ecan-master显示已安装，但libecanmaster.so不可读。")
            self._append_log("[ECAN] 运行时已安装，仅校验/同步DEB，不重复安装。\n" + output)
            return {
                "status": "installed",
                "library": library_path,
                "package": package_state,
                "remote_package": remote_package,
            }

        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        install_command = "sh -lc " + shlex.quote(
            f"exec {sudo_runner} dpkg -i {shlex.quote(remote_package)}"
        )
        code, output = self._run(
            install_command,
            timeout=90,
            stdin_text=(sudo_password + "\n") if sudo_password else "",
        )
        self._append_log("[ECAN] 安装输出:\n" + output)
        if code != 0:
            raise RobotError(f"ECAN 安装失败: {output}")
        code, output = self._run(
            f"test -r {shlex.quote(library_path)} && ls -lh {shlex.quote(library_path)}",
            timeout=15,
        )
        if code != 0:
            raise RobotError("ECAN 安装完成但未找到 libecanmaster.so。")
        return {
            "status": "installed_now",
            "library": library_path,
            "package": package_state,
            "remote_package": remote_package,
        }

    def deploy(
        self,
        archive_path: Path,
        remote_dir: str,
        parameters: dict[str, Any],
        *,
        ecan_package_path: Path | None = None,
        sudo_password: str = "",
    ) -> dict[str, str]:
        if self.running:
            raise RobotError("测试运行中，不能覆盖程序")
        if not archive_path.is_file():
            raise RobotError(f"找不到厂家 ZIP 包: {archive_path}")
        remote_dir = _remote_dir(remote_dir)
        if ecan_package_path is not None:
            self.ensure_ecan_runtime(ecan_package_path, remote_dir, sudo_password)
        archive_digest = hashlib.sha256(archive_path.read_bytes()).hexdigest()
        remote_zip = f"{remote_dir}/{archive_path.name}"
        remote_unpack = f"{remote_dir}/.{archive_path.stem}.unpack"
        remote_stamp = f"{remote_dir}/.vendor_archive.sha256"
        remote_original_ini = f"{remote_dir}/.swing_leg_run.vendor.ini"
        code, output = self._run(f"umask 077 && mkdir -p -- {shlex.quote(remote_dir)}")
        if code != 0:
            raise RobotError(f"创建远程目录失败: {output}")
        # Start requests are idempotent: if the executable and its INI have
        # already been extracted, do not upload another archive.
        existing_check = (
            f"cd -- {shlex.quote(remote_dir)} && "
            "test -x ./swing_leg_run && test -r ./swing_leg_run.ini && "
            f"test \"$(cat {shlex.quote(remote_stamp)} 2>/dev/null)\" = "
            f"{shlex.quote(archive_digest)} && "
            "env LD_LIBRARY_PATH=/opt/robot/lib ldd ./swing_leg_run 2>&1"
        )
        code, dependency_output = self._run(existing_check, timeout=20)
        if code == 0 and "not found" not in dependency_output.lower():
            self._deployed_dir = remote_dir
            self._append_log(f"[部署] 复用已解压的厂家程序: {remote_dir}")
            return {"remote_dir": remote_dir, "dependencies": dependency_output}
        code, output = self._run(
            f"test -r {shlex.quote(remote_zip)} && sha256sum {shlex.quote(remote_zip)}",
            timeout=15,
        )
        remote_digest = output.split()[0].lower() if code == 0 and output.split() else ""
        if remote_digest == archive_digest:
            self._append_log("[部署] 复用已上传且校验一致的厂家 ZIP。")
        elif remote_digest:
            raise RobotError("远程同名厂家 ZIP 校验不一致；为避免覆盖，未继续部署。")
        else:
            assert self._client is not None
            sftp = self._client.open_sftp()
            temporary = remote_zip + ".upload"
            try:
                sftp.put(str(archive_path), temporary)
                sftp.chmod(temporary, 0o600)
                try:
                    sftp.posix_rename(temporary, remote_zip)
                except OSError:
                    move_code, move_output = self._run(
                        f"mv -f -- {shlex.quote(temporary)} {shlex.quote(remote_zip)}"
                    )
                    if move_code != 0:
                        raise RobotError(f"上传厂家 ZIP 失败: {move_output}")
            finally:
                sftp.close()

        # Reproduce the verified MobaXterm sequence: upload ZIP -> unzip ->
        # enter the extracted package.  The two payload files are copied to
        # the configured runtime directory so the existing runner and log
        # paths remain unchanged.
        unpack_script = (
            f"set -eu; rm -rf -- {shlex.quote(remote_unpack)}; "
            f"mkdir -p -- {shlex.quote(remote_unpack)}; "
            f"command -v unzip >/dev/null 2>&1 || "
            "{ echo 'unzip_missing'; exit 41; }; "
            f"unzip -oq {shlex.quote(remote_zip)} -d {shlex.quote(remote_unpack)}; "
            "package_binary=$(find "
            f"{shlex.quote(remote_unpack)} -path '*/__MACOSX' -prune "
            "-o -type f -name swing_leg_run -print -quit); "
            "package_ini=$(find "
            f"{shlex.quote(remote_unpack)} -path '*/__MACOSX' -prune "
            "-o -type f -name swing_leg_run.ini -print -quit); "
            "test -n \"$package_binary\" && test -n \"$package_ini\" || "
            "{ echo 'payload_files_missing'; exit 42; }; "
            f"cp -- \"$package_binary\" {shlex.quote(remote_dir + '/swing_leg_run')}; "
            f"cp -- \"$package_ini\" {shlex.quote(remote_dir + '/swing_leg_run.ini')}; "
            f"cp -- \"$package_ini\" {shlex.quote(remote_original_ini)}; "
            f"chmod 0755 {shlex.quote(remote_dir + '/swing_leg_run')}; "
            f"chmod 0644 {shlex.quote(remote_dir + '/swing_leg_run.ini')}; "
            f"printf '%s' {shlex.quote(archive_digest)} > {shlex.quote(remote_stamp)}; "
            f"sha256sum {shlex.quote(remote_dir + '/swing_leg_run')} "
            f"{shlex.quote(remote_dir + '/swing_leg_run.ini')}; "
            f"env LD_LIBRARY_PATH=/opt/robot/lib ldd "
            f"{shlex.quote(remote_dir + '/swing_leg_run')} 2>&1"
        )
        code, dependency_output = self._run(unpack_script, timeout=30)
        self._append_log(
            "[部署-debug] ZIP已上传并解压；远端检查:\n" + dependency_output
        )
        if code != 0 or "not found" in dependency_output.lower():
            raise RobotError(
                "程序已上传并解压，但动态库检查未通过:\n" + dependency_output
            )
        code, dependency_output = self._run(
            f"cd -- {shlex.quote(remote_dir)} && "
            "env LD_LIBRARY_PATH=/opt/robot/lib ldd ./swing_leg_run 2>&1",
            timeout=20,
        )
        if code != 0 or "not found" in dependency_output.lower():
            raise RobotError(f"程序已上传，但动态库检查未通过:\n{dependency_output}")
        self._deployed_dir = remote_dir
        self._append_log(f"[部署] 已上传 ZIP、解压并准备运行目录: {remote_dir}")
        return {"remote_dir": remote_dir, "dependencies": dependency_output}

    def start_vendor_motion(
        self,
        remote_dir: str,
        legs: list[int] | tuple[int, ...],
        sudo_password: str,
        motion_seconds: float = 40.0,
        vendor_parameters: dict[str, Any] | None = None,
        joints: list[int] | tuple[int, ...] | None = None,
        hard_fused_joints: (
            list[tuple[int, int]] | tuple[tuple[int, int], ...]
        ) = (),
        inspection_schedule: str | None = None,
        stage_expected_mask: int | None = None,
        cancel_event: threading.Event | None = None,
    ) -> None:
        """Run the field-verified independent-joint package from a temp copy."""
        remote_dir = _remote_dir(remote_dir)
        selected_legs = tuple(sorted(set(int(leg) for leg in legs)))
        selected_joints = tuple(sorted(set(int(joint) for joint in (joints or ()))))
        fused_joints = normalise_hard_fused_joints(hard_fused_joints)
        hard_fuse_mask = build_hard_fuse_mask(fused_joints)
        normalized_inspection_schedule, inspection_masks, inspection_seconds = (
            normalise_inspection_schedule(inspection_schedule)
        )
        if stage_expected_mask is None:
            normalized_stage_mask = 0
        else:
            if isinstance(stage_expected_mask, bool):
                raise RobotError("阶段关节掩码必须是1～0xFFFF的整数")
            try:
                normalized_stage_mask = int(stage_expected_mask)
            except (TypeError, ValueError) as exc:
                raise RobotError("阶段关节掩码必须是1～0xFFFF的整数") from exc
            if not 1 <= normalized_stage_mask <= 0xFFFF:
                raise RobotError("阶段关节掩码必须在1～0xFFFF之间")
        if normalized_inspection_schedule and normalized_stage_mask:
            raise RobotError("单进程动态计划与逐阶段独立进程模式不能同时启用")
        if normalized_inspection_schedule and (
            selected_legs != (1, 2, 3, 4)
            or selected_joints != (1, 2, 3, 4)
        ):
            raise RobotError("一键检测必须由程序自动启用四腿16关节，禁止使用局部选择")
        legs_mask, joint_switches = build_mxx5_joint_switches(
            selected_legs,
            selected_joints,
            fused_joints,
        )
        enabled_count = sum(joint_switches.values())
        enabled_axis_mask = 0
        for leg in range(1, 5):
            for joint, joint_name in enumerate(MXX5_JOINT_KEYS, start=1):
                if joint_switches[f"enable_leg{leg}_{joint_name}"]:
                    enabled_axis_mask |= 1 << ((leg - 1) * 4 + joint - 1)
        if normalized_stage_mask and normalized_stage_mask != enabled_axis_mask:
            raise RobotError(
                "阶段关节掩码与本次临时INI启用项不一致："
                f"expected=0x{normalized_stage_mask:04X} "
                f"ini=0x{enabled_axis_mask:04X}"
            )
        if selected_legs and selected_joints and enabled_count == 0:
            raise RobotError(
                "当前请求的关节全部处于硬熔断状态，没有可运行关节"
            )
        if self.running:
            raise RobotError("测试已经在运行")
        # A standard-service image may still be restoring feedback services
        # after the owned vendor process has exited. Never probe/start the next
        # stage against that transient topology.
        previous_reader_deadline = time.monotonic() + 55.0
        while not self._vendor_reader_done.wait(0.05):
            if cancel_event is not None and cancel_event.is_set():
                raise RobotError("检测已取消；未启动下一阶段控制进程")
            if time.monotonic() >= previous_reader_deadline:
                raise RobotError(
                    "上一阶段控制进程已结束，但日志/标准服务在55秒内未完全收尾，"
                    "拒绝启动新控制进程"
                )
        with self._lock:
            previous_restore_error = self._vendor_service_restore_error
        if previous_restore_error:
            raise RobotError(
                "上一轮控制进程已退出，但标准服务自动恢复失败："
                + previous_restore_error
                + "。请先恢复服务或重新连接，再启动下一阶段。"
            )
        topology = self.inspect_runtime_service_topology()
        if not topology.motion_allowed:
            raise RobotError(
                topology.operator_summary()
                + "；motion_master.service="
                + topology.motion_master_load_state
                + "，robot_server.service="
                + topology.robot_server_load_state
            )
        if topology.active_vendor_pids:
            raise RobotError(
                "检测到不属于本连接的 swing_leg_run 正在运行（PID "
                + ",".join(map(str, topology.active_vendor_pids))
                + "）；本程序不会抢占或发送信号，请先在原终端正常停止"
            )
        # Deliberately unused: the vendor process must not stop merely because
        # a PC-side timer elapsed.
        _ = motion_seconds
        parameters = vendor_parameters or {}
        device_model = str(
            parameters.get("device_model", DEVICE_MODEL_CD1)
        ).strip().upper()
        if device_model not in SUPPORTED_DEVICE_MODELS:
            raise RobotError(f"不支持的设备模式：{device_model}")
        runtime_defaults = (
            self._runtime_parameter_defaults
            if device_model == DEVICE_MODEL_CD1
            else M20S_PARAMETER_DEFAULTS
        )

        def ini_number(name: str, default: float, minimum: float, maximum: float) -> float:
            try:
                value = float(parameters.get(name, default))
            except (TypeError, ValueError) as exc:
                raise RobotError(f"厂家 INI 参数 {name} 必须是数字") from exc
            if not math.isfinite(value) or not minimum <= value <= maximum:
                raise RobotError(
                    f"厂家 INI 参数 {name} 必须在 {minimum:g} 到 {maximum:g} 之间"
                )
            return value

        ini_values = {
            "kp_hipx": ini_number(
                "kp_hipx", runtime_defaults["kp_hipx"], 0.0, 2000.0
            ),
            "kd_hipx": ini_number(
                "kd_hipx", runtime_defaults["kd_hipx"], 0.0, 500.0
            ),
            "kp_hipy": ini_number(
                "kp_hipy", runtime_defaults["kp_hipy"], 0.0, 2000.0
            ),
            "kd_hipy": ini_number(
                "kd_hipy", runtime_defaults["kd_hipy"], 0.0, 500.0
            ),
            "kp_knee": ini_number(
                "kp_knee", runtime_defaults["kp_knee"], 0.0, 2000.0
            ),
            "kd_knee": ini_number(
                "kd_knee", runtime_defaults["kd_knee"], 0.0, 500.0
            ),
            "kp_foot": ini_number(
                "kp_foot", runtime_defaults["kp_foot"], 0.0, 2000.0
            ),
            "kd_foot": ini_number(
                "kd_foot", runtime_defaults["kd_foot"], 0.0, 500.0
            ),
            "kp": ini_number(
                "kp", runtime_defaults["kp"], 0.0, 2000.0
            ),
            "kd": ini_number(
                "kd", runtime_defaults["kd"], 0.0, 500.0
            ),
            "kp1": ini_number(
                "kp1", runtime_defaults["kp1"], 0.0, 2000.0
            ),
            "kd1": ini_number(
                "kd1", runtime_defaults["kd1"], 0.0, 500.0
            ),
            "swing_frequency": ini_number(
                "swing_frequency",
                runtime_defaults["swing_frequency"],
                0.01,
                5.0,
            ),
        }
        for index in range(4):
            for prefix, minimum, maximum in (
                ("amplitude", 0.0, 6.3),
                ("offset", -12.6, 12.6),
                ("phase", -12.6, 12.6),
            ):
                name = f"{prefix}{index}"
                ini_values[name] = ini_number(
                    name, runtime_defaults[name], minimum, maximum
                )

        runtime_source_dir = _remote_dir(
            str(parameters.get("mxx5_runtime_dir", MXX5_REMOTE_RUNTIME_DIR))
        )
        if self._deployed_dir != runtime_source_dir:
            raise RobotError("请先完成本次连接的 /home/user/7 运行包同步")
        self._append_log(
            "[启动] " + topology.operator_summary() + "；启动本次Runtime7实例。"
        )
        source_binary = f"{runtime_source_dir}/swing_leg_run"
        source_ini = f"{runtime_source_dir}/swing_leg_run.ini"
        source_temperature_tap = (
            f"{runtime_source_dir}/{TEMPERATURE_TAP_LIBRARY_NAME}"
        )
        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        set_commands = [
            f"set_key {shlex.quote(name)} {shlex.quote(f'{value:.6g}')}"
            for name, value in ini_values.items()
        ]
        set_commands.append(f"set_key enable_legs_mask 0x{legs_mask:X}")
        set_commands.extend(
            f"set_key {shlex.quote(name)} {value}"
            for name, value in joint_switches.items()
        )
        exact_switch_checks = "; ".join(
            f"grep -qx {shlex.quote(f'{name}={value}')} \"$config\""
            for name, value in joint_switches.items()
        )
        selected_joint_names = ",".join(
            MXX5_JOINT_KEYS[joint - 1] for joint in selected_joints
        )
        fused_joint_names = ",".join(
            f"L{leg}J{joint}" for leg, joint in fused_joints
        ) or "none"
        fuse_ready_marker = (
            f"CD1_HARD_FUSE_READY mask=0x{hard_fuse_mask:04X} "
            "mode=passive_zero_gain_control1"
        )
        inspection_ready_marker = (
            f"CD1_INSPECTION_READY count={len(inspection_masks)} "
            f"total_seconds={inspection_seconds} mode=frame_mask"
        )
        stage_ready_marker = (
            f"CD1_STAGE_READY mask=0x{normalized_stage_mask:04X} "
            "mode=process_per_stage"
        )
        inspection_probe_environment = (
            "CD1_INSPECTION_SCHEDULE="
            + shlex.quote(normalized_inspection_schedule)
            + " "
            if normalized_inspection_schedule
            else ""
        )
        inspection_probe_check = (
            f"printf '%s\\n' \"$fuse_probe\" | grep -qx "
            f"{shlex.quote(inspection_ready_marker)}; "
            if normalized_inspection_schedule
            else ""
        )
        stage_probe_environment = (
            f"CD1_STAGE_EXPECTED_MASK=0x{normalized_stage_mask:04X} "
            if normalized_stage_mask
            else ""
        )
        stage_probe_check = (
            f"printf '%s\\n' \"$fuse_probe\" | grep -qx "
            f"{shlex.quote(stage_ready_marker)}; "
            if normalized_stage_mask
            else ""
        )
        if normalized_stage_mask:
            vendor_launch = (
                "stdbuf -oL -eL env LD_LIBRARY_PATH=/opt/robot/lib "
                f"CD1_HARD_FUSE_MASK=0x{hard_fuse_mask:04X} "
                f"CD1_STAGE_EXPECTED_MASK=0x{normalized_stage_mask:04X} "
                "CD1_FEEDBACK_BROKER_PRIMARY=1 "
                f"LD_PRELOAD=./{TEMPERATURE_TAP_LIBRARY_NAME} ./swing_leg_run"
            )
            remote_root_shell = "sh"
        elif normalized_inspection_schedule:
            vendor_launch = (
                "set -o pipefail; "
                "inspection_gate=\"$run_tmp_dir/inspection.started\"; "
                "rm -f -- \"$inspection_gate\"; "
                "stdbuf -oL -eL env LD_LIBRARY_PATH=/opt/robot/lib "
                f"CD1_HARD_FUSE_MASK=0x{hard_fuse_mask:04X} "
                "CD1_FEEDBACK_BROKER_PRIMARY=1 "
                f"CD1_INSPECTION_SCHEDULE={shlex.quote(normalized_inspection_schedule)} "
                "CD1_INSPECTION_GATE_FILE=\"$inspection_gate\" "
                f"LD_PRELOAD=./{TEMPERATURE_TAP_LIBRARY_NAME} ./swing_leg_run 2>&1 | "
                "while IFS= read -r line; do "
                "printf '%s\\n' \"$line\"; "
                "case \"$line\" in "
                "*'后测试开始'*) ;; "
                "*'测试开始'*) : >\"$inspection_gate\" ;; "
                "esac; done"
            )
            remote_root_shell = "bash"
        else:
            vendor_launch = (
                "stdbuf -oL -eL env LD_LIBRARY_PATH=/opt/robot/lib "
                f"CD1_HARD_FUSE_MASK=0x{hard_fuse_mask:04X} "
                "CD1_FEEDBACK_BROKER_PRIMARY=1 "
                f"LD_PRELOAD=./{TEMPERATURE_TAP_LIBRARY_NAME} ./swing_leg_run"
            )
            remote_root_shell = "sh"
        root_script = (
            "set -eu; "
            # Close the small probe-to-launch race without killing or
            # reclaiming anything. Zombies do not own ECAN and are ignored.
            "active_vendor=0; "
            "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
            "state=$(ps -o stat= -p \"$pid\" 2>/dev/null | awk '{print $1}'); "
            "case \"$state\" in ''|Z*) continue;; *) active_vendor=1; "
            "printf 'CD1_ACTIVE_VENDOR pid=%s state=%s\\n' \"$pid\" \"$state\";; esac; "
            "done; "
            "test \"$active_vendor\" = 0 || exit 45; "
            f"src_dir={shlex.quote(runtime_source_dir)}; "
            f"test -x {shlex.quote(source_binary)} || "
            "{ echo 'MXX5_BINARY_MISSING'; exit 42; }; "
            f"test -r {shlex.quote(source_ini)} || "
            "{ echo 'MXX5_INI_MISSING'; exit 43; }; "
            f"test -r {shlex.quote(source_temperature_tap)} || "
            "{ echo 'CD1_TEMPERATURE_TAP_MISSING'; exit 44; }; "
            "run_tmp_dir=$(mktemp -d /tmp/cd1-runtime7.XXXXXX); "
            "cleanup() { rm -rf -- \"$run_tmp_dir\"; }; "
            # Ctrl+C is delivered to the whole PTY foreground process group,
            # including this wrapper shell.  Handle INT explicitly so its
            # per-run /tmp copy is removed even when the vendor program is
            # stopped through the GUI's literal Ctrl+C.
            "trap cleanup EXIT HUP INT TERM; "
            "cp -a -- \"$src_dir/swing_leg_run\" \"$src_dir/swing_leg_run.ini\" "
            f"\"$src_dir/{TEMPERATURE_TAP_LIBRARY_NAME}\" \"$run_tmp_dir/\"; "
            "chmod 0755 \"$run_tmp_dir/swing_leg_run\"; "
            "config=\"$run_tmp_dir/swing_leg_run.ini\"; "
            "set_key() { key=$1; value=$2; if grep -Eq \"^[[:space:]]*${key}[[:space:]]*=\" \"$config\"; then sed -i -E \"s|^[[:space:]]*${key}[[:space:]]*=.*|${key}=${value}|\" \"$config\"; else printf '%s=%s\\n' \"$key\" \"$value\" >>\"$config\"; fi; }; "
            "sed -i -E 's/^[[:space:]]*enable_legs[[:space:]]*=/# enable_legs=/' \"$config\"; "
            + "; ".join(set_commands)
            + "; "
            "test \"$(grep -Ec '^enable_leg[1-4]_(hipx|hipy|knee|foot)=[01]$' \"$config\")\" -eq 16; "
            f"test \"$(grep -Ec '^enable_leg[1-4]_(hipx|hipy|knee|foot)=1$' \"$config\")\" -eq {enabled_count}; "
            f"{exact_switch_checks}; "
            f"grep -qx 'enable_legs_mask=0x{legs_mask:X}' \"$config\"; "
            "printf 'MXX5_CONFIG '; grep '^enable_legs_mask=' \"$config\"; "
            "grep -E '^enable_leg[1-4]_(hipx|hipy|knee|foot)=1$' \"$config\" || true; "
            f"fuse_probe=$(env {inspection_probe_environment}{stage_probe_environment}"
            f"CD1_HARD_FUSE_MASK=0x{hard_fuse_mask:04X} "
            f"LD_PRELOAD=\"$run_tmp_dir/{TEMPERATURE_TAP_LIBRARY_NAME}\" "
            "/bin/true 2>&1); "
            "printf '%s\\n' \"$fuse_probe\"; "
            f"printf '%s\\n' \"$fuse_probe\" | grep -qx {shlex.quote(fuse_ready_marker)}; "
            f"{inspection_probe_check}"
            f"{stage_probe_check}"
            "cd -- \"$run_tmp_dir\"; "
            f"{vendor_launch}"
        )
        command = "sh -lc " + shlex.quote(
            f"exec {sudo_runner} {remote_root_shell} -c {shlex.quote(root_script)}"
        )
        channel = self._transport().open_session(timeout=15)
        # A real PTY is mandatory: byte 0x03 must be interpreted by the same
        # terminal driver exactly like Ctrl+C in MobaXterm.  Do not replace
        # this with kill/pkill or an independent SSH command.
        channel.get_pty(term="xterm", width=160, height=48)
        channel.exec_command(command)
        if sudo_password:
            channel.sendall((sudo_password + "\n").encode("utf-8"))
        with self._lock:
            self._run_channel = channel
            self._running = True
            self._run_exit_code = None
            self._vendor_run_started_monotonic = time.monotonic()
            self._vendor_test_started_seen = False
            self._vendor_countdown_seen = False
            self._vendor_hard_fuse_expected_mask = hard_fuse_mask
            self._vendor_hard_fuse_frame_seen = False
            self._vendor_hard_fuse_event.clear()
            self._inspection_expected_masks = inspection_masks
            self._inspection_phase_index = 0
            self._inspection_complete_seen = False
            self._inspection_violation = ""
            self._inspection_frame_event.clear()
            self._stage_expected_mask = normalized_stage_mask
            self._stage_frame_event.clear()
            self._stage_last_heartbeat_monotonic = None
            self._stage_heartbeat_frames = 0
            self._stage_violation = ""
            self._exclusive_control = False
            self._vendor_startup_event.clear()
            self._vendor_reader_done.clear()
            self._vendor_process_exit_monotonic_ns = None
            self._vendor_service_restore_error = ""
        self._stop_requested.clear()
        self._append_log(
            f"[运行] {device_model}模式 MXX5独立关节程序：腿 "
            f"{','.join(map(str, selected_legs)) or '无'}；"
            f"掩码=0x{legs_mask:X}；关节={selected_joint_names}；"
            f"启用开关数={enabled_count}；频率={ini_values['swing_frequency']:g}Hz；"
            f"硬熔断=0x{hard_fuse_mask:04X}({fused_joint_names})；"
            + (
                f"一键检测阶段={len(inspection_masks)}，计划={inspection_seconds}秒；"
                if inspection_masks
                else ""
            )
            + (
                f"独立进程阶段掩码=0x{normalized_stage_mask:04X}；"
                if normalized_stage_mask
                else ""
            )
            +
            "源INI保持不变；停止只向当前PTY发送真实Ctrl+C（0x03）"
        )
        reader = threading.Thread(
            target=self._read_vendor_output,
            args=(channel, topology.mode, sudo_password),
            daemon=True,
        )
        reader.start()

        def wait_for_event(event: threading.Event, timeout_seconds: float) -> bool:
            deadline = time.monotonic() + timeout_seconds
            while True:
                if event.wait(0.05):
                    return True
                if cancel_event is not None and cancel_event.is_set():
                    self._stop_requested.set()
                    try:
                        channel.sendall(b"\x03")
                    except Exception:
                        pass
                    raise RobotError("检测已取消；已向当前阶段PTY发送Ctrl+C")
                with self._lock:
                    if not self._running:
                        return False
                if time.monotonic() >= deadline:
                    return False

        if hard_fuse_mask and not wait_for_event(self._vendor_hard_fuse_event, 12.0):
            self._stop_requested.set()
            try:
                channel.sendall(b"\x03")
            except Exception:
                pass
            raise RobotError(
                "硬熔断旁路未确认首个关节命令帧已改写；已向本次PTY发送Ctrl+C，"
                "拒绝继续运行"
            )

        # Wait for the usual five-second countdown and exact marker, but never
        # kill a live process merely because vendor stdout is delayed. The
        # explicit Stop button remains the only software stop for a live run.
        wait_for_event(self._vendor_startup_event, 12.0)
        with self._lock:
            test_started = self._vendor_test_started_seen
            countdown_seen = self._vendor_countdown_seen
            still_running = self._running
            exit_code = self._run_exit_code
        if not still_running:
            if self._stop_requested.is_set():
                return
            raise RobotError(
                "厂家程序启动后立即退出，未形成持续运动循环；"
                f"exit={exit_code}。"
            )
        if normalized_stage_mask and not test_started:
            self._stop_requested.set()
            try:
                channel.sendall(b"\x03")
            except Exception:
                pass
            raise RobotError(
                "当前阶段在12秒内未确认厂家‘测试开始’标志；"
                "已向当前PTY发送Ctrl+C，未开始阶段计时"
            )
        if not test_started:
            if countdown_seen:
                self._append_log(
                    f"[联通] 掩码0x{legs_mask:X}已出现5～1秒倒计时；"
                    "程序与总线已进入启动流程。"
                )
            else:
                self._append_log(
                    f"[运行提示] 掩码0x{legs_mask:X}进程仍在运行，但12秒内未见"
                    "倒计时或‘测试开始’标志。保持运行并开放停止按钮。"
                )
        if inspection_masks and not wait_for_event(self._inspection_frame_event, 12.0):
            self._stop_requested.set()
            try:
                channel.sendall(b"\x03")
            except Exception:
                pass
            raise RobotError(
                "一键检测未确认首个动态掩码指令帧；已向本次PTY发送Ctrl+C，拒绝继续"
            )
        if normalized_stage_mask and not wait_for_event(self._stage_frame_event, 12.0):
            self._stop_requested.set()
            try:
                channel.sendall(b"\x03")
            except Exception:
                pass
            raise RobotError(
                "当前阶段未确认首个有效关节指令帧；已向当前PTY发送Ctrl+C，"
                "未开始阶段计时"
            )
        with self._lock:
            inspection_violation = self._inspection_violation
            stage_violation = self._stage_violation
        if inspection_violation:
            raise RobotError(inspection_violation)
        if stage_violation:
            raise RobotError(stage_violation)

    def _vendor_startup_diagnostics(
        self, remote_dir: str, sudo_password: str
    ) -> str:
        """Collect bounded read-only evidence for a vendor startup stall."""
        remote_binary = f"{remote_dir}/swing_leg_run"
        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        script = (
            "set +e; found=0; "
            "for pid in $(pgrep -x swing_leg_run 2>/dev/null); do "
            "exe=$(readlink -f \"/proc/$pid/exe\" 2>/dev/null); "
            f"if test \"$exe\" = {shlex.quote(remote_binary)}; then "
            "found=1; stat=$(ps -o stat= -p \"$pid\" | xargs); "
            "elapsed=$(ps -o etime= -p \"$pid\" | xargs); "
            "wchan=$(cat \"/proc/$pid/wchan\" 2>/dev/null); "
            "printf 'VENDOR_WAIT pid=%s stat=%s etime=%s wchan=%s\\n' "
            "\"$pid\" \"$stat\" \"$elapsed\" \"$wchan\"; fi; done; "
            "test \"$found\" = 1 || echo VENDOR_PROCESS_NOT_FOUND; "
            "if test -r /sys/class/net/eth1/carrier; then "
            "printf 'ETH1 carrier='; cat /sys/class/net/eth1/carrier; fi"
        )
        try:
            code, output = self._run(
                f"exec {sudo_runner} sh -c {shlex.quote(script)}",
                timeout=8,
                stdin_text=(sudo_password + "\n") if sudo_password else "",
            )
        except Exception as exc:
            return f"启动诊断采集失败: {exc}"
        return output.strip() or f"启动诊断无输出，exit={code}"

    def _cd1_feedback_health(self) -> tuple[bool, str]:
        """Read one bounded 16-joint sample without changing robot state."""
        probe = (
            "bash -lc "
            + shlex.quote(
                "set +u; source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true; "
                "sample=$(timeout 7 ros2 topic echo /JOINTS_DATA_10HZ --once "
                "2>/dev/null || true); "
                "joints=$(printf '%s\\n' \"$sample\" | "
                "grep -c '^  - name:' || true); "
                "ok=$(printf '%s\\n' \"$sample\" | "
                "grep -Ec 'status_word:[[:space:]]*1([[:space:]]|$)' || true); "
                "printf 'CD1_FEEDBACK joints=%s status_ok=%s\\n' \"$joints\" \"$ok\"; "
                "test \"$joints\" -eq 16 && test \"$ok\" -eq 16"
            )
        )
        code, output = self._run(probe, timeout=12)
        return code == 0, output

    def _reclaim_stale_vendor_processes(
        self, remote_dir: str, sudo_password: str
    ) -> None:
        """Stop stale copies of this exact vendor binary; ignore zombies."""
        remote_binary = f"{remote_dir}/swing_leg_run"
        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        cleanup = (
            "set -eu; "
            f"expected=$(sha256sum {shlex.quote(remote_binary)} | awk '{{print $1}}'); "
            "unknown=''; reclaimed=0; "
            "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
            "state=$(ps -o stat= -p \"$pid\" 2>/dev/null | awk '{print $1}'); "
            "case \"$state\" in ''|Z*) continue;; esac; "
            "actual=$(sha256sum \"/proc/$pid/exe\" 2>/dev/null | awk '{print $1}'); "
            "if test \"$actual\" = \"$expected\"; then "
            "kill -INT \"$pid\" 2>/dev/null || true; reclaimed=1; "
            "else unknown=\"$unknown $pid:$actual\"; fi; done; "
            "test -z \"$unknown\" || { echo \"UNKNOWN_VENDOR_PROCESS$unknown\"; exit 34; }; "
            "if test \"$reclaimed\" = 1; then sleep 2; fi; "
            "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
            "state=$(ps -o stat= -p \"$pid\" 2>/dev/null | awk '{print $1}'); "
            "case \"$state\" in ''|Z*) continue;; esac; "
            "actual=$(sha256sum \"/proc/$pid/exe\" 2>/dev/null | awk '{print $1}'); "
            "if test \"$actual\" = \"$expected\"; then "
            "kill -TERM \"$pid\" 2>/dev/null || true; fi; done; "
            "sleep 1; "
            "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
            "state=$(ps -o stat= -p \"$pid\" 2>/dev/null | awk '{print $1}'); "
            "case \"$state\" in ''|Z*) continue;; esac; "
            "actual=$(sha256sum \"/proc/$pid/exe\" 2>/dev/null | awk '{print $1}'); "
            "if test \"$actual\" = \"$expected\"; then "
            "kill -KILL \"$pid\" 2>/dev/null || true; fi; done; "
            "sleep 1; "
            "active=0; for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
            "state=$(ps -o stat= -p \"$pid\" 2>/dev/null | awk '{print $1}'); "
            "case \"$state\" in ''|Z*) continue;; *) "
            "active=1; cmd=$(tr '\\000' ' ' <\"/proc/$pid/cmdline\" 2>/dev/null || true); "
            "wchan=$(cat \"/proc/$pid/wchan\" 2>/dev/null || true); "
            "echo \"STILL_ACTIVE pid=$pid state=$state wchan=$wchan cmd=$cmd\";; esac; done; "
            "test \"$active\" = 0 || exit 35; echo STALE_VENDOR_CLEARED"
        )
        command = f"exec {sudo_runner} bash -lc {shlex.quote(cleanup)}"
        code, output = self._run(
            command,
            timeout=15,
            stdin_text=(sudo_password + "\n") if sudo_password else "",
        )
        if code != 0 or "STALE_VENDOR_CLEARED" not in output:
            raise RobotError("无法清理旧厂家进程，未启动新程序：\n" + output)
        if "reclaimed=1" in output:
            self._append_log("[进程] 已清理同版本厂家程序残留。")

    def ensure_cd1_runtime_feedback(self, remote_dir: str, sudo_password: str) -> None:
        """Compatibility no-op: Runtime7 launch has no remote process gate."""
        del remote_dir, sudo_password
        return None
        self._append_log(
            "[启动] 单实例检查通过；未改动服务和网卡，按厂家原始方式直接运行。"
        )

    def _read_vendor_output(
        self,
        channel: paramiko.Channel,
        service_topology_mode: str | None = None,
        sudo_password: str = "",
    ) -> None:
        stdout_pending = b""
        stderr_pending = b""

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                line = raw.decode("utf-8", errors="replace").rstrip("\r")
                if line.startswith("CD1_TEMPERATURE_V1 "):
                    self._append_telemetry(line)
                    continue
                stage_frame_match = _STAGE_FRAME_LINE.fullmatch(line)
                if stage_frame_match:
                    observed_mask = int(stage_frame_match.group(1), 16)
                    violation = ""
                    with self._lock:
                        expected_mask = self._stage_expected_mask
                        if not expected_mask:
                            violation = "收到未请求的独立阶段指令帧标志"
                        elif observed_mask != expected_mask:
                            violation = (
                                "独立阶段指令帧掩码不一致："
                                f"expected=0x{expected_mask:04X} "
                                f"observed=0x{observed_mask:04X}"
                            )
                        else:
                            self._stage_last_heartbeat_monotonic = time.monotonic()
                            self._stage_heartbeat_frames = max(
                                1, self._stage_heartbeat_frames
                            )
                            self._stage_frame_event.set()
                        if violation:
                            self._stage_violation = violation
                    if violation:
                        self._append_log("[阶段闭锁] " + violation)
                        self._stop_requested.set()
                        try:
                            channel.sendall(b"\x03")
                        except Exception:
                            pass
                stage_heartbeat_match = _STAGE_HEARTBEAT_LINE.fullmatch(line)
                if stage_heartbeat_match:
                    observed_mask = int(stage_heartbeat_match.group(1), 16)
                    observed_frames = int(stage_heartbeat_match.group(2))
                    violation = ""
                    with self._lock:
                        expected_mask = self._stage_expected_mask
                        previous_frames = self._stage_heartbeat_frames
                        if not expected_mask:
                            violation = "收到未请求的独立阶段指令心跳"
                        elif observed_mask != expected_mask:
                            violation = (
                                "独立阶段指令心跳掩码不一致："
                                f"expected=0x{expected_mask:04X} "
                                f"observed=0x{observed_mask:04X}"
                            )
                        elif observed_frames < previous_frames:
                            violation = (
                                "独立阶段指令帧计数倒退："
                                f"previous={previous_frames} observed={observed_frames}"
                            )
                        else:
                            self._stage_heartbeat_frames = observed_frames
                            self._stage_last_heartbeat_monotonic = time.monotonic()
                        if violation:
                            self._stage_violation = violation
                    if violation:
                        self._append_log("[阶段闭锁] " + violation)
                        self._stop_requested.set()
                        try:
                            channel.sendall(b"\x03")
                        except Exception:
                            pass
                hard_fuse_match = _HARD_FUSE_FRAME_LINE.fullmatch(line)
                if hard_fuse_match:
                    observed_mask = int(hard_fuse_match.group(1), 16)
                    with self._lock:
                        expected_mask = self._vendor_hard_fuse_expected_mask
                        if observed_mask == expected_mask:
                            self._vendor_hard_fuse_frame_seen = True
                            self._vendor_hard_fuse_event.set()
                    if observed_mask != expected_mask:
                        self._append_log(
                            "[硬熔断] 帧改写掩码与本次请求不一致；"
                            f"expected=0x{expected_mask:04X} "
                            f"observed=0x{observed_mask:04X}，正在闭锁停止"
                        )
                        self._stop_requested.set()
                        try:
                            channel.sendall(b"\x03")
                        except Exception:
                            pass
                inspection_phase_match = _INSPECTION_PHASE_LINE.fullmatch(line)
                if inspection_phase_match:
                    observed_index = int(inspection_phase_match.group(1))
                    observed_count = int(inspection_phase_match.group(2))
                    observed_mask = int(inspection_phase_match.group(3), 16)
                    violation = ""
                    with self._lock:
                        expected_masks = self._inspection_expected_masks
                        expected_index = self._inspection_phase_index + 1
                        if observed_count != len(expected_masks):
                            violation = (
                                "一键检测远端阶段总数不一致："
                                f"expected={len(expected_masks)} observed={observed_count}"
                            )
                        elif observed_index != expected_index:
                            violation = (
                                "一键检测远端阶段顺序不连续："
                                f"expected={expected_index} observed={observed_index}"
                            )
                        elif not 1 <= observed_index <= len(expected_masks):
                            violation = "一键检测远端阶段编号越界"
                        elif observed_mask != expected_masks[observed_index - 1]:
                            violation = (
                                f"一键检测第{observed_index}阶段掩码不一致："
                                f"expected=0x{expected_masks[observed_index - 1]:04X} "
                                f"observed=0x{observed_mask:04X}"
                            )
                        else:
                            self._inspection_phase_index = observed_index
                        if violation:
                            self._inspection_violation = violation
                    if violation:
                        self._append_log("[一键检测] " + violation + "；正在闭锁停止")
                        self._stop_requested.set()
                        try:
                            channel.sendall(b"\x03")
                        except Exception:
                            pass
                if line == _INSPECTION_FRAME_LINE:
                    with self._lock:
                        if self._inspection_expected_masks:
                            self._inspection_frame_event.set()
                inspection_complete_match = _INSPECTION_COMPLETE_LINE.fullmatch(line)
                if inspection_complete_match:
                    observed_count = int(inspection_complete_match.group(1))
                    with self._lock:
                        if (
                            observed_count == len(self._inspection_expected_masks)
                            and self._inspection_phase_index == observed_count
                            and not self._inspection_violation
                        ):
                            self._inspection_complete_seen = True
                        else:
                            self._inspection_violation = (
                                "一键检测完成标记与已执行阶段不一致"
                            )
                if _COUNTDOWN_START_LINE.search(line):
                    with self._lock:
                        self._vendor_countdown_seen = True
                if _is_motion_start_marker(line):
                    with self._lock:
                        self._vendor_test_started_seen = True
                    self._vendor_startup_event.set()
                if "Failed to stop rl_deploy.service" in line:
                    self._append_log(
                        "[厂家提示] rl_deploy.service在当前镜像不存在；"
                        "已知不影响厂家摆腿运行。"
                    )
                else:
                    self._append_log(prefix + line)
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(
                        channel.recv_stderr(65536), stderr_pending, "[stderr] "
                    )
                if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                    break
                time.sleep(0.04)
            if stdout_pending:
                line = stdout_pending.decode("utf-8", errors="replace")
                if line.startswith("CD1_TEMPERATURE_V1 "):
                    self._append_telemetry(line)
                else:
                    self._append_log(line)
            if stderr_pending:
                line = stderr_pending.decode("utf-8", errors="replace")
                if line.startswith("CD1_TEMPERATURE_V1 "):
                    self._append_telemetry(line)
                else:
                    self._append_log("[stderr] " + line)
            code = channel.recv_exit_status()
            with self._lock:
                started_at = self._vendor_run_started_monotonic
                test_started_seen = self._vendor_test_started_seen
            elapsed = time.monotonic() - started_at if started_at is not None else 0.0
            if self._stop_requested.is_set():
                self._append_log(
                    f"[结束] 用户通过停止按钮/SIGINT结束本轮，exit={code}；"
                    "这不是运行失败。"
                )
            elif (
                code == 0
                and test_started_seen
                and elapsed < 8.0
            ):
                self._append_log(
                    "[失败] 厂家程序在测试开始后立即退出，未形成运动循环；"
                    "这不是完成；请检查实时日志中的总线反馈与恢复结果。"
                )
            else:
                self._append_log(f"[运行] CD1 厂家程序 20260804 已退出，exit={code}")
        except Exception as exc:
            code = -1
            self._append_log(f"[运行] CD1 厂家程序 20260804 日志通道中断: {exc}")
        finally:
            try:
                channel.close()
            except Exception as exc:
                self._append_log(f"[运行] 厂家PTY本地关闭异常，继续执行服务收尾: {exc}")
            with self._lock:
                if self._run_channel is channel:
                    self._run_channel = None
                self._run_exit_code = code
                self._running = False
                self._vendor_process_exit_monotonic_ns = time.monotonic_ns()
            self._vendor_startup_event.set()
            self._stop_requested.set()
            try:
                if service_topology_mode == SERVICE_TOPOLOGY_STANDARD:
                    self._append_log(
                        "[恢复] 标准服务镜像的控制进程已退出；"
                        "正在自动恢复motion_master/robot_server"
                    )
                    self.restore_services(sudo_password)
                    self._append_log(
                        "[恢复] 标准服务镜像已恢复；可安全进入下一阶段"
                    )
                elif service_topology_mode == SERVICE_TOPOLOGY_RUNTIME7_DIRECT:
                    self._append_log(
                        "[恢复] Runtime7直连镜像不存在旧服务；"
                        "已按兼容路径跳过恢复"
                    )
            except Exception as exc:
                with self._lock:
                    self._vendor_service_restore_error = str(exc)
                self._append_log(f"[恢复] 标准服务自动恢复失败: {exc}")
            finally:
                self._vendor_reader_done.set()

    def stop_vendor_motion(self, remote_dir: str, sudo_password: str) -> str:
        with self._vendor_stop_lock:
            del sudo_password
            _remote_dir(remote_dir)
            # This is not a remote signal command.  It writes the literal
            # terminal control byte generated by Ctrl+C to the exact PTY that
            # started the vendor program.  Serializing the whole operation
            # prevents two GUI callbacks from writing duplicate stop bytes.
            with self._lock:
                channel = self._run_channel
                running = self._running
            if not running or channel is None or channel.closed:
                raise RobotError("当前没有可接收Ctrl+C的厂家运行终端")
            self._stop_requested.set()
            try:
                channel.sendall(b"\x03")
            except Exception as exc:
                self._stop_requested.clear()
                raise RobotError(
                    "运行终端已断开，无法发送真实Ctrl+C；请立即使用实体急停"
                ) from exc
            self._append_log("[停止] 已向本次厂家PTY发送真实Ctrl+C（0x03）")
            process_deadline = time.monotonic() + 5.0
            while time.monotonic() < process_deadline:
                with self._lock:
                    process_exited = not self._running
                if process_exited:
                    break
                time.sleep(0.05)
            else:
                raise RobotError(
                    "厂家程序在5秒内未确认Ctrl+C退出；未执行任何其他软件停止命令，"
                    "请立即使用实体急停"
                )
            # Process stop is confirmed. On standard images also wait for the
            # bounded service recovery before allowing a new stage/disconnect.
            cleanup_deadline = time.monotonic() + 50.0
            while not self._vendor_reader_done.wait(0.05):
                if time.monotonic() >= cleanup_deadline:
                    self._append_log(
                        "[恢复] 控制进程停止已确认，但标准服务恢复收尾50秒内未完成；"
                        "不影响Ctrl+C确认，但禁止立即开始下一阶段"
                    )
                    break
            return "VENDOR_CTRL_C_ACKNOWLEDGED"

    def start(
        self,
        remote_dir: str,
        sudo_password: str,
        _safety_phrase: str,
        motion_seconds: float = 8.0,
    ) -> None:
        raise RobotError(
            "legacy vendor start is disabled; use the CompatibilityProfile-"
            "gated reference runtime"
        )
        remote_dir = _remote_dir(remote_dir)
        if self.running:
            raise RobotError("测试已经在运行")
        if self._deployed_dir != remote_dir:
            raise RobotError("请先完成本次连接的程序部署")
        try:
            motion_seconds = float(motion_seconds)
        except (TypeError, ValueError) as exc:
            raise RobotError("自动停止时间必须是数字") from exc
        if not 1.0 <= motion_seconds <= 30.0:
            raise RobotError("自动停止时间必须在 1 到 30 秒之间")

        required = " ".join(CD1_REQUIRED_SERVICES)
        code, output = self._run(
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            f"for service in {required}; do "
            "test \"$(systemctl is-active \"$service\")\" = active || exit 12; done; "
            "echo START_PRECHECK_OK",
            timeout=12,
        )
        if code != 0:
            raise RobotError(
                "启动保护检查未通过：必须没有遗留 swing_leg_run，且 motion_master/robot_server 均为 active。\n"
                + output
            )

        sudo_runner = "sudo -S -p ''" if sudo_password else "sudo -n"
        root_script = (
            f"set -e; cd -- {shlex.quote(remote_dir)}; "
            "printf '%s\\n' \"$$\" > .swing_leg_run.pid; "
            "exec stdbuf -oL -eL ./swing_leg_run"
        )
        script = f"exec {sudo_runner} sh -c {shlex.quote(root_script)}"
        command = "sh -lc " + shlex.quote(script)
        channel = self._transport().open_session(timeout=15)
        channel.exec_command(command)
        if sudo_password:
            channel.sendall((sudo_password + "\n").encode("utf-8"))
        channel.shutdown_write()
        with self._lock:
            self._run_channel = channel
            self._running = True
            self._run_exit_code = None
            self._exclusive_control = False
        self._exclusive_ready.clear()
        self._stop_requested.clear()
        self._append_log("[运行] 大包已启动，等待 5 秒倒计时和“测试开始”标记")
        threading.Thread(
            target=self._read_run_output,
            args=(channel, remote_dir, sudo_password, motion_seconds),
            daemon=True,
        ).start()
        threading.Thread(
            target=self._bootstrap_watchdog,
            args=(remote_dir, sudo_password),
            daemon=True,
        ).start()

    def _bootstrap_watchdog(self, remote_dir: str, sudo_password: str) -> None:
        if self._exclusive_ready.wait(12.0) or self._stop_requested.is_set():
            return
        with self._lock:
            running = self._running
        if not running:
            return
        self._append_log("[保护] 12 秒内未进入测试阶段，自动终止大包")
        try:
            self.stop(remote_dir, sudo_password)
        except Exception as exc:
            self._append_log(f"[保护] 启动超时停止失败: {exc}")

    def _enter_exclusive_control(
        self,
        remote_dir: str,
        sudo_password: str,
        motion_seconds: float,
    ) -> None:
        with self._lock:
            if self._exclusive_control or not self._running:
                return
        sudo_validate = "sudo -S -p '' -v" if sudo_password else "sudo -n -v"
        script = (
            f"set -e; {sudo_validate}; "
            "sudo -n systemctl stop motion_master.service; "
            "test \"$(systemctl is-active motion_master.service)\" = inactive; "
            "test \"$(systemctl is-active robot_server.service)\" = active; "
            "echo EXCLUSIVE_CONTROL_READY"
        )
        code, output = self._run(
            script,
            timeout=25,
            stdin_text=(sudo_password + "\n") if sudo_password else "",
        )
        if code != 0:
            raise RobotError("无法切换为单一控制源，已拒绝继续动作：" + output)
        with self._lock:
            self._exclusive_control = True
        self._exclusive_ready.set()
        self._append_log(f"[保护] {output}；{motion_seconds:g} 秒后自动停止")
        threading.Thread(
            target=self._motion_watchdog,
            args=(remote_dir, sudo_password, motion_seconds),
            daemon=True,
        ).start()

    def _motion_watchdog(
        self,
        remote_dir: str,
        sudo_password: str,
        motion_seconds: float,
    ) -> None:
        if self._stop_requested.wait(motion_seconds):
            return
        self._append_log(f"[保护] 已达到 {motion_seconds:g} 秒运行上限，自动停止")
        try:
            self.stop(remote_dir, sudo_password)
        except Exception as exc:
            self._append_log(f"[保护] 自动停止失败: {exc}")

    def _read_run_output(
        self,
        channel: paramiko.Channel,
        remote_dir: str,
        sudo_password: str,
        motion_seconds: float,
    ) -> None:
        stdout_pending = b""
        stderr_pending = b""
        marker_handled = False

        def consume(data: bytes, pending: bytes, prefix: str = "") -> bytes:
            nonlocal marker_handled
            merged = pending + data
            lines = merged.split(b"\n")
            for raw in lines[:-1]:
                line = raw.decode("utf-8", errors="replace").rstrip("\r")
                self._append_log(prefix + line)
                if not prefix and not marker_handled and _is_motion_start_marker(line):
                    marker_handled = True
                    try:
                        self._enter_exclusive_control(
                            remote_dir, sudo_password, motion_seconds
                        )
                    except Exception as exc:
                        self._append_log(f"[保护] {exc}")
                        self.stop(remote_dir, sudo_password)
            return lines[-1]

        try:
            while True:
                if channel.recv_ready():
                    stdout_pending = consume(channel.recv(65536), stdout_pending)
                if channel.recv_stderr_ready():
                    stderr_pending = consume(channel.recv_stderr(65536), stderr_pending, "[stderr] ")
                if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                    break
                time.sleep(0.04)
            if stdout_pending:
                self._append_log(stdout_pending.decode("utf-8", errors="replace"))
            if stderr_pending:
                self._append_log("[stderr] " + stderr_pending.decode("utf-8", errors="replace"))
            code = channel.recv_exit_status()
            self._append_log(f"[运行] 测试程序已退出，exit={code}")
        except Exception as exc:
            code = -1
            self._append_log(f"[运行] 日志通道中断: {exc}")
        finally:
            self._stop_requested.set()
            channel.close()
            restore_needed = False
            with self._lock:
                if self._run_channel is channel:
                    self._run_channel = None
                self._run_exit_code = code
                restore_needed = self._exclusive_control
            if restore_needed:
                try:
                    self.restore_services(sudo_password)
                    self._append_log("[保护] 测试结束后已自动恢复机器人系统服务")
                except Exception as exc:
                    self._append_log(f"[保护] 自动恢复服务失败: {exc}")
            with self._lock:
                self._running = False
                self._exclusive_control = False
            self._exclusive_ready.clear()

    def stop(
        self,
        remote_dir: str,
        sudo_password: str,
    ) -> str:
        # Wake a multi-hour reference adapter first.  Its active segment has a
        # unique cancellation token and exact runner handle; it must never fall
        # through to the generic process-name cleanup used by legacy routes.
        self.request_reference_runtime_cancel()
        remote_dir = _remote_dir(remote_dir)
        with self._lock:
            reference_running = self._reference_runtime_running
            route_owned_segment = bool(
                self._running
                and self._run_channel is not None
                and re.fullmatch(
                    r"/tmp/cd1_factory_reference\.[0-9a-f]{32}\.cancel",
                    self._factory_reference_cancel_path,
                )
            )
        if reference_running or route_owned_segment:
            return self.stop_reference_factory_segment(
                remote_dir, sudo_password
            )
        # Never scan or signal by process name.  A sender without this
        # connection's random cancellation token may belong to another page or
        # operator.  Lack of ownership evidence is therefore a hard local
        # refusal and performs zero remote I/O.
        raise RobotError(
            "no route-owned active segment; broad process-name cleanup is disabled"
        )

    def restore_services(self, sudo_password: str) -> str:
        # The vendor reader deliberately stays busy while it performs its own
        # standard-service recovery. Only a still-running motion process is a
        # reason to reject the restore operation.
        with self._lock:
            motion_process_running = self._running
        if motion_process_running and not self._stop_requested.is_set():
            raise RobotError("测试仍在运行，不能手动恢复控制服务")
        topology = self.inspect_runtime_service_topology()
        if topology.mode == SERVICE_TOPOLOGY_RUNTIME7_DIRECT:
            message = "RUNTIME7_DIRECT_NO_SERVICES_TO_RESTORE"
            with self._lock:
                self._vendor_service_restore_error = ""
            self._append_log("[恢复] Runtime7直连镜像没有旧控制服务，无需恢复")
            return message
        if topology.mode != SERVICE_TOPOLOGY_STANDARD:
            raise RobotError(topology.operator_summary())
        sudo_validate = "sudo -S -p '' -v" if sudo_password else "sudo -n -v"
        start_services = " ".join(
            f"sudo -n systemctl start {service};" for service in CD1_RESTORE_SERVICES
        )
        service_names = " ".join(CD1_RESTORE_SERVICES)
        script = (
            f"set -e; {sudo_validate}; "
            f"{start_services} "
            "i=0; while test -z \"$(pgrep -x motion_master 2>/dev/null)\" && test $i -lt 25; do "
            "sleep 1; i=$((i+1)); done; "
            "test -n \"$(pgrep -x motion_master 2>/dev/null)\"; "
            f"systemctl is-active {service_names}"
        )
        code, output = self._run(script, timeout=35, stdin_text=(sudo_password + "\n") if sudo_password else "")
        if code != 0:
            raise RobotError(output or "恢复机器人服务失败")
        with self._lock:
            self._vendor_service_restore_error = ""
        self._append_log(f"[恢复] {output}")
        return output

    def inspect_runtime_service_topology(self) -> RuntimeServiceTopology:
        """Inspect unit existence and active vendor owners without mutation."""

        unit_names = " ".join(CD1_REQUIRED_SERVICES)
        script = (
            "set +e; "
            "if ! command -v systemctl >/dev/null 2>&1; then "
            "echo 'CD1_SERVICE_PROBE_ERROR reason=systemctl_missing'; "
            "else "
            f"for unit in {unit_names}; do "
            "load=$(systemctl show \"$unit\" -p LoadState --value 2>/dev/null); "
            "active=$(systemctl show \"$unit\" -p ActiveState --value 2>/dev/null); "
            "test -n \"$load\" || load=unknown; "
            "test -n \"$active\" || active=unknown; "
            "printf 'CD1_SERVICE_UNIT unit=%s load=%s active=%s\\n' "
            "\"$unit\" \"$load\" \"$active\"; done; fi; "
            "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
            "state=$(ps -o stat= -p \"$pid\" 2>/dev/null | awk '{print $1}'); "
            "case \"$state\" in ''|Z*) continue;; *) "
            "printf 'CD1_VENDOR_PROCESS pid=%s state=%s\\n' \"$pid\" \"$state\";; esac; "
            "done; exit 0"
        )
        code, output = self._run(script, timeout=10)
        states: dict[str, tuple[str, str]] = {}
        vendor_pids: list[int] = []
        for raw_line in output.splitlines():
            line = raw_line.strip()
            unit_match = re.fullmatch(
                r"CD1_SERVICE_UNIT unit=(\S+) load=(\S+) active=(\S+)",
                line,
            )
            if unit_match:
                states[unit_match.group(1)] = (
                    unit_match.group(2).lower(),
                    unit_match.group(3).lower(),
                )
                continue
            process_match = re.fullmatch(
                r"CD1_VENDOR_PROCESS pid=(\d+) state=(\S+)", line
            )
            if process_match:
                vendor_pids.append(int(process_match.group(1)))

        motion_load, motion_active = states.get(
            "motion_master.service", ("unknown", "unknown")
        )
        robot_load, robot_active = states.get(
            "robot_server.service", ("unknown", "unknown")
        )
        motion_exists = motion_load not in {"not-found", "unknown", ""}
        robot_exists = robot_load not in {"not-found", "unknown", ""}
        if motion_exists and robot_exists:
            mode = SERVICE_TOPOLOGY_STANDARD
        elif motion_load == "not-found" and robot_load == "not-found":
            mode = SERVICE_TOPOLOGY_RUNTIME7_DIRECT
        elif "unknown" in {motion_load, robot_load} or code != 0:
            mode = SERVICE_TOPOLOGY_UNKNOWN
        else:
            mode = SERVICE_TOPOLOGY_MIXED
        topology = RuntimeServiceTopology(
            mode=mode,
            motion_master_load_state=motion_load,
            robot_server_load_state=robot_load,
            motion_master_active_state=motion_active,
            robot_server_active_state=robot_active,
            active_vendor_pids=tuple(sorted(set(vendor_pids))),
            probe_detail=" ".join(output.split())[:2000],
        )
        with self._lock:
            self._runtime_service_topology = topology
        self._append_log("[服务拓扑] " + topology.operator_summary())
        return topology

    def ensure_temperature_feedback_services(self, sudo_password: str) -> str:
        """Keep one real feedback producer available without issuing motion.

        An active vendor ``swing_leg_run`` already owns the ECAN feedback
        path, so it is left untouched. Otherwise the robot's original
        ``robot_server`` and ``motion_master`` services are restored. This
        method never sends a joint command and never stops a process.
        """
        if self.running:
            return "VENDOR_FEEDBACK_ACTIVE owned_by_this_connection=1"
        topology = self.inspect_runtime_service_topology()
        if topology.active_vendor_pids:
            # An external process already owns the only ECAN feedback source.
            # Observe it without starting services, signalling, or reclaiming.
            return (
                "VENDOR_FEEDBACK_ACTIVE external_pids="
                + ",".join(map(str, topology.active_vendor_pids))
            )
        if topology.mode == SERVICE_TOPOLOGY_RUNTIME7_DIRECT:
            return "RUNTIME7_DIRECT_NO_LEGACY_FEEDBACK_SERVICES"
        if topology.mode != SERVICE_TOPOLOGY_STANDARD:
            raise RobotError(topology.operator_summary())
        sudo_validate = "sudo -S -p '' -v" if sudo_password else "sudo -n -v"
        script = (
            f"set -e; {sudo_validate}; "
            "if pgrep -x swing_leg_run >/dev/null 2>&1; then "
            "echo VENDOR_FEEDBACK_ACTIVE; exit 0; fi; "
            "sudo -n systemctl start robot_server.service motion_master.service; "
            "i=0; while test $i -lt 30; do "
            "m=$(systemctl is-active motion_master.service 2>/dev/null || true); "
            "r=$(systemctl is-active robot_server.service 2>/dev/null || true); "
            "test \"$m\" = active && test \"$r\" = active && break; "
            "sleep 0.5; i=$((i+1)); done; "
            "m=$(systemctl is-active motion_master.service 2>/dev/null || true); "
            "r=$(systemctl is-active robot_server.service 2>/dev/null || true); "
            "test \"$m\" = active && test \"$r\" = active; "
            "echo STANDARD_FEEDBACK_ACTIVE motion_master=$m robot_server=$r"
        )
        code, output = self._run(
            script,
            timeout=25,
            stdin_text=(sudo_password + "\n") if sudo_password else "",
        )
        if code != 0:
            raise RobotError(output or "恢复标准温度反馈服务失败")
        self._append_log("[温度] " + " ".join(output.split()))
        return output
