from __future__ import annotations

import hashlib
import json
import math
import os
import re
import tempfile
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable


CALIBRATION_SCHEMA = 1
CALIBRATION_MODEL = "S10 PRO-029"
CALIBRATION_LEG = 3
CALIBRATION_JOINTS = (1, 2, 3)
DEFAULT_SAFE_MARGIN = 0.04
MINIMUM_ENDPOINT_SPAN = 0.12

_NUMBER = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
_CONTACT_RE = re.compile(
    rf"LIMIT_CONTACT leg=(?P<leg>[1-4]) joint=(?P<joint>[1-4]) "
    rf"hit=(?P<hit>[12]) .*?\bposition=(?P<actual>{_NUMBER}) "
    rf"command_target=(?P<command>{_NUMBER}) .*?"
    rf"\bdirection=(?P<direction>-?1)\b"
)
_RETURN_RE = re.compile(
    r"LIMIT_SCAN_RETURN leg=(?P<leg>[1-4]) joint=(?P<joint>[1-4]) hits=2\b"
)


@dataclass(frozen=True)
class LimitContact:
    joint: int
    hit: int
    actual_position: float
    command_position: float
    direction: int


@dataclass(frozen=True)
class JointCalibration:
    joint: int
    actual_min: float
    actual_max: float
    command_min: float
    command_max: float
    safe_actual_min: float
    safe_actual_max: float
    safe_command_min: float
    safe_command_max: float
    actual_margin: float
    command_margin: float
    source_sha256: str
    source_log: str
    calibrated_at: str

    @property
    def actual_center(self) -> float:
        return 0.5 * (self.safe_actual_min + self.safe_actual_max)

    @property
    def command_center(self) -> float:
        return 0.5 * (self.safe_command_min + self.safe_command_max)


@dataclass(frozen=True)
class Leg3CalibrationProfile:
    schema: int
    model: str
    leg: int
    joints: dict[int, JointCalibration]
    updated_at: str

    @property
    def complete(self) -> bool:
        return set(self.joints) == set(CALIBRATION_JOINTS)

    def motion_parameters(self) -> dict[str, float | bool]:
        if not self.complete:
            missing = sorted(set(CALIBRATION_JOINTS) - set(self.joints))
            raise ValueError(f"腿3校准尚未完成，缺少关节：{missing}")
        result: dict[str, float | bool] = {"leg3_calibration_complete": True}
        for joint in CALIBRATION_JOINTS:
            item = self.joints[joint]
            prefix = f"leg3_j{joint}"
            result[f"{prefix}_safe_actual_min"] = item.safe_actual_min
            result[f"{prefix}_safe_actual_max"] = item.safe_actual_max
            result[f"{prefix}_safe_command_min"] = item.safe_command_min
            result[f"{prefix}_safe_command_max"] = item.safe_command_max
        return result


def _finite(name: str, value: Any) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name}必须是数字") from exc
    if not math.isfinite(number):
        raise ValueError(f"{name}必须是有限数字")
    return number


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def parse_limit_contacts(output: str, *, joint: int) -> list[LimitContact]:
    if joint not in CALIBRATION_JOINTS:
        raise ValueError("腿3校准关节只能是J1/J2/J3")
    contacts: list[LimitContact] = []
    for match in _CONTACT_RE.finditer(output):
        if int(match.group("leg")) != CALIBRATION_LEG:
            continue
        if int(match.group("joint")) != joint:
            continue
        contacts.append(
            LimitContact(
                joint=joint,
                hit=int(match.group("hit")),
                actual_position=_finite("实际端点", match.group("actual")),
                command_position=_finite("命令端点", match.group("command")),
                direction=int(match.group("direction")),
            )
        )
    return contacts


def _latest_opposite_pair(
    contacts: Iterable[LimitContact],
) -> tuple[LimitContact, LimitContact]:
    pending: LimitContact | None = None
    valid: tuple[LimitContact, LimitContact] | None = None
    for contact in contacts:
        if contact.hit == 1:
            pending = contact
            continue
        if (
            contact.hit == 2
            and pending is not None
            and contact.direction == -pending.direction
        ):
            valid = (pending, contact)
            pending = None
    if valid is None:
        raise ValueError("日志没有同一关节两个相反方向的完整端点")
    return valid


def derive_joint_calibration(
    output: str,
    *,
    joint: int,
    source_log: str | Path,
    actual_margin: float = DEFAULT_SAFE_MARGIN,
    minimum_span: float = MINIMUM_ENDPOINT_SPAN,
) -> JointCalibration:
    """Derive one safe range only from a completed two-sided leg-3 scan."""

    margin = _finite("安全余量", actual_margin)
    span_floor = _finite("最小端点跨度", minimum_span)
    if not 0.01 <= margin <= 0.20:
        raise ValueError("安全余量必须在0.01到0.20 rad之间")
    if span_floor < 0.04:
        raise ValueError("最小端点跨度不能小于0.04 rad")
    if not any(
        int(match.group("leg")) == CALIBRATION_LEG
        and int(match.group("joint")) == joint
        for match in _RETURN_RE.finditer(output)
    ):
        raise ValueError("日志没有LIMIT_SCAN_RETURN，双侧扫描未完成")

    first, second = _latest_opposite_pair(parse_limit_contacts(output, joint=joint))
    actual_min, actual_max = sorted(
        (first.actual_position, second.actual_position)
    )
    command_min, command_max = sorted(
        (first.command_position, second.command_position)
    )
    actual_span = actual_max - actual_min
    command_span = command_max - command_min
    if actual_span < span_floor:
        raise ValueError(
            f"J{joint}实际端点跨度{actual_span:.6f}rad小于"
            f"{span_floor:.6f}rad，拒绝登记"
        )
    if actual_span <= 2.0 * margin:
        raise ValueError("安全余量占满实际端点范围")
    if command_span <= 1e-6:
        raise ValueError("命令端点没有有效跨度")

    # Preserve the same fractional inset in both coordinate systems.  J2/J3
    # vendor command coordinates are not assumed to equal ROS feedback angles.
    command_margin = command_span * margin / actual_span
    safe_command_min = command_min + command_margin
    safe_command_max = command_max - command_margin
    if safe_command_min >= safe_command_max:
        raise ValueError("命令安全区无有效宽度")

    source_path = Path(source_log)
    digest = hashlib.sha256(output.encode("utf-8")).hexdigest()
    return JointCalibration(
        joint=joint,
        actual_min=actual_min,
        actual_max=actual_max,
        command_min=command_min,
        command_max=command_max,
        safe_actual_min=actual_min + margin,
        safe_actual_max=actual_max - margin,
        safe_command_min=safe_command_min,
        safe_command_max=safe_command_max,
        actual_margin=margin,
        command_margin=command_margin,
        source_sha256=digest,
        source_log=str(source_path.resolve()),
        calibrated_at=_utc_now(),
    )


def empty_profile() -> Leg3CalibrationProfile:
    return Leg3CalibrationProfile(
        schema=CALIBRATION_SCHEMA,
        model=CALIBRATION_MODEL,
        leg=CALIBRATION_LEG,
        joints={},
        updated_at=_utc_now(),
    )


def merge_joint_calibration(
    profile: Leg3CalibrationProfile | None,
    calibration: JointCalibration,
) -> Leg3CalibrationProfile:
    current = profile or empty_profile()
    _validate_profile_identity(current)
    if calibration.joint not in CALIBRATION_JOINTS:
        raise ValueError("只允许写入腿3的J1/J2/J3校准")
    joints = dict(current.joints)
    joints[calibration.joint] = calibration
    return Leg3CalibrationProfile(
        schema=CALIBRATION_SCHEMA,
        model=CALIBRATION_MODEL,
        leg=CALIBRATION_LEG,
        joints=joints,
        updated_at=_utc_now(),
    )


def _validate_profile_identity(profile: Leg3CalibrationProfile) -> None:
    if profile.schema != CALIBRATION_SCHEMA:
        raise ValueError(f"不支持的腿3校准格式：{profile.schema}")
    if profile.model != CALIBRATION_MODEL or profile.leg != CALIBRATION_LEG:
        raise ValueError("校准档案不属于当前S10 PRO-029腿3")


def _joint_from_dict(joint: int, data: dict[str, Any]) -> JointCalibration:
    item = JointCalibration(
        joint=int(data["joint"]),
        actual_min=_finite("actual_min", data["actual_min"]),
        actual_max=_finite("actual_max", data["actual_max"]),
        command_min=_finite("command_min", data["command_min"]),
        command_max=_finite("command_max", data["command_max"]),
        safe_actual_min=_finite("safe_actual_min", data["safe_actual_min"]),
        safe_actual_max=_finite("safe_actual_max", data["safe_actual_max"]),
        safe_command_min=_finite("safe_command_min", data["safe_command_min"]),
        safe_command_max=_finite("safe_command_max", data["safe_command_max"]),
        actual_margin=_finite("actual_margin", data["actual_margin"]),
        command_margin=_finite("command_margin", data["command_margin"]),
        source_sha256=str(data["source_sha256"]),
        source_log=str(data["source_log"]),
        calibrated_at=str(data["calibrated_at"]),
    )
    if item.joint != joint or joint not in CALIBRATION_JOINTS:
        raise ValueError("校准档案关节编号不一致")
    if not (
        item.actual_min < item.safe_actual_min
        < item.safe_actual_max < item.actual_max
    ):
        raise ValueError(f"J{joint}实际安全区无效")
    if not (
        item.command_min < item.safe_command_min
        < item.safe_command_max < item.command_max
    ):
        raise ValueError(f"J{joint}命令安全区无效")
    if not re.fullmatch(r"[0-9a-f]{64}", item.source_sha256):
        raise ValueError(f"J{joint}日志SHA256无效")
    return item


def profile_to_dict(profile: Leg3CalibrationProfile) -> dict[str, Any]:
    _validate_profile_identity(profile)
    return {
        "schema": profile.schema,
        "model": profile.model,
        "leg": profile.leg,
        "updated_at": profile.updated_at,
        "complete": profile.complete,
        "joints": {
            str(joint): asdict(item)
            for joint, item in sorted(profile.joints.items())
        },
    }


def save_profile(path: str | Path, profile: Leg3CalibrationProfile) -> Path:
    """Atomically save calibration on the PC; no robot path is accepted."""

    target = Path(path).resolve()
    target.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(
        profile_to_dict(profile), ensure_ascii=False, indent=2
    ) + "\n"
    handle = tempfile.NamedTemporaryFile(
        "w",
        encoding="utf-8",
        newline="\n",
        dir=target.parent,
        prefix=target.name + ".",
        suffix=".tmp",
        delete=False,
    )
    temporary = Path(handle.name)
    try:
        with handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, target)
    finally:
        if temporary.exists():
            temporary.unlink()
    return target


def load_profile(path: str | Path) -> Leg3CalibrationProfile:
    target = Path(path)
    data = json.loads(target.read_text(encoding="utf-8"))
    profile = Leg3CalibrationProfile(
        schema=int(data["schema"]),
        model=str(data["model"]),
        leg=int(data["leg"]),
        joints={
            int(joint): _joint_from_dict(int(joint), item)
            for joint, item in dict(data["joints"]).items()
        },
        updated_at=str(data["updated_at"]),
    )
    _validate_profile_identity(profile)
    return profile


def calibration_path(data_dir: str | Path) -> Path:
    return Path(data_dir) / "leg3" / "S10-PRO029-leg3-calibration.json"
