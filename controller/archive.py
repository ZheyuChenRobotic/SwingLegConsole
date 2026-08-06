from __future__ import annotations

import hashlib
import math
import struct
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .safety import build_smooth_position_sequence, safety_profile


class ArchiveError(ValueError):
    pass


@dataclass(frozen=True)
class PayloadMembers:
    binary: str
    ini: str


def _payload_members(zf: zipfile.ZipFile) -> PayloadMembers:
    # The immutable vendor ZIP was authored on Windows and stores backslashes
    # in its central-directory member names.  ``zipfile`` normalises those on
    # Windows but deliberately leaves them unchanged on Linux.  Match against
    # a portable view while retaining the exact original name for ``ZipFile``
    # reads; otherwise the same verified package passes locally and is falsely
    # rejected by Linux CI or a Linux-side inspection tool.
    names = [
        (name, name.replace("\\", "/"))
        for name in zf.namelist()
        if not name.replace("\\", "/").startswith("__MACOSX/")
    ]
    binaries = [
        original
        for original, portable in names
        if portable.rstrip("/").endswith("/swing_leg_run")
    ]
    ini_files = [
        original
        for original, portable in names
        if portable.rstrip("/").endswith("/swing_leg_run.ini")
    ]
    if len(binaries) != 1 or len(ini_files) != 1:
        raise ArchiveError("压缩包必须且只能包含 swing_leg_run 和 swing_leg_run.ini")
    return PayloadMembers(binary=binaries[0], ini=ini_files[0])


def _parse_ini(text: str) -> dict[str, str]:
    values: dict[str, str] = {}
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        values[key.strip()] = value.strip()
    return values


def inspect_archive(path: Path) -> dict[str, Any]:
    if not path.is_file():
        raise ArchiveError(f"找不到压缩包: {path}")
    try:
        with zipfile.ZipFile(path) as zf:
            members = _payload_members(zf)
            binary = zf.read(members.binary)
            ini_raw = zf.read(members.ini)
    except zipfile.BadZipFile as exc:
        raise ArchiveError("文件不是有效的 ZIP 压缩包") from exc

    if len(binary) < 20 or binary[:4] != b"\x7fELF":
        raise ArchiveError("swing_leg_run 不是 ELF 可执行文件")
    if binary[4] != 2 or binary[5] != 1:
        raise ArchiveError("只支持 64 位小端 ELF")
    machine = struct.unpack_from("<H", binary, 18)[0]
    if machine != 183:
        raise ArchiveError(f"ELF 架构不是 AArch64 (e_machine={machine})")

    try:
        ini_text = ini_raw.decode("utf-8-sig")
    except UnicodeDecodeError as exc:
        raise ArchiveError("swing_leg_run.ini 不是 UTF-8 编码") from exc

    return {
        "archive": str(path),
        "archive_size": path.stat().st_size,
        "binary_member": members.binary,
        "ini_member": members.ini,
        "binary_size": len(binary),
        "binary_sha256": hashlib.sha256(binary).hexdigest(),
        "architecture": "AArch64 / ARM64 Linux",
        "defaults": _parse_ini(ini_text),
    }


def extract_payload(path: Path, destination: Path) -> tuple[Path, Path]:
    destination.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(path) as zf:
        members = _payload_members(zf)
        binary = zf.read(members.binary)
        ini_raw = zf.read(members.ini)
    binary_path = destination / "swing_leg_run"
    ini_path = destination / "swing_leg_run.ini"
    binary_path.write_bytes(binary)
    ini_path.write_bytes(ini_raw)
    return binary_path, ini_path


def _finite_float(name: str, value: Any, minimum: float, maximum: float) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} 必须是数字") from exc
    if not math.isfinite(result) or not minimum <= result <= maximum:
        raise ValueError(f"{name} 必须在 {minimum:g} 到 {maximum:g} 之间")
    return result


def validate_parameters(data: dict[str, Any]) -> dict[str, Any]:
    result = {
        "kp": _finite_float("kp", data.get("kp"), 0, 5000),
        "kd": _finite_float("kd", data.get("kd"), 0, 5000),
        "kp1": _finite_float("kp1", data.get("kp1"), 0, 5000),
        "kd1": _finite_float("kd1", data.get("kd1"), 0, 5000),
        "swing_freq": _finite_float("swing_freq", data.get("swing_freq"), 0.01, 1.0),
    }
    profile = safety_profile(data)
    raw_positions = data.get("hipx_pos_list")
    if raw_positions is None:
        raw_positions = build_smooth_position_sequence(data, result["swing_freq"])
    if isinstance(raw_positions, str):
        parts = [part.strip() for part in raw_positions.split(",") if part.strip()]
    elif isinstance(raw_positions, list):
        parts = raw_positions
    else:
        raise ValueError("hipx_pos_list 必须是逗号分隔的位置列表")
    if not 1 <= len(parts) <= 64:
        raise ValueError("hipx_pos_list 必须包含 1 到 64 个位置")
    result["hipx_pos_list"] = [
        _finite_float(
            f"hipx_pos_list[{index}]", value, profile.soft_min, profile.soft_max
        )
        for index, value in enumerate(parts)
    ]
    if len(result["hipx_pos_list"]) < 2:
        raise ValueError("限位保护模式下轨迹至少需要 2 个位置")
    cyclic_steps = [
        abs(
            result["hipx_pos_list"][(index + 1) % len(result["hipx_pos_list"])]
            - value
        )
        for index, value in enumerate(result["hipx_pos_list"])
    ]
    if max(cyclic_steps) > profile.max_step + 1e-12:
        raise ValueError(
            f"轨迹相邻位置变化 {max(cyclic_steps):.4f} rad 超过软件上限 "
            f"{profile.max_step:.4f} rad"
        )
    peak_speed = 2.0 * math.pi * result["swing_freq"] * profile.amplitude
    if peak_speed > profile.max_speed + 1e-12:
        raise ValueError(
            f"目标峰值速度 {peak_speed:.4f} rad/s 超过软件上限 {profile.max_speed:.4f} rad/s"
        )
    try:
        mask = int(str(data.get("enable_legs_mask", "")), 0)
    except ValueError as exc:
        raise ValueError("enable_legs_mask 必须是 0x1 到 0xF") from exc
    if not 1 <= mask <= 0xF:
        raise ValueError("enable_legs_mask 必须是 0x1 到 0xF")
    result["enable_legs_mask"] = mask
    result["safety_profile"] = profile
    return result


def render_ini(data: dict[str, Any]) -> str:
    values = validate_parameters(data)
    profile = values["safety_profile"]
    positions = ",".join(f"{value:g}" for value in values["hipx_pos_list"])
    return (
        "# 由 Swing Leg Console 生成\n"
        "# 临时保守软件限位，不代表 CD1 机械规格\n"
        f"# center={profile.center:g}, amplitude={profile.amplitude:g}, "
        f"soft_limit=[{profile.soft_min:g},{profile.soft_max:g}]\n"
        f"# max_step={profile.max_step:g}, max_speed={profile.max_speed:g}rad/s, "
        f"motion_seconds={profile.motion_seconds:g}\n"
        "# 腿的 kP / kD\n"
        f"kp={values['kp']:g}\n"
        f"kd={values['kd']:g}\n\n"
        "# 轮子的 kP / kD\n"
        f"kp1={values['kp1']:g}\n"
        f"kd1={values['kd1']:g}\n\n"
        "# 摆动频率（Hz），必须大于 0\n"
        f"swing_freq={values['swing_freq']:g}\n"
        "# 侧摆关节位置列表（弧度）\n"
        f"hipx_pos_list={positions}\n\n"
        "# 低 4 位分别代表腿 1 到腿 4\n"
        f"enable_legs_mask=0x{values['enable_legs_mask']:X}\n"
    )
