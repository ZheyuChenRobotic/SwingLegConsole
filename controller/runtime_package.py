from __future__ import annotations

"""Validation and local defaults for the operator-supplied CD1 runtime folder."""

import hashlib
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping


RUNTIME_BINARY_NAME = "swing_leg_run"
RUNTIME_INI_NAME = "swing_leg_run.ini"
REMOTE_RUNTIME_DIR = "/home/user/7"
JOINT_KEYS = ("hipx", "hipy", "knee", "foot")

PARAMETER_LIMITS: dict[str, tuple[float, float]] = {
    "kp_hipx": (0.0, 2000.0),
    "kd_hipx": (0.0, 500.0),
    "kp_hipy": (0.0, 2000.0),
    "kd_hipy": (0.0, 500.0),
    "kp_knee": (0.0, 2000.0),
    "kd_knee": (0.0, 500.0),
    "kp_foot": (0.0, 2000.0),
    "kd_foot": (0.0, 500.0),
    "kp": (0.0, 2000.0),
    "kd": (0.0, 500.0),
    "kp1": (0.0, 2000.0),
    "kd1": (0.0, 500.0),
    "swing_frequency": (0.01, 5.0),
    "amplitude0": (0.0, 6.3),
    "offset0": (-12.6, 12.6),
    "phase0": (-12.6, 12.6),
    "amplitude1": (0.0, 6.3),
    "offset1": (-12.6, 12.6),
    "phase1": (-12.6, 12.6),
    "amplitude2": (0.0, 6.3),
    "offset2": (-12.6, 12.6),
    "phase2": (-12.6, 12.6),
    "amplitude3": (0.0, 6.3),
    "offset3": (-12.6, 12.6),
    "phase3": (-12.6, 12.6),
}

# Used only when an import-time caller cannot yet see the external folder.
# MainWindow always replaces these with values parsed from CD1/7.
FALLBACK_PARAMETERS: dict[str, float] = {
    "kp_hipx": 80.0,
    "kd_hipx": 40.0,
    "kp_hipy": 200.0,
    "kd_hipy": 60.0,
    "kp_knee": 300.0,
    "kd_knee": 60.0,
    "kp_foot": 50.0,
    "kd_foot": 5.0,
    "kp": 140.0,
    "kd": 40.0,
    "kp1": 0.0,
    "kd1": 0.0,
    "swing_frequency": 0.2,
    "amplitude0": 1.3,
    "offset0": 0.5,
    "phase0": 0.0,
    "amplitude1": 1.7,
    "offset1": 1.8,
    "phase1": -1.5,
    "amplitude2": 1.7,
    "offset2": 1.8,
    "phase2": -1.5,
    "amplitude3": 1.39,
    "offset3": 0.0,
    "phase3": 0.0,
}

DEVICE_MODEL_CD1 = "CD1"
DEVICE_MODEL_M20S = "M20S"
SUPPORTED_DEVICE_MODELS = (DEVICE_MODEL_CD1, DEVICE_MODEL_M20S)

# Verified M20S values for the same newer 16-switch Runtime7 protocol. The
# binary/INI files still come from the application's single CD1/7 resource
# folder; only the per-run temporary INI values differ by operator-selected
# model.
M20S_PARAMETER_DEFAULTS: dict[str, float] = {
    **FALLBACK_PARAMETERS,
    "kp_hipx": 200.0,
    "kd_hipx": 40.0,
    "kp_hipy": 400.0,
    "kd_hipy": 60.0,
    "kp_knee": 600.0,
    "kd_knee": 60.0,
    "kp_foot": 40.0,
    "kd_foot": 5.0,
    "swing_frequency": 0.2,
    "amplitude0": 0.7,
    "offset0": 1.69,
    "phase0": 0.0,
    "amplitude1": 1.7,
    "offset1": 1.8,
    "phase1": -1.5,
    "amplitude2": 1.7,
    "offset2": 1.8,
    "phase2": -1.5,
    "amplitude3": 1.39,
    "offset3": 0.0,
    "phase3": 0.0,
}

_KEY_VALUE = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*=\s*([^#;]*?)\s*$")


class RuntimePackageError(RuntimeError):
    pass


@dataclass(frozen=True)
class RuntimePackage:
    directory: Path
    binary: Path
    ini: Path
    values: Mapping[str, str]
    parameter_defaults: Mapping[str, float]
    file_sha256: Mapping[str, str]


def parse_key_values(text: str) -> dict[str, str]:
    values: dict[str, str] = {}
    for line in text.splitlines():
        match = _KEY_VALUE.match(line)
        if match:
            values[match.group(1)] = match.group(2).strip()
    return values


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def inspect_runtime_package(directory: Path) -> RuntimePackage:
    directory = directory.resolve()
    binary = directory / RUNTIME_BINARY_NAME
    ini = directory / RUNTIME_INI_NAME
    if not directory.is_dir():
        raise RuntimePackageError(f"CD1运行包目录不存在：{directory}")
    if not binary.is_file():
        raise RuntimePackageError(f"CD1运行程序不存在：{binary}")
    if not ini.is_file():
        raise RuntimePackageError(f"CD1运行配置不存在：{ini}")
    if binary.stat().st_size <= 0 or ini.stat().st_size <= 0:
        raise RuntimePackageError("CD1运行程序或INI为空文件")
    try:
        values = parse_key_values(ini.read_text(encoding="utf-8-sig"))
    except (OSError, UnicodeError) as exc:
        raise RuntimePackageError(f"无法读取CD1运行INI：{exc}") from exc

    defaults: dict[str, float] = {}
    for name, (minimum, maximum) in PARAMETER_LIMITS.items():
        if name not in values:
            raise RuntimePackageError(f"CD1运行INI缺少参数：{name}")
        try:
            value = float(values[name])
        except ValueError as exc:
            raise RuntimePackageError(f"CD1运行INI参数不是数字：{name}") from exc
        if not math.isfinite(value) or not minimum <= value <= maximum:
            raise RuntimePackageError(
                f"CD1运行INI参数{name}超出范围{minimum:g}～{maximum:g}"
            )
        defaults[name] = value

    required_switches = {
        f"enable_leg{leg}_{joint}"
        for leg in range(1, 5)
        for joint in JOINT_KEYS
    }
    missing_switches = sorted(required_switches - values.keys())
    if missing_switches:
        raise RuntimePackageError(
            "CD1运行INI缺少16路关节开关：" + ",".join(missing_switches)
        )
    invalid_switches = sorted(
        name for name in required_switches if values[name] not in {"0", "1"}
    )
    if invalid_switches:
        raise RuntimePackageError(
            "CD1运行INI关节开关只能为0或1：" + ",".join(invalid_switches)
        )
    if values.get("enable_legs_mask", "").lower() != "0x0":
        raise RuntimePackageError("CD1包内默认enable_legs_mask必须为0x0")
    if any(values[name] != "0" for name in required_switches):
        raise RuntimePackageError("CD1包内默认16路关节开关必须全部为0")

    direction_keys = {
        f"joint_dir_leg{leg}_{joint}"
        for leg in range(1, 5)
        for joint in JOINT_KEYS
    }
    missing_directions = sorted(direction_keys - values.keys())
    if missing_directions:
        raise RuntimePackageError(
            "CD1运行INI缺少16路方向配置：" + ",".join(missing_directions)
        )
    invalid_directions = sorted(
        name for name in direction_keys if values[name] not in {"-1", "1"}
    )
    if invalid_directions:
        raise RuntimePackageError(
            "CD1运行INI方向只能为-1或1：" + ",".join(invalid_directions)
        )

    return RuntimePackage(
        directory=directory,
        binary=binary,
        ini=ini,
        values=values,
        parameter_defaults=defaults,
        file_sha256={
            RUNTIME_BINARY_NAME: _sha256(binary),
            RUNTIME_INI_NAME: _sha256(ini),
        },
    )
