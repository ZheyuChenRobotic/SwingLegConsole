from __future__ import annotations

"""Register one completed leg-3 limit scan in the PC calibration profile.

This utility only reads a PC log and writes a PC JSON profile.  It has no SSH,
ROS, SDK, ECAN, or robot-side file operation.
"""

import argparse
import os
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.leg3_calibration import (
    calibration_path,
    derive_joint_calibration,
    empty_profile,
    load_profile,
    merge_joint_calibration,
    save_profile,
)


def default_data_dir() -> Path:
    local_app_data = os.environ.get("LOCALAPPDATA")
    if not local_app_data:
        raise RuntimeError(
            "LOCALAPPDATA不可用，请用--output明确指定电脑端校准JSON"
        )
    return (
        Path(local_app_data)
        / "SwingLegRobotTools"
        / "SwingLegConsole"
    )


def register_log(
    log_path: str | Path,
    *,
    joint: int,
    output_path: str | Path,
    margin: float,
) -> Path:
    source = Path(log_path).resolve()
    if not source.is_file():
        raise ValueError(f"电脑端日志不存在：{source}")
    target = Path(output_path).resolve()
    if source == target:
        raise ValueError("日志和校准JSON不能是同一个文件")

    output = source.read_text(encoding="utf-8", errors="replace")
    calibration = derive_joint_calibration(
        output,
        joint=joint,
        source_log=source,
        actual_margin=margin,
    )
    profile = load_profile(target) if target.is_file() else empty_profile()
    updated = merge_joint_calibration(profile, calibration)
    saved = save_profile(target, updated)
    print(
        "LEG3_CALIBRATION_REGISTERED "
        f"joint=J{joint} "
        f"actual=({calibration.actual_min:.6f},"
        f"{calibration.actual_max:.6f}) "
        f"safe_actual=({calibration.safe_actual_min:.6f},"
        f"{calibration.safe_actual_max:.6f}) "
        f"command=({calibration.command_min:.6f},"
        f"{calibration.command_max:.6f}) "
        f"safe_command=({calibration.safe_command_min:.6f},"
        f"{calibration.safe_command_max:.6f}) "
        f"profile_complete={int(updated.complete)} "
        f"output={saved}",
        flush=True,
    )
    if not updated.complete:
        missing = sorted({1, 2, 3} - set(updated.joints))
        print(
            "LEG3_COMBO_REMAINS_BLOCKED "
            f"missing_joints={','.join(f'J{item}' for item in missing)}",
            flush=True,
        )
    else:
        print(
            "LEG3_COMBO_CALIBRATION_COMPLETE "
            "status=eligible_for_guarded_main_program_validation",
            flush=True,
        )
    return saved


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "从电脑端双侧限位日志登记腿3单轴安全区；"
            "不连接机器狗，也不修改机器狗文件"
        )
    )
    parser.add_argument("--log", required=True, type=Path)
    parser.add_argument("--joint", required=True, type=int, choices=(1, 2, 3))
    parser.add_argument(
        "--margin",
        type=float,
        default=0.04,
        help="实际反馈坐标内缩安全余量，单位rad，默认0.04",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help=(
            "电脑端校准JSON；默认与SwingLegConsole主程序使用同一"
            "LocalAppData目录"
        ),
    )
    args = parser.parse_args()
    output = (
        args.output
        if args.output is not None
        else calibration_path(default_data_dir())
    )
    register_log(
        args.log,
        joint=args.joint,
        output_path=output,
        margin=args.margin,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
