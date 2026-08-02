from __future__ import annotations

"""Reproduce the operator-confirmed S10 PRO-029 leg-1/J3 baseline.

The default invocation is read-only and prints the frozen command profile.
Real motion requires an explicit ``--execute``.  The implementation delegates
to the same PC-side factory/ROS bridge that completed the accepted 20-second
run; it does not upload or replace persistent robot files.
"""

import argparse
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_ros_feedback_bridge_no_deploy import main as run_bridge


VERIFIED_ARGUMENTS = (
    "--stage",
    "move",
    "--profile",
    "smoke",
    "--seconds",
    "20",
    "--leg",
    "1",
    "--target-joint",
    "3",
    "--joints-mask",
    "0x6",
    "--position-amplitude",
    "0.50",
    "--position-frequency",
    "0.10",
    "--trajectory-blend-seconds",
    "0",
    "--hold-coupled-companion",
    "--start-reverse",
    "--minimum-target-range",
    "0.30",
    "--feedback-owner",
    "streamed-writer",
    "--exclusive-mode",
    "pause",
    "--torque-soft",
    "14",
    "--torque-hard",
    "20",
)


def build_verified_arguments(identity_host: str) -> list[str]:
    return [*VERIFIED_ARGUMENTS, "--identity-host", identity_host]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="S10 PRO-029腿1-J3现场确认20秒基线；默认不发送运动。"
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="显式允许执行一次20秒实机基线；不加此参数只打印配置",
    )
    parser.add_argument(
        "--identity-host",
        default="10.21.41.1",
        help="当前机器狗Wi-Fi入口；默认S10 PRO-029的10.21.41.1",
    )
    args = parser.parse_args(argv)
    bridge_args = build_verified_arguments(args.identity_host)
    print(
        "VERIFIED_LEG1_J3_PROFILE "
        "duration=20s target=leg1-J3 companion=J2-hold "
        "amplitude=0.50rad frequency=0.10Hz kp_kd=1000/50 "
        "torque_guard=14/20Nm persistent_robot_write=0",
        flush=True,
    )
    if not args.execute:
        print(
            "MOTION_REFUSED reason=explicit_execute_required "
            "next=add_--execute_after_robot_preflight",
            flush=True,
        )
        return 2
    return run_bridge(bridge_args)


if __name__ == "__main__":
    raise SystemExit(main())
