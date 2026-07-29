from __future__ import annotations

import argparse
import math
import shlex
import sys
from pathlib import Path


if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    FACTORY_BINARY,
    FACTORY_CONFIG,
    FACTORY_DIR,
    connect,
    restore_services,
    sudo_command,
)
from tools.live_factory_isolated_joint_v090 import (
    REMOTE_ISOLATOR,
    stage_and_build,
)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--wheel-kp", type=float)
    parser.add_argument("--wheel-kd", type=float)
    args = parser.parse_args()
    if not 2.0 <= args.seconds <= 20.0:
        parser.error("--seconds must be between 2 and 20")
    for name, value in (("--wheel-kp", args.wheel_kp), ("--wheel-kd", args.wheel_kd)):
        if value is not None and not 0.0 <= value <= 1000.0:
            parser.error(f"{name} must be between 0 and 1000")

    client, profile = connect(True)
    print(f"OBSERVE_CONNECTED host={profile['selected_host']} leg={args.leg}")
    leg_mask = 1 << (args.leg - 1)
    timeout = math.ceil(args.seconds) + 8
    try:
        stage_and_build(client)
        wheel_gain_edits = ""
        if args.wheel_kp is not None:
            wheel_gain_edits += (
                "sed -i -E "
                + shlex.quote(f"s/^kp1=.*/kp1={args.wheel_kp:g}/")
                + " "
                + shlex.quote(FACTORY_CONFIG)
                + "; "
            )
        if args.wheel_kd is not None:
            wheel_gain_edits += (
                "sed -i -E "
                + shlex.quote(f"s/^kd1=.*/kd1={args.wheel_kd:g}/")
                + " "
                + shlex.quote(FACTORY_CONFIG)
                + "; "
            )
        script = (
            f"cd -- {shlex.quote(FACTORY_DIR)}; "
            "sed -i -E "
            + shlex.quote(
                f"s/^enable_legs_mask=.*/enable_legs_mask=0x{leg_mask:X}/"
            )
            + " "
            + shlex.quote(FACTORY_CONFIG)
            + "; "
            + wheel_gain_edits
            + "test \"$(systemctl is-active motion_master.service)\" = active; "
            "test \"$(systemctl is-active robot_server.service)\" = active; "
            "sudo -n rm -f passive_recv_trace passive_recv_trace.*; "
            f"sudo -n timeout --signal=INT --kill-after=3s {args.seconds:.3f}s "
            "strace -ff -xx -s 4096 -e trace=recvfrom -o passive_recv_trace env "
            f"LD_PRELOAD={shlex.quote(REMOTE_ISOLATOR)} "
            f"CD1_LEGS_MASK={leg_mask} CD1_JOINTS_MASK=15 "
            "CD1_OBSERVE_ONLY=1 "
            f"{shlex.quote(FACTORY_BINARY)}; rc=$?; "
            "sudo -n chmod a+r passive_recv_trace passive_recv_trace.* "
            "2>/dev/null || true; "
            "echo OBSERVE_FACTORY_EXIT=$rc; exit 0"
        )
        code, output = sudo_command(client, profile, script, timeout=timeout)
        print(output)
        return code
    finally:
        try:
            restore_services(client, profile)
        finally:
            client.close()


if __name__ == "__main__":
    raise SystemExit(main())
