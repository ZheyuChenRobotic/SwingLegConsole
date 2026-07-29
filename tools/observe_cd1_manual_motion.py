from __future__ import annotations

"""Record manually moved CD1 joints while the vendor feedback session stays passive."""

import argparse
import re
import sys
from collections import defaultdict
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    FACTORY_BINARY,
    FACTORY_CONFIG,
    FACTORY_DIR,
    connect,
    restore_services,
    run_command,
    sudo_command,
)
from tools.live_factory_isolated_joint_v090 import REMOTE_ISOLATOR, stage_and_build


OBSERVE_LINE = re.compile(
    r"FACTORY_OBSERVE leg=(\d+) joint=(\d+) "
    r"actual_position=([+-][0-9.]+) actual_velocity=([+-][0-9.]+) "
    r"actual_torque=([+-][0-9.]+) feedback=(\w+)"
)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Passive-only CD1 manual-motion feedback recorder."
    )
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument("--joints-mask", type=lambda value: int(value, 0), default=0x7)
    parser.add_argument("--duration", type=int, default=120)
    args = parser.parse_args()
    if not 1 <= args.joints_mask <= 0xF:
        parser.error("--joints-mask must be between 0x1 and 0xF")
    if not 10 <= args.duration <= 600:
        parser.error("--duration must be between 10 and 600")

    leg_mask = 1 << (args.leg - 1)
    client, profile = connect(True)
    try:
        stage_and_build(client)
        precheck = (
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "test \"$(systemctl is-active motion_master.service)\" = active && "
            "test \"$(systemctl is-active robot_server.service)\" = active && "
            "ip -brief link show eth1 | grep -q LOWER_UP && "
            "echo PASSIVE_OBSERVE_PRECHECK_OK"
        )
        code, output = run_command(client, precheck, timeout=15)
        print(output, flush=True)
        if code != 0 or "PASSIVE_OBSERVE_PRECHECK_OK" not in output:
            return 2
        command = (
            f"cd {FACTORY_DIR}; "
            "sed -i -E "
            f"'s/^enable_legs_mask=.*/enable_legs_mask=0x{leg_mask:X}/' "
            f"{FACTORY_CONFIG}; "
            f"sudo -n timeout --signal=INT --kill-after=3s {args.duration}s "
            "env "
            f"LD_PRELOAD={REMOTE_ISOLATOR} "
            "CD1_OBSERVE_ONLY=1 "
            f"CD1_ISOLATE_LEG={args.leg} CD1_LEGS_MASK={leg_mask} "
            "CD1_ISOLATE_JOINT=1 "
            f"CD1_JOINTS_MASK={args.joints_mask} "
            f"{FACTORY_BINARY}; rc=$?; echo PASSIVE_OBSERVE_EXIT=$rc; exit 0"
        )
        code, output = sudo_command(client, profile, command, timeout=args.duration + 20)
        print(f"PASSIVE_OBSERVE_COMMAND_EXIT={code}", flush=True)
        samples: dict[int, list[tuple[float, float, float]]] = defaultdict(list)
        for match in OBSERVE_LINE.finditer(output):
            leg, joint = int(match.group(1)), int(match.group(2))
            if leg == args.leg and match.group(6) == "valid":
                samples[joint].append(
                    (float(match.group(3)), float(match.group(4)), float(match.group(5)))
                )
        for joint in range(1, 5):
            if not args.joints_mask & (1 << (joint - 1)):
                continue
            values = samples[joint]
            if not values:
                print(
                    f"MANUAL_OBSERVE_RESULT leg={args.leg} joint={joint} samples=0",
                    flush=True,
                )
                continue
            positions = [value[0] for value in values]
            velocity_abs = [abs(value[1]) for value in values]
            torque_abs = [abs(value[2]) for value in values]
            print(
                f"MANUAL_OBSERVE_RESULT leg={args.leg} joint={joint} "
                f"samples={len(values)} min={min(positions):+.6f} "
                f"max={max(positions):+.6f} span={max(positions)-min(positions):.6f} "
                f"velocity_abs_max={max(velocity_abs):.6f} "
                f"torque_abs_max={max(torque_abs):.6f}",
                flush=True,
            )
        return 0 if code == 0 else 3
    finally:
        restore_services(client, profile)
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
