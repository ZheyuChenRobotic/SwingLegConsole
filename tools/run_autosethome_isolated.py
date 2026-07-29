from __future__ import annotations

import argparse
import re
import shlex
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    connect,
    restore_services,
    run_command,
    sudo_command,
)
from tools.live_factory_isolated_joint_v090 import (
    REMOTE_ISOLATOR,
    stage_and_build,
)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run the exact vendor CD1 homing sequence for one isolated joint."
    )
    parser.add_argument("--leg", type=int, required=True, choices=range(1, 5))
    parser.add_argument("--joint", type=int, required=True, choices=range(1, 4))
    parser.add_argument(
        "--reverse",
        action="store_true",
        help="mirror the exact vendor home sequence to seek the opposite endpoint",
    )
    parser.add_argument(
        "--skip-stage",
        action="store_true",
        help="reuse the already deployed isolator for the next leg/joint pass",
    )
    parser.add_argument(
        "--companion-hold",
        type=int,
        choices=(1, 2, 3),
        help="hold this same-leg body joint at its starting vendor command",
    )
    args = parser.parse_args()
    if args.companion_hold == args.joint:
        parser.error("--companion-hold must differ from --joint")

    leg_mask = 1 << (args.leg - 1)
    joint_mask = (1 << (args.joint - 1)) | (
        0 if args.companion_hold is None else 1 << (args.companion_hold - 1)
    )
    client, profile = connect(True)
    try:
        if args.skip_stage:
            code, output = run_command(
                client,
                "test -x " + shlex.quote(REMOTE_ISOLATOR) + " && "
                "echo VENDOR_HOME_ISOLATOR_REUSED",
                timeout=15,
            )
            print(output, flush=True)
            if code != 0 or "VENDOR_HOME_ISOLATOR_REUSED" not in output:
                return 2
        else:
            stage_and_build(client)
        precheck = (
            "test -z \"$(pgrep -x AutoSetHome2 2>/dev/null)\" && "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "test \"$(systemctl is-active motion_master.service)\" = active && "
            "test \"$(systemctl is-active robot_server.service)\" = active && "
            "ip -brief link show eth1 | grep -q LOWER_UP && "
            "echo VENDOR_HOME_PRECHECK_OK"
        )
        code, output = run_command(client, precheck, timeout=15)
        print(output, flush=True)
        if code != 0 or "VENDOR_HOME_PRECHECK_OK" not in output:
            return 2

        command = (
            "cd /opt/robot/bin && "
            "sudo -n env "
            f"LD_PRELOAD={shlex.quote(REMOTE_ISOLATOR)} "
            f"CD1_ISOLATE_LEG={args.leg} CD1_LEGS_MASK={leg_mask} "
            f"CD1_ISOLATE_JOINT={args.joint} CD1_JOINTS_MASK={joint_mask} "
            "CD1_USE_VENDOR_HOME_SEQUENCE=1 "
            f"CD1_HOLD_COMPANION_JOINT={args.companion_hold or 0} "
            f"CD1_VENDOR_HOME_REVERSE={1 if args.reverse else 0} "
            "timeout --signal=INT --kill-after=5s 45s "
            "stdbuf -oL -eL ./AutoSetHome2; "
            "rc=$?; echo VENDOR_HOME_EXIT=$rc; exit 0"
        )
        code, output = sudo_command(client, profile, command, timeout=60)
        print(f"VENDOR_HOME_COMMAND_EXIT={code}", flush=True)
        joint_index = (args.leg - 1) * 4 + (args.joint - 1)
        samples = [
            (float(position), float(velocity))
            for position, velocity in re.findall(
                rf"Joint {joint_index} Pos ([+-][0-9.]+)  Vel ([+-][0-9.]+)",
                output,
            )
        ]
        if samples:
            positions = [position for position, _ in samples]
            print(
                "VENDOR_HOME_FEEDBACK "
                f"leg={args.leg} joint={args.joint} frames={len(samples)} "
                f"first={positions[0]:+.4f} min={min(positions):+.4f} "
                f"max={max(positions):+.4f} last={positions[-1]:+.4f} "
                f"span={max(positions) - min(positions):.4f}",
                flush=True,
            )
        else:
            print(
                f"VENDOR_HOME_FEEDBACK leg={args.leg} joint={args.joint} frames=0",
                flush=True,
            )
        for line in output.splitlines():
            if (
                "VENDOR_HOME_SEQUENCE_BEGIN" in line
                or "VENDOR_HOME_FEEDBACK" in line
                or "VENDOR_HOME_COMPANION_HOLD" in line
                or "AUTOSETHOME" in line
                or "ERROR" in line
                or "failed" in line.lower()
            ):
                print(line, flush=True)
        return 0 if code == 0 and "VENDOR_HOME_SEQUENCE_BEGIN" in output else 3
    finally:
        restore_services(client, profile)
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
