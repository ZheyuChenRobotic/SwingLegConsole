from __future__ import annotations

import shlex
import sys
import argparse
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
    FACTORY_DIR,
    REMOTE_ISOLATOR,
    stage_and_build,
)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Observe selected CD1 joints through AutoSetHome2 with all motion commands suppressed."
    )
    parser.add_argument("--leg", type=int, choices=range(1, 5), default=4)
    parser.add_argument("--joints-mask", type=lambda value: int(value, 0), default=0x6)
    parser.add_argument("--seconds", type=int, default=35)
    args = parser.parse_args()
    if not 1 <= args.joints_mask <= 0xF:
        parser.error("--joints-mask must be between 0x1 and 0xF")
    if not 10 <= args.seconds <= 120:
        parser.error("--seconds must be between 10 and 120")
    leg_mask = 1 << (args.leg - 1)
    client, profile = connect(True)
    try:
        stage_and_build(client)
        precheck = (
            "test -z \"$(pgrep -x AutoSetHome2 2>/dev/null)\" && "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "test \"$(systemctl is-active motion_master.service)\" = active && "
            "test \"$(systemctl is-active robot_server.service)\" = active && "
            "echo AUTOSETHOME_DRY_PRECHECK_OK"
        )
        code, output = run_command(client, precheck, timeout=15)
        print(output, flush=True)
        if code != 0 or "AUTOSETHOME_DRY_PRECHECK_OK" not in output:
            return 2

        command = (
            "cd /opt/robot/bin && "
            "sudo -n env "
            f"LD_PRELOAD={shlex.quote(REMOTE_ISOLATOR)} "
            "CD1_OBSERVE_ONLY=1 "
            f"CD1_ISOLATE_LEG={args.leg} CD1_LEGS_MASK={leg_mask} "
            f"CD1_ISOLATE_JOINT=2 CD1_JOINTS_MASK={args.joints_mask} "
            f"timeout --signal=INT --kill-after=3s {args.seconds}s "
            "stdbuf -oL -eL ./AutoSetHome2; "
            "rc=$?; echo AUTOSETHOME_DRY_EXIT=$rc; exit 0"
        )
        code, output = sudo_command(client, profile, command, timeout=50)
        print(f"AUTOSETHOME_DRY_COMMAND_EXIT={code}", flush=True)
        print(output, flush=True)
        return 0 if code == 0 else code
    finally:
        restore_services(client, profile)
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
