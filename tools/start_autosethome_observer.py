from __future__ import annotations

import argparse
import shlex
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command, sudo_command
from tools.live_factory_isolated_joint_v090 import REMOTE_ISOLATOR, stage_and_build


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Start a background AutoSetHome2 feedback observer with every control frame made passive."
    )
    parser.add_argument("--leg", type=int, choices=range(1, 5), required=True)
    parser.add_argument("--joints-mask", type=lambda value: int(value, 0), default=0x6)
    parser.add_argument("--seconds", type=int, default=120)
    args = parser.parse_args()
    if not 1 <= args.joints_mask <= 0xF:
        parser.error("--joints-mask must be between 0x1 and 0xF")
    if not 10 <= args.seconds <= 120:
        parser.error("--seconds must be between 10 and 120")

    leg_mask = 1 << (args.leg - 1)
    log_path = f"/tmp/cd1_leg{args.leg}_observer.log"
    pid_path = f"/tmp/cd1_leg{args.leg}_observer.pid"
    client, profile = connect(True)
    try:
        stage_and_build(client)
        precheck = (
            "test -z \"$(pgrep -x AutoSetHome2 2>/dev/null)\" && "
            "test \"$(systemctl is-active motion_master.service)\" = active && "
            "test \"$(systemctl is-active robot_server.service)\" = active && "
            "echo OBSERVER_PRECHECK_OK"
        )
        code, output = run_command(client, precheck, timeout=15)
        print(output, flush=True)
        if code != 0 or "OBSERVER_PRECHECK_OK" not in output:
            return 2

        env = (
            f"LD_PRELOAD={shlex.quote(REMOTE_ISOLATOR)} "
            "CD1_OBSERVE_ONLY=1 "
            f"CD1_ISOLATE_LEG={args.leg} CD1_LEGS_MASK={leg_mask} "
            f"CD1_ISOLATE_JOINT=2 CD1_JOINTS_MASK={args.joints_mask} "
        )
        inner = (
            f"rm -f {shlex.quote(log_path)} {shlex.quote(pid_path)}; "
            "nohup env " + env +
            f"timeout --signal=INT --kill-after=3s {args.seconds}s "
            "stdbuf -oL -eL /opt/robot/bin/AutoSetHome2 "
            f">{shlex.quote(log_path)} 2>&1 < /dev/null & "
            f"echo $! > {shlex.quote(pid_path)}; "
            "sleep 1; "
            f"pid=$(cat {shlex.quote(pid_path)}); "
            "kill -0 \"$pid\" 2>/dev/null && "
            f"echo OBSERVER_STARTED leg={args.leg} joints_mask=0x{args.joints_mask:X} "
            f"seconds={args.seconds} pid=$pid log={log_path}"
        )
        command = "sudo -n sh -lc " + shlex.quote(inner)
        code, output = sudo_command(client, profile, command, timeout=20)
        print(output, flush=True)
        return 0 if code == 0 and "OBSERVER_STARTED" in output else 3
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
