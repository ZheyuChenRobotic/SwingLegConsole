from __future__ import annotations

import argparse
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    REMOTE_BINARY,
    build,
    connect,
    restore_services,
    status,
    stop_direct_processes,
    sudo_command,
)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument("--joint", type=int, choices=(1, 2, 3), required=True)
    parser.add_argument("--seconds", type=int, default=35)
    args = parser.parse_args()
    if not 10 <= args.seconds <= 600:
        parser.error("--seconds must be between 10 and 600")

    client, profile = connect(True)
    print(f"FACTORY_TORQUE_CONNECTED host={profile['selected_host']}", flush=True)
    try:
        status(client)
        build(client)
        run_seconds = args.seconds + 5
        command = (
            "test \"$(ip -brief link show eth1 | grep -c LOWER_UP)\" -gt 0; "
            "test \"$(systemctl is-active motion_master.service)\" = active; "
            "test \"$(systemctl is-active robot_server.service)\" = active; "
            "echo FEEDBACK_BOOTSTRAP_READY; "
            f"sudo -n timeout --signal=INT --kill-after=3s {run_seconds}s "
            f"{shlex.quote(REMOTE_BINARY)} --cycle "
            f"--legs {args.leg} --joints {args.joint} --count 1000 "
            "--stall-velocity 0.06 --feedback-timeout 0.50"
        )
        try:
            code, output = sudo_command(
                client, profile, command, timeout=run_seconds + 15
            )
            print(f"FACTORY_TORQUE_RUN_EXIT={code}\n{output}", flush=True)
            if code not in (0, 124, 130):
                raise RuntimeError(f"factory-torque cycle failed with exit={code}")
            if "MOTION_START" not in output:
                raise RuntimeError("factory-torque cycle never reached motion")
            return 0
        finally:
            stop_direct_processes(client, profile)
            restore_services(client, profile)
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
