from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


def main() -> int:
    client, _profile = connect()
    try:
        commands = (
            (
                "STATUS",
                "echo SERVICES; systemctl is-active motion_master.service robot_server.service; "
                "echo PROCESSES; ps -eo pid,ppid,stat,comm,args | "
                "grep -E '[s]wing_leg_run|[c]d1_joint_motion_test|[m]otion_master'; "
                "echo LINKS; ip -brief link show eth1",
            ),
            (
                "FEEDBACK",
                "bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
                "timeout 4 ros2 topic echo /JOINTS_DATA --once 2>/dev/null | head -160'",
            ),
        )
        result = 0
        for label, command in commands:
            code, output = run_command(client, command, timeout=10)
            print(f"===== {label} exit={code} =====")
            print(output)
            if label == "STATUS" and code != 0:
                result = 1
        return result
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
