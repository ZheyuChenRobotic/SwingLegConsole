from __future__ import annotations

import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


def ros(command: str) -> str:
    return "bash -lc " + shlex.quote(
        "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; " + command
    )


def main() -> int:
    client, _profile = connect()
    try:
        commands = (
            (
                "TEST_PROCESS",
                "pgrep -af swing_leg_run || true",
            ),
            (
                "POWER_SERVICE",
                ros(
                    "echo TYPE; ros2 service type /PWR_BOARD/CONTROL; "
                    "type=$(ros2 service type /PWR_BOARD/CONTROL); "
                    "echo INTERFACE; ros2 interface show \"$type\""
                ),
            ),
            (
                "POWER_TOPICS",
                ros(
                    "ros2 topic list -t | "
                    "grep -Ei 'battery|power|estop|emergency|joint|motion' | head -240"
                ),
            ),
            (
                "DEVICE_LOG",
                "tail -240 /var/opt/robot/log/2026_0723/deviceCtrl_node.2026_0723.log "
                "2>/dev/null",
            ),
            (
                "BATTERY_LOG",
                "tail -240 /var/opt/robot/log/2026_0723/battery_node.2026_0723.log "
                "2>/dev/null",
            ),
            (
                "ROBOT_LOG",
                "tail -240 /var/opt/robot/log/2026_0723/robot_server.2026_0723.log "
                "2>/dev/null",
            ),
            (
                "MOTION_LOG_ERRORS",
                "tail -1600 /var/opt/robot/log/2026_0723/motion_master.2026_0723.log "
                "2>/dev/null | grep -Eai "
                "'error|fail|power|emergency|estop|joint|timeout|offline' | tail -240",
            ),
        )
        result = 0
        for label, command in commands:
            code, output = run_command(client, command, timeout=30)
            print(f"===== {label} exit={code} =====")
            print(output)
            if code != 0 and label in {"POWER_SERVICE"}:
                result = code
        return result
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
