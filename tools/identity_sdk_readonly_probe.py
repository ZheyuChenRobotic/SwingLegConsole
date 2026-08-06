from __future__ import annotations

import sys
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


def main() -> int:
    client, _profile = connect()
    try:
        commands = (
            (
                "ROS_GRAPH",
                "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
                "echo SERVICES; ros2 service list -t 2>/dev/null | "
                "grep -E 'MOTION_SDK_MODE|SDK_MODE' || true; "
                "echo MOTION_TYPE; ros2 service type /MOTION_SDK_MODE "
                "2>/dev/null || true; "
                "echo NAV; ros2 topic info /NAV_CMD 2>/dev/null || true",
            ),
            (
                "LOG_REFERENCES",
                "grep -RInE 'MOTION_SDK_MODE|SDK_MODE|StartSdk|StopSdk|sdk.control' "
                "/var/opt/robot/log /opt/robot/share 2>/dev/null | tail -300",
            ),
            (
                "BINARIES",
                "find /opt/robot -type f -perm /111 2>/dev/null | "
                "grep -E 'motion_master|robot_server' | head -80",
            ),
            (
                "PROCESS_REFERENCES",
                "for pid in $(pgrep -f 'motion_master|robot_server' 2>/dev/null); do "
                "exe=$(readlink -f /proc/$pid/exe 2>/dev/null || true); "
                "echo pid=$pid exe=$exe; "
                "test -n \"$exe\" || continue; "
                "strings -a \"$exe\" 2>/dev/null | "
                "grep -Ei 'MOTION_SDK_MODE|SDK_MODE|StartSdk|StopSdk|sdk.control' | head -160; "
                "done",
            ),
        )
        for name, command in commands:
            code, output = run_command(client, command, timeout=30)
            print(f"===={name} exit={code}")
            print(output)
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
