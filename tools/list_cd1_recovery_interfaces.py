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
        command = r"""
bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
echo SERVICES
ros2 service list -t 2>/dev/null | \
grep -Ei "fault|error|reset|recover|clear|power|mode|state|damping" || true
echo TOPICS
ros2 topic list -t 2>/dev/null | \
grep -Ei "fault|error|reset|recover|clear|power|mode|state|damping" || true
echo NODES
ros2 node list 2>/dev/null | \
grep -Ei "fault|error|reset|recover|clear|power|mode|state|damping|motion" || true'
"""
        code, output = run_command(client, command, timeout=25)
        print(f"RECOVERY_INTERFACES_EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
