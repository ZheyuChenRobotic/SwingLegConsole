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
echo SERVICES
systemctl is-active motion_master.service robot_server.service ecan_master.service 2>&1 || true
echo SERVICE_DETAILS
systemctl show motion_master.service robot_server.service \
    -p ActiveState -p SubState -p MainPID -p ExecMainStatus --no-pager
echo RECENT_POWER_MESSAGES
find /var/opt/robot/log -type f -mmin -180 2>/dev/null \
    \( -iname '*robot*' -o -iname '*motion*' -o -iname '*ecan*' \) \
    -print0 | xargs -0 -r grep -Eih \
    'JOINTS_POWER|SetJOINTS_POWER|joint.?power|0xffffffff|sleep|damping|error|fail' \
    2>/dev/null | tail -240
echo JOURNAL
journalctl -u robot_server.service -u motion_master.service \
    --since '-20 min' --no-pager 2>/dev/null | \
    grep -Ei 'power|joint|sleep|damping|error|fail|timeout' | tail -200
echo NETWORK_COUNTERS
ip -s link show eth1
echo RECOVERY_SERVICES
bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
ros2 service list -t 2>/dev/null | \
grep -Ei "fault|error|reset|recover|clear|power|mode|state|damping"'
echo RECOVERY_TOPICS
bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
ros2 topic list -t 2>/dev/null | \
grep -Ei "fault|error|reset|recover|clear|power|mode|state|damping"'
echo CURRENT_STATE_SNAPSHOT
bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
for topic in /Collect_State /Collect_ErrorCode /MOTION_STATE /fault_event; do
    echo TOPIC=$topic
    timeout 3 ros2 topic echo "$topic" --once 2>&1 | head -80 || true
done'
"""
        code, output = run_command(client, command, timeout=30)
        print(f"POWER_DIAGNOSTIC_EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
