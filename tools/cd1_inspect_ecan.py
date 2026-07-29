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
        command = """
echo STATUS
systemctl status ecan_master.service ecan-master.service --no-pager 2>&1 || true
echo RUN
sed -n '1,240p' /opt/robot/share/ecan_master/scripts/run.sh
echo RESTART
sed -n '1,240p' /opt/robot/share/ecan_master/scripts/restart.sh
echo STOP
sed -n '1,240p' /opt/robot/share/ecan_master/scripts/stop.sh
echo SERVICE
sed -n '1,240p' /opt/robot/share/ecan_master/scripts/ecan_master.service
echo PROCESS
pgrep -af ecan || true
echo INSTALL
ls -l /etc/systemd/system/*ecan* /lib/systemd/system/*ecan* 2>/dev/null || true
echo MOTION_RUN
sed -n '1,240p' /opt/robot/share/motion_master/scripts/run.sh
echo MOTION_SERVICE
systemctl cat motion_master.service
echo TOPICS
bash -lc "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; ros2 topic list 2>/dev/null" |
    grep -Ei 'joint|motor|power|device|control|motion' | head -200 || true
echo ROS_SERVICES
bash -lc "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; ros2 service list 2>/dev/null" |
    grep -Ei 'joint|motor|power|device|control|motion' | head -200 || true
echo ECAN_STRINGS
strings /opt/robot/share/ecan_master/bin/ecan-master |
    grep -Ei 'reset|power|enable|disable|eth1|control|joint' | head -160 || true
echo RECENT_LOG_FILES
find /var/opt/robot/log -maxdepth 2 -type f -printf '%T@ %p\n' 2>/dev/null |
    sort -nr | head -40
echo JOINT_POWER_LOGS
find /var/opt/robot/log -maxdepth 2 -type f -mmin -30 -print0 2>/dev/null |
    xargs -0 grep -InaE 'JOINTS_POWER|SetJOINTS_POWER|joint.*power|power.*joint|error code' 2>/dev/null |
    tail -160 || true
echo DEVICECTRL_JOURNAL
journalctl -u deviceCtrl_node.service -n 160 --no-pager -o cat 2>/dev/null || true
"""
        code, output = run_command(client, command, timeout=25)
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
