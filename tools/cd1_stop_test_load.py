from __future__ import annotations

import argparse
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, sudo_script


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--restart-services",
        action="store_true",
        help="restart motion_master and robot_server after stopping test processes",
    )
    args = parser.parse_args()
    client, profile = connect()
    try:
        service_action = "restart" if args.restart_services else "start"
        script = rf"""
set +e
for pattern in \
    '[s]wing-leg-factory-baseline/swing_leg_run' \
    '[c]d1_direct_controller --sniff'
do
    pids=$(pgrep -f "$pattern" 2>/dev/null)
    for pid in $pids; do
        sudo -n kill -INT "$pid" 2>/dev/null
    done
done
sleep 1
for pattern in \
    '[s]wing-leg-factory-baseline/swing_leg_run' \
    '[c]d1_direct_controller --sniff'
do
    pids=$(pgrep -f "$pattern" 2>/dev/null)
    for pid in $pids; do
        sudo -n kill -TERM "$pid" 2>/dev/null
    done
done
sudo -n systemctl {service_action} motion_master.service robot_server.service
sleep 4
echo SERVICES
systemctl is-active motion_master.service robot_server.service
echo TEST_PROCESSES
ps -eo pid,ppid,stat,pcpu,pmem,rss,args --sort=-pcpu |
    grep -E '[s]wing_leg_run|[c]d1_direct_controller' || true
echo TOP_CPU
ps -eo pid,ppid,stat,pcpu,pmem,rss,comm,args --sort=-pcpu | head -15
echo MEMORY
free -m
echo LOAD
uptime
"""
        code, output = sudo_script(client, profile, script, timeout=30)
        print(f"STOP_TEST_LOAD_EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
