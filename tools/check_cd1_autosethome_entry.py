from __future__ import annotations

import sys
from pathlib import Path


if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


def main() -> int:
    client, profile = connect(True)
    try:
        code, output = run_command(
            client,
            r"""
echo HOST
hostname
echo ENTRY
for file in /opt/robot/bin/AutoSetHome2 /opt/robot/bin/autosethome2; do
    if test -e "$file"; then
        ls -l "$file"
    fi
done
echo SERVICES
systemctl is-active \
    motion_master.service robot_server.service ecan_master.service 2>&1 || true
echo BUS
ip -brief link show eth1 2>&1
echo PROCESSES
pgrep -a -f \
    'AutoSetHome2|autosethome2|swing_leg_run|cd1_.*controller' \
    2>/dev/null || true
echo POWER
cat /sys/class/power_supply/*/capacity 2>/dev/null | head -4 || true
""",
            timeout=20,
        )
        print(f"TARGET={profile['selected_host']} EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
