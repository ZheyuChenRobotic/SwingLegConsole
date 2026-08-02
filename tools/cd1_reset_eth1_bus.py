from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, sudo_script


def main() -> int:
    client, profile = connect()
    try:
        code, output = sudo_script(
            client,
            profile,
            "if pgrep -x swing_leg_run >/dev/null; then "
            "echo BUS_RESET_REFUSED_ACTIVE_TEST; exit 20; fi; "
            "trap 'sudo -n ip link set eth1 up >/dev/null 2>&1 || true; "
            "sudo -n systemctl start robot_server.service "
            "motion_master.service >/dev/null 2>&1 || true' EXIT; "
            "sudo -n systemctl stop motion_master.service robot_server.service; "
            "sleep 1; "
            "sudo -n ip link set eth1 down; sleep 1; "
            "sudo -n ip link set eth1 up; sleep 2; "
            "sudo -n systemctl start robot_server.service motion_master.service; "
            "sleep 4; "
            "echo SERVICES; "
            "systemctl is-active motion_master.service robot_server.service; "
            "echo LINK; ip -s link show eth1; "
            "echo KERNEL; sudo -n dmesg --color=never | tail -20",
            timeout=30,
        )
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
