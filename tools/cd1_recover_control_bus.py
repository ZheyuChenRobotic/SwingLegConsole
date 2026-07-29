from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command, sudo_script


def main() -> int:
    client, profile = connect()
    try:
        code, output = run_command(
            client,
            "echo ADDRESSES; ip -brief address; "
            "echo SSH_CONNECTION; printf '%s\n' \"$SSH_CONNECTION\"",
            timeout=15,
        )
        print(output)
        if code != 0:
            return code

        code, output = sudo_script(
            client,
            profile,
            "trap 'systemctl start motion_master.service robot_server.service' EXIT; "
            "systemctl stop motion_master.service robot_server.service; sleep 2; "
            "systemctl start motion_master.service robot_server.service; sleep 3; "
            "echo SERVICES; "
            "systemctl is-active motion_master.service robot_server.service; "
            "echo LINK; ip -brief link show eth1; "
            "echo KERNEL; dmesg --color=never | tail -30",
            timeout=35,
        )
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
