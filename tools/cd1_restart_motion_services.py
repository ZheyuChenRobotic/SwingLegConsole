from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, sudo_command


def main() -> int:
    client, profile = connect(True)
    try:
        code, output = sudo_command(
            client,
            profile,
            "sudo -n systemctl restart robot_server.service "
            "motion_master.service; "
            "sleep 3; "
            "systemctl is-active motion_master.service robot_server.service; "
            "ip -brief link show eth1",
            timeout=20,
        )
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
