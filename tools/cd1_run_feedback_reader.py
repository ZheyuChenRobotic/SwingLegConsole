from __future__ import annotations

import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command, sudo_script


REMOTE_BINARY = "/home/user/swing-leg-direct-dev/cd1_ecan_feedback_reader"


def main() -> None:
    client, profile = connect()
    try:
        code, output = run_command(
            client,
            "test -x " + shlex.quote(REMOTE_BINARY) + "; "
            "systemctl is-active motion_master.service robot_server.service; "
            "ip -brief link show eth1",
            timeout=20,
        )
        print("PRECHECK\n" + output)
        if code != 0:
            raise RuntimeError("reader/device precheck failed")

        code, output = sudo_script(
            client,
            profile,
            "cd /home/user/swing-leg-direct-dev; "
            "sudo -n timeout --signal=INT --kill-after=2s 8s "
            + shlex.quote(REMOTE_BINARY),
            timeout=15,
        )
        print("READER_OUTPUT\n" + output)
        print(f"READER_EXIT={code}")
        if code != 0:
            raise RuntimeError("feedback reader failed")
    finally:
        code, output = run_command(
            client,
            "systemctl is-active motion_master.service robot_server.service",
            timeout=15,
        )
        print("POSTCHECK\n" + output)
        if code != 0:
            print("POSTCHECK_FAILED", file=sys.stderr)
        client.close()


if __name__ == "__main__":
    main()
