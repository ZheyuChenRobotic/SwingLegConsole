from __future__ import annotations

import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


def main() -> int:
    client, _profile = connect()
    try:
        ros = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "timeout 8 ros2 service call /JOINTS/POWER "
            "drdds/srv/StdSrvInt32 '{command: 1}'"
        )
        code, output = run_command(
            client,
            "bash -lc " + shlex.quote(ros),
            timeout=12,
        )
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
