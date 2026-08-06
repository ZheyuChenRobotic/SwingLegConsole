from __future__ import annotations

import argparse
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--command",
        type=int,
        choices=(0, 1),
        default=1,
        help="0 disables joint power; 1 enables joint power",
    )
    args = parser.parse_args()
    client, _profile = connect()
    try:
        ros = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "timeout 8 ros2 service call /JOINTS/POWER "
            f"drdds/srv/StdSrvInt32 '{{command: {args.command}}}'"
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
