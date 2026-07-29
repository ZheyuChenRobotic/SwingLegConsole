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
        command = (
            "f=$(ls -1t /home/user/2026_0722/Joints_test*.log 2>/dev/null | head -1); "
            "echo FILE=$f; test -n \"$f\" && tail -500 \"$f\""
        )
        code, output = run_command(client, command, timeout=15)
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
