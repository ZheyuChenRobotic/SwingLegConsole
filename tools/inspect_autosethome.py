from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


def main() -> int:
    client, _profile = connect(True)
    try:
        code, output = run_command(
            client,
            "file /opt/robot/bin/AutoSetHome2; "
            "ldd /opt/robot/bin/AutoSetHome2 2>&1; "
            "strings /opt/robot/bin/AutoSetHome2 | "
            "grep -Ei 'ecan|sethome|limit|joint|zero' | head -80",
            timeout=25,
        )
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
