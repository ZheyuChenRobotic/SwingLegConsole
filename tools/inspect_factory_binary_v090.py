from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command
from tools.live_existing_factory_no_deploy import REMOTE_DIR


def main() -> int:
    client, _ = connect(True)
    try:
        script = (
            f"cd -- {REMOTE_DIR}; "
            "echo SYMBOLS; nm -C ./swing_leg_run 2>/dev/null | head -300; "
            "echo STRINGS; strings -a -t x ./swing_leg_run | "
            "grep -Eai 'wheel|hip|knee|joint|kp1|kd1|swing|velocity|torque|control' "
            "| head -300; "
            "echo DYNAMIC; nm -D -C ./swing_leg_run 2>/dev/null | head -300"
        )
        code, output = run_command(client, script, timeout=30)
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
