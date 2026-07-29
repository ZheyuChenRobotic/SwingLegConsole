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
cd /opt/robot/bin || exit 1
echo DYNAMIC_ECAN_SYMBOLS
nm -D -C ./AutoSetHome2 2>/dev/null |
grep -E 'OperationModeChange|SetJointsCMD|SetHome|MotorEnable|MotorDisable' || true
echo MODE_CALLS
objdump -d -C ./AutoSetHome2 2>/dev/null |
grep -n -B12 -A8 -E \
    'OperationModeChange|SetJointsCMD|SetHomePosition|MotorEnable|MotorDisable' |
head -1200 || true
echo MODE_STRINGS
strings -a -n 3 ./AutoSetHome2 |
grep -Ei 'mode|control|torque|velocity|position|stage|phase' |
head -600 || true
""",
            timeout=45,
        )
        print(f"TARGET={profile['selected_host']} EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
