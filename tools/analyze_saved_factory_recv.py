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
        script = r"""
echo TRACE_FILES
ls -lh /home/user/swing-leg-packet-capture/trace* 2>/dev/null | head -30
echo RECV_FDS
grep -h 'recvfrom(' /home/user/swing-leg-packet-capture/trace* 2>/dev/null |
sed -E 's/.*recvfrom\(([0-9]+).*/\1/' | sort | uniq -c
echo RECV_452
grep -h 'recvfrom(' /home/user/swing-leg-packet-capture/trace* 2>/dev/null |
grep -c '= 452$'
echo SAMPLE_452
grep -h 'recvfrom(' /home/user/swing-leg-packet-capture/trace* 2>/dev/null |
grep '= 452$' | head -3
"""
        code, output = run_command(client, script, timeout=30)
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
