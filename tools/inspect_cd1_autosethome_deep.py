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
        command = r"""
echo SOURCE_CANDIDATES
find /opt/robot /home/user /usr/local/src /root -type f \
  \( -iname '*autosethome*' -o -iname '*sethome*.cpp' \
     -o -iname '*ecan*.h' -o -iname '*ecan*.hpp' \) \
  2>/dev/null | head -500
echo DYNAMIC_NETWORK_SYMBOLS
nm -D -C /opt/robot/bin/AutoSetHome2 2>/dev/null | \
  grep -E 'send|recv|socket|bind|system|sleep|usleep|clock|gettimeofday' || true
echo NETWORK_CALL_SITES
objdump -d -C /opt/robot/bin/AutoSetHome2 2>/dev/null | \
  grep -n -B24 -A12 -E '<(send|sendto|recv|recvfrom|system|sleep|usleep)@plt>' | \
  head -2400 || true
echo ECAN_LIBRARIES
ldconfig -p 2>/dev/null | grep -i ecan || true
"""
        code, output = run_command(client, command, timeout=60)
        print(f"TARGET={profile['selected_host']} EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
