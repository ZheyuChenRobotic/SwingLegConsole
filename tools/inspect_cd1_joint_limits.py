from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


def main() -> int:
    client, profile = connect(True)
    try:
        command = r"""
echo HOST=$(hostname)
echo CANDIDATE_FILES
find /opt/robot/share /opt/robot/etc /home/user \
  -type f \( -iname '*.urdf' -o -iname '*.xacro' -o -iname '*.yaml' \
  -o -iname '*.yml' -o -iname '*.json' -o -iname '*.toml' \
  -o -iname '*.ini' -o -iname '*.xml' -o -iname '*.conf' \) \
  -size -4M 2>/dev/null | head -400
echo LIMIT_MATCHES
find /opt/robot/share /opt/robot/etc /home/user \
  -type f \( -iname '*.urdf' -o -iname '*.xacro' -o -iname '*.yaml' \
  -o -iname '*.yml' -o -iname '*.json' -o -iname '*.toml' \
  -o -iname '*.ini' -o -iname '*.xml' -o -iname '*.conf' \) \
  -size -4M -print0 2>/dev/null |
xargs -0 grep -InE \
  '(<limit[^>]*(lower|upper)|joint.?limits?|lower.?limit|upper.?limit|min.?pos|max.?pos|pos.?min|pos.?max|wheel.?joint)' \
  2>/dev/null | head -1200
"""
        code, output = run_command(client, command, timeout=45)
        print(f"LIMIT_INSPECT_HOST={profile['selected_host']} EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
