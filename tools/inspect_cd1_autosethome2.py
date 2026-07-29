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
cd /opt/robot/bin || exit 1
echo FILES
ls -l AutoSetHome AutoSetHome2 CR1BSetHome SetHome 2>&1 || true
file AutoSetHome AutoSetHome2 CR1BSetHome SetHome 2>&1 || true
sha256sum AutoSetHome AutoSetHome2 CR1BSetHome SetHome 2>&1 || true
echo DEPENDENCIES
ldd ./AutoSetHome2 2>&1 || true
echo DYNAMIC_SYMBOLS
nm -D -C ./AutoSetHome2 2>/dev/null |
grep -Ei 'joint|motor|home|zero|limit|torque|position|velocity|mode|ecan|dds|power|set|get' |
head -400 || true
echo STRINGS
strings -a -n 4 ./AutoSetHome2 |
grep -Ei 'joint|motor|home|zero|limit|torque|position|velocity|mode|ecan|eth1|dds|power|usage|help|error|success|fail|front|rear|left|right' |
head -800 || true
echo REFERENCES
grep -RIn --binary-files=without-match 'AutoSetHome2' \
  /opt/robot/share /opt/robot/etc /opt/robot/bin /etc/systemd \
  2>/dev/null | head -300 || true
echo HOME_CONFIG_FILES
find /opt/robot /etc -type f \
  \( -iname '*home*' -o -iname '*.toml' -o -iname 'pid_config.ini' \) \
  2>/dev/null | head -400
echo PID_CONFIG
sed -n '1,500p' /opt/robot/bin/pid_config.ini 2>&1 || true
echo PARAMETER_REFERENCES
grep -RIn --binary-files=without-match \
  -E 'LEG_POSITION_CD1|HIP_VELOCITY_CD1|HIP_TORQUE_CD1|HIP_REVERSE_VELOCITY_CD1|HIP_POSITION_CD1|LEG_HALF_POSITION_CD1' \
  /opt/robot /etc 2>/dev/null | head -500 || true
echo PATH_STRINGS
strings -a -n 4 ./AutoSetHome2 |
grep -E '(^/|[.](ini|toml|yaml|yml|json|conf)$|config|CONFIG|CD1|CA9B|CC3)' |
head -600 || true
echo SECTIONS
readelf -S ./AutoSetHome2 2>/dev/null | head -120 || true
"""
        code, output = run_command(client, command, timeout=45)
        print(f"AUTOSETHOME2_HOST={profile['selected_host']} EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
