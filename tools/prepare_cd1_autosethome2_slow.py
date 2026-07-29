from __future__ import annotations

import shlex
import sys
from pathlib import Path


if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


REMOTE_DIR = "/home/user/autosethome-slow"
SLOW_VELOCITY = 0.55


def main() -> int:
    client, profile = connect(True)
    try:
        script = f"""
set -e
umask 077
mkdir -p -- {shlex.quote(REMOTE_DIR)}
install -m 700 /opt/robot/bin/AutoSetHome2 \
    {shlex.quote(REMOTE_DIR + "/AutoSetHome2")}
awk -v slow={SLOW_VELOCITY:.2f} '
    /^\\[VELOCITIES_CD1\\]$/ {{
        in_cd1 = 1
    }}
    in_cd1 && /^\\[/ && $0 != "[VELOCITIES_CD1]" {{
        in_cd1 = 0
    }}
    in_cd1 && $1 ~ /^vel_[0-9]+$/ && $2 == "=" {{
        if ($3 == "1.0") {{
            $3 = slow
        }} else if ($3 == "-1.0") {{
            $3 = -slow
        }}
    }}
    {{ print }}
' /opt/robot/bin/pid_config.ini \
    > {shlex.quote(REMOTE_DIR + "/pid_config.ini.upload")}
test "$(grep -Ec '^[[:space:]]*vel_[0-9]+[[:space:]]*=[[:space:]]*-?0[.]55[[:space:]]*$' \
    {shlex.quote(REMOTE_DIR + "/pid_config.ini.upload")})" -eq 8
chmod 600 {shlex.quote(REMOTE_DIR + "/pid_config.ini.upload")}
mv -f -- {shlex.quote(REMOTE_DIR + "/pid_config.ini.upload")} \
    {shlex.quote(REMOTE_DIR + "/pid_config.ini")}
echo PROGRAM_HASHES
sha256sum /opt/robot/bin/AutoSetHome2 \
    {shlex.quote(REMOTE_DIR + "/AutoSetHome2")}
echo ORIGINAL_VELOCITIES_CD1
sed -n '/^\\[VELOCITIES_CD1\\]$/,/^\\[/p' /opt/robot/bin/pid_config.ini
echo SLOW_VELOCITIES_CD1
sed -n '/^\\[VELOCITIES_CD1\\]$/,/^\\[/p' \
    {shlex.quote(REMOTE_DIR + "/pid_config.ini")}
echo ORIGINAL_UNCHANGED
stat -c '%n %s %a' /opt/robot/bin/AutoSetHome2 /opt/robot/bin/pid_config.ini
echo SLOW_READY
"""
        code, output = run_command(client, script, timeout=25)
        print(f"TARGET={profile['selected_host']} EXIT={code}")
        print(output)
        if code != 0 or "SLOW_READY" not in output:
            return 2
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
