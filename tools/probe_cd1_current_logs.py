from __future__ import annotations

"""Read only recent CD1 hardware logs relevant to missing joint feedback."""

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
            "echo NEWEST_LOGS; "
            "find /var/opt/robot/log -type f -printf '%T@ %s %p\\n' "
            "2>/dev/null | sort -nr | head -40; "
            "echo RELEVANT_RECENT_LINES; "
            "for f in $(find /var/opt/robot/log -type f "
            "\\( -iname '*motion*' -o -iname '*robot_server*' "
            "-o -iname '*device*' -o -iname '*battery*' "
            "-o -iname '*ecan*' -o -iname '*power*' \\) "
            "-mmin -180 -print 2>/dev/null | head -30); do "
            "echo ==== $f; "
            "tail -1200 \"$f\" 2>/dev/null | "
            "grep -Eai 'error|fail|timeout|offline|disconnect|ecan|"
            "joint|power|emergency|estop|temperature|thermal' "
            "| tail -100 || true; "
            "done; "
            "echo JOINT_POWER_CONTEXT; "
            "grep -B25 -A80 'JointPowerHandler' "
            "/var/opt/robot/log/2026_0731/motion_master.2026_0731.log "
            "2>/dev/null | tail -240; "
            "echo SLEEP_CONTEXT; "
            "grep -B15 -A50 '进入睡眠模式' "
            "/var/opt/robot/log/2026_0731/robot_server.2026_0731.log "
            "2>/dev/null | tail -180"
        )
        code, output = run_command(client, command, timeout=45)
        print(f"CURRENT_LOG_AUDIT_EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
