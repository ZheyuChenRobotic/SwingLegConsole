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
        command = r"""
echo LOAD
uptime
echo MEMORY_MB
free -m
echo TOP_PROCESSES
ps -eo pid,comm,%cpu,%mem,rss --sort=-%cpu | head -12
echo CPU_SAMPLE
vmstat 1 3
echo TOP_THREADS
ps -eLo pid,tid,stat,pcpu,comm --sort=-pcpu | head -25
echo THREAD_COUNTS
ps -eLo pid= | sort | uniq -c | sort -nr | head -15
echo CONTROL_PROCESSES
pgrep -a -f 'swing_leg_run|cd1_.*controller|g\+\+|cc1plus|python3 -u -|ros2 topic|cd1_feedback_sniffer' 2>/dev/null || true
echo PYTHON3_PROCESSES
pgrep -a -x python3 2>/dev/null || true
"""
        code, output = run_command(client, command, timeout=15)
        print(f"RESOURCE_PREFLIGHT_EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
