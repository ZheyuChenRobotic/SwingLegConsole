from __future__ import annotations

"""Read-only probe of the robot's existing ROS CSV output.

All custom code runs on the PC. The remote side only executes the installed
``ros2 topic echo`` command and does not create or modify files.
"""

import argparse
import shlex
import sys
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--best-effort", action="store_true")
    args = parser.parse_args()
    settings = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(
            hostname=str(settings["host"]),
            port=int(settings["port"]),
            username=str(settings["username"]),
            password=str(settings["ssh_password"]),
            timeout=10,
            auth_timeout=10,
            banner_timeout=10,
            allow_agent=False,
            look_for_keys=False,
        )
        script = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "exec timeout --signal=INT --kill-after=2s 6s "
            "env PYTHONUNBUFFERED=1 "
            "ros2 topic echo /JOINTS_DATA_10HZ --csv"
            + (
                " --qos-reliability best_effort "
                "--qos-durability volatile --qos-history keep_last "
                "--qos-depth 1"
                if args.best_effort
                else ""
            )
        )
        _stdin, stdout, stderr = client.exec_command(
            "bash -lc " + shlex.quote(script),
            timeout=15,
        )
        output = (stdout.read() + stderr.read()).decode("utf-8", errors="replace")
        code = stdout.channel.recv_exit_status()
        print(f"ROS_CSV_PROBE_EXIT={code}")
        print(output, end="")
        _stdin, process_stdout, _stderr = client.exec_command(
            "pgrep -af '[r]os2 topic echo /JOINTS_DATA_10HZ --csv' || true",
            timeout=8,
        )
        remaining = process_stdout.read().decode("utf-8", errors="replace").strip()
        print("ROS_CSV_REMAINING=" + (remaining or "none"))
        return 0 if output.strip() else 2
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
