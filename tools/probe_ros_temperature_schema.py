from __future__ import annotations

"""Read the installed CD1 joint message schema without changing the robot."""

import shlex
import sys
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults


def main() -> int:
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
            "echo INTERFACE; ros2 interface show drdds/msg/JointsData; "
            "echo FILES; "
            "find /opt/ros/jazzy/share/drdds -type f "
            "\\( -iname '*JointsData*' -o -iname '*JointData*' \\) "
            "-print 2>/dev/null | sort; "
            "echo IDL_CONTENT; "
            "for f in $(find /opt/ros/jazzy/share/drdds -type f "
            "\\( -iname '*JointsData*.idl' -o -iname '*JointData*.idl' "
            "-o -iname '*JointsData*.msg' -o -iname '*JointData*.msg' \\) "
            "-print 2>/dev/null | sort); do echo ==== $f; sed -n '1,240p' $f; done"
        )
        _stdin, stdout, stderr = client.exec_command(
            "bash -lc " + shlex.quote(script),
            timeout=20,
        )
        output = stdout.read() + stderr.read()
        code = stdout.channel.recv_exit_status()
        print(f"TEMPERATURE_SCHEMA_EXIT={code}")
        print(output.decode("utf-8", errors="replace"), end="")
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
