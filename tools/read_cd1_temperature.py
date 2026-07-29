from __future__ import annotations

import argparse
import shlex
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import paramiko

from controller.connection_defaults import load_cd1_connection_defaults


LOCAL_CAPTURE = ROOT / "payload" / "cd1_temperature_capture.py"
REMOTE_DIR = "/home/user/swing-leg-test"
REMOTE_CAPTURE = REMOTE_DIR + "/cd1_temperature_capture.py"


def main() -> int:
    parser = argparse.ArgumentParser(description="Read CD1 ROS temperature feedback only.")
    parser.add_argument("--duration", type=float, default=15.0)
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
        client.exec_command("mkdir -p " + shlex.quote(REMOTE_DIR), timeout=10)[1].channel.recv_exit_status()
        sftp = client.open_sftp()
        try:
            sftp.put(str(LOCAL_CAPTURE), REMOTE_CAPTURE)
            sftp.chmod(REMOTE_CAPTURE, 0o700)
        finally:
            sftp.close()
        command = (
            "bash -lc "
            + shlex.quote(
                "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
                f"exec python3 -u {shlex.quote(REMOTE_CAPTURE)} --duration {args.duration:.3f}"
            )
        )
        _stdin, stdout, stderr = client.exec_command(command, timeout=args.duration + 20)
        output = (stdout.read() + stderr.read()).decode("utf-8", errors="replace")
        code = stdout.channel.recv_exit_status()
        print(f"TEMPERATURE_CAPTURE_EXIT={code}", flush=True)
        print(output, end="", flush=True)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
