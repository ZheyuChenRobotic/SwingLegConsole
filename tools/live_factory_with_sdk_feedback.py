from __future__ import annotations

import argparse
import shlex
import sys
import time
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from tools.live_cd1_cycle_acceptance_v090 import connect, status
from tools.live_factory_isolated_joint_v090 import run_isolated, stage_and_build


LOCAL_CAPTURE = ROOT / "payload" / "cd1_feedback_capture.txt"
REMOTE_CAPTURE = "/home/user/swing-leg-test/cd1_feedback_capture.txt"


def connect_control() -> paramiko.SSHClient:
    settings = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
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
    return client


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run one isolated CD1 wheel while capturing joint feedback on the control node."
    )
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument("--seconds", type=float, default=12.0)
    parser.add_argument("--wheel-speed", type=float, default=0.5)
    args = parser.parse_args()
    if not 8.0 <= args.seconds <= 60.0:
        parser.error("--seconds must be between 8 and 60")
    if not 0.05 <= args.wheel_speed <= 1.0:
        parser.error("--wheel-speed must be between 0.05 and 1.0 for calibration")
    capture_duration = args.seconds + 20.0

    identity, profile = connect(True)
    control = connect_control()
    try:
        print(
            "DUAL_NODE_CONNECTED identity=10.21.33.103 control=10.21.33.106 "
            f"leg={args.leg} joint=4 target_speed={args.wheel_speed:.3f}",
            flush=True,
        )
        status(identity)
        stage_and_build(identity)
        control.exec_command("mkdir -p /home/user/swing-leg-test", timeout=10)[1].channel.recv_exit_status()
        sftp = control.open_sftp()
        try:
            sftp.put(str(LOCAL_CAPTURE), REMOTE_CAPTURE)
            sftp.chmod(REMOTE_CAPTURE, 0o700)
        finally:
            sftp.close()

        channel = control.get_transport().open_session(timeout=10)
        channel.settimeout(capture_duration + 15.0)
        capture_command = (
            "bash -lc "
            + shlex.quote(
                "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
                f"exec python3 -u {shlex.quote(REMOTE_CAPTURE)} "
                f"--duration {capture_duration:.3f}"
            )
        )
        channel.exec_command(capture_command)
        time.sleep(1.0)
        run_isolated(
            identity,
            profile,
            leg=args.leg,
            joint=4,
            seconds=args.seconds,
            wheel_speed=args.wheel_speed,
            position_amplitude=0.03,
            position_frequency=0.10,
            body_kp=400,
            body_kd=20,
            joint23_kp=800,
            joint23_kd=40,
        )
        output = bytearray()
        error = bytearray()
        while not channel.exit_status_ready() or channel.recv_ready() or channel.recv_stderr_ready():
            if channel.recv_ready():
                output.extend(channel.recv(65536))
            if channel.recv_stderr_ready():
                error.extend(channel.recv_stderr(65536))
            if not channel.exit_status_ready():
                time.sleep(0.05)
        code = channel.recv_exit_status()
        print(
            f"SDK_CAPTURE_EXIT={code}\n"
            + (output + error).decode("utf-8", errors="replace"),
            flush=True,
        )
        return code
    finally:
        control.close()
        identity.close()


if __name__ == "__main__":
    raise SystemExit(main())
