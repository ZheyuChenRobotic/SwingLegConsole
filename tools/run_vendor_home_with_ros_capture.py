from __future__ import annotations

import argparse
import re
import shlex
import sys
import time
from pathlib import Path

import paramiko

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from tools.live_cd1_cycle_acceptance_v090 import (
    connect,
    restore_services,
    run_command,
    sudo_command,
)
from tools.live_factory_isolated_joint_v090 import REMOTE_ISOLATOR, stage_and_build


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


def read_channel(channel: paramiko.Channel) -> tuple[int, str]:
    output = bytearray()
    error = bytearray()
    while not channel.exit_status_ready() or channel.recv_ready() or channel.recv_stderr_ready():
        if channel.recv_ready():
            output.extend(channel.recv(65536))
        if channel.recv_stderr_ready():
            error.extend(channel.recv_stderr(65536))
        if not channel.exit_status_ready():
            time.sleep(0.05)
    return channel.recv_exit_status(), (output + error).decode("utf-8", errors="replace")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run one isolated vendor home sequence and capture its ROS feedback."
    )
    parser.add_argument("--leg", type=int, choices=range(1, 5), required=True)
    parser.add_argument("--joint", type=int, choices=range(1, 4), required=True)
    parser.add_argument("--reverse", action="store_true")
    parser.add_argument("--capture-seconds", type=float, default=35.0)
    parser.add_argument("--skip-stage", action="store_true")
    args = parser.parse_args()
    if not 20.0 <= args.capture_seconds <= 90.0:
        parser.error("--capture-seconds must be between 20 and 90")

    leg_mask = 1 << (args.leg - 1)
    joint_mask = 1 << (args.joint - 1)
    identity, profile = connect(True)
    control = connect_control()
    try:
        if args.skip_stage:
            code, output = run_command(
                identity,
                "test -x " + shlex.quote(REMOTE_ISOLATOR) + " && echo ISOLATOR_REUSED",
                timeout=15,
            )
            print(output, flush=True)
            if code != 0 or "ISOLATOR_REUSED" not in output:
                return 2
        else:
            stage_and_build(identity)
        precheck = (
            "test -z \"$(pgrep -x AutoSetHome2 2>/dev/null)\" && "
            "test \"$(systemctl is-active motion_master.service)\" = active && "
            "test \"$(systemctl is-active robot_server.service)\" = active && "
            "ip -brief link show eth1 | grep -q LOWER_UP && "
            "echo VENDOR_ROS_PRECHECK_OK"
        )
        code, output = run_command(identity, precheck, timeout=15)
        print(output, flush=True)
        if code != 0 or "VENDOR_ROS_PRECHECK_OK" not in output:
            return 2

        control.exec_command("mkdir -p /home/user/swing-leg-test", timeout=10)[1].channel.recv_exit_status()
        sftp = control.open_sftp()
        try:
            sftp.put(str(LOCAL_CAPTURE), REMOTE_CAPTURE)
            sftp.chmod(REMOTE_CAPTURE, 0o700)
        finally:
            sftp.close()
        capture_channel = control.get_transport().open_session(timeout=10)
        capture_channel.settimeout(args.capture_seconds + 15)
        capture_command = "bash -lc " + shlex.quote(
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            f"exec python3 -u {shlex.quote(REMOTE_CAPTURE)} "
            f"--duration {args.capture_seconds:.3f}"
        )
        capture_channel.exec_command(capture_command)
        time.sleep(1.0)

        command = (
            "cd /opt/robot/bin && sudo -n env "
            f"LD_PRELOAD={shlex.quote(REMOTE_ISOLATOR)} "
            f"CD1_ISOLATE_LEG={args.leg} CD1_LEGS_MASK={leg_mask} "
            f"CD1_ISOLATE_JOINT={args.joint} CD1_JOINTS_MASK={joint_mask} "
            "CD1_USE_VENDOR_HOME_SEQUENCE=1 "
            f"CD1_VENDOR_HOME_REVERSE={1 if args.reverse else 0} "
            "timeout --signal=INT --kill-after=5s 45s "
            "stdbuf -oL -eL ./AutoSetHome2; "
            "rc=$?; echo VENDOR_HOME_EXIT=$rc; exit 0"
        )
        code, output = sudo_command(identity, profile, command, timeout=60)
        print(f"VENDOR_HOME_COMMAND_EXIT={code}", flush=True)
        joint_index = (args.leg - 1) * 4 + args.joint - 1
        samples = re.findall(
            rf"Joint {joint_index} Pos ([+-][0-9.]+)  Vel ([+-][0-9.]+)", output
        )
        if samples:
            positions = [float(position) for position, _velocity in samples]
            velocities = [float(velocity) for _position, velocity in samples]
            print(
                f"VENDOR_HOME_STDOUT_FEEDBACK leg={args.leg} joint={args.joint} "
                f"frames={len(samples)} first={positions[0]:+.6f} "
                f"min={min(positions):+.6f} max={max(positions):+.6f} "
                f"last={positions[-1]:+.6f} "
                f"span={max(positions) - min(positions):.6f} "
                f"velocity_abs_max={max(abs(value) for value in velocities):.6f}",
                flush=True,
            )
        else:
            print(
                f"VENDOR_HOME_STDOUT_FEEDBACK leg={args.leg} joint={args.joint} frames=0",
                flush=True,
            )
        capture_code, capture_output = read_channel(capture_channel)
        print(f"ROS_CAPTURE_EXIT={capture_code}\n{capture_output}", flush=True)
        return 0 if code == 0 and capture_code == 0 else 3
    finally:
        try:
            restore_services(identity, profile)
        finally:
            control.close()
            identity.close()


if __name__ == "__main__":
    raise SystemExit(main())
