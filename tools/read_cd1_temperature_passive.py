from __future__ import annotations

"""Read all CD1 temperatures while a vendor feedback-only session is active."""

import argparse
import shlex
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    FACTORY_BINARY,
    FACTORY_CONFIG,
    FACTORY_DIR,
    connect,
    restore_services,
    run_command,
    sudo_command,
)
from tools.live_factory_isolated_joint_v090 import REMOTE_ISOLATOR, stage_and_build


LOCAL_CAPTURE = ROOT / "payload" / "cd1_temperature_capture.py"
REMOTE_CAPTURE = FACTORY_DIR + "/cd1_temperature_capture.py"


def read_channel(channel) -> tuple[int, str]:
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
        description="Read 16 CD1 temperatures with all motor outputs held passive."
    )
    parser.add_argument("--duration", type=int, default=30)
    args = parser.parse_args()
    if not 15 <= args.duration <= 120:
        parser.error("--duration must be between 15 and 120")

    client, profile = connect(True)
    try:
        stage_and_build(client)
        sftp = client.open_sftp()
        try:
            sftp.put(str(LOCAL_CAPTURE), REMOTE_CAPTURE)
            sftp.chmod(REMOTE_CAPTURE, 0o700)
        finally:
            sftp.close()
        precheck = (
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "test \"$(systemctl is-active motion_master.service)\" = active && "
            "test \"$(systemctl is-active robot_server.service)\" = active && "
            "ip -brief link show eth1 | grep -q LOWER_UP && "
            "echo PASSIVE_TEMP_PRECHECK_OK"
        )
        code, output = run_command(client, precheck, timeout=15)
        print(output, flush=True)
        if code != 0 or "PASSIVE_TEMP_PRECHECK_OK" not in output:
            return 2

        capture = client.get_transport().open_session(timeout=10)
        capture.settimeout(args.duration + 20)
        capture_command = "bash -lc " + shlex.quote(
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            f"exec python3 -u {shlex.quote(REMOTE_CAPTURE)} --duration {args.duration}"
        )
        capture.exec_command(capture_command)
        time.sleep(1.0)
        command = (
            f"cd {FACTORY_DIR}; "
            "sed -i -E 's/^enable_legs_mask=.*/enable_legs_mask=0xF/' "
            f"{FACTORY_CONFIG}; "
            f"sudo -n timeout --signal=INT --kill-after=3s {args.duration}s "
            "env "
            f"LD_PRELOAD={REMOTE_ISOLATOR} "
            "CD1_OBSERVE_ONLY=1 "
            "CD1_ISOLATE_LEG=1 CD1_LEGS_MASK=15 "
            "CD1_ISOLATE_JOINT=1 CD1_JOINTS_MASK=15 "
            f"{FACTORY_BINARY}; rc=$?; echo PASSIVE_TEMP_SESSION_EXIT=$rc; exit 0"
        )
        code, output = sudo_command(client, profile, command, timeout=args.duration + 20)
        print(f"PASSIVE_TEMP_COMMAND_EXIT={code}", flush=True)
        print(output, flush=True)
        capture_code, capture_output = read_channel(capture)
        print(f"PASSIVE_TEMP_CAPTURE_EXIT={capture_code}", flush=True)
        print(capture_output, end="", flush=True)
        return 0 if code == 0 and capture_code == 0 and "TEMP_CAPTURE_FRAMES=" in capture_output else 3
    finally:
        restore_services(client, profile)
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
