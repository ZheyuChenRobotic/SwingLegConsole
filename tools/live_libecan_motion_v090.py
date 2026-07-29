from __future__ import annotations

import argparse
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    connect,
    restore_services,
    run_command,
    status,
    sudo_command,
)


LOCAL_SOURCE = ROOT / "payload" / "cd1_libecan_single_joint.cpp"
REMOTE_DIR = "/home/user/swing-leg-libecan-v090"
REMOTE_SOURCE = REMOTE_DIR + "/cd1_libecan_single_joint.cpp"
REMOTE_BINARY = REMOTE_DIR + "/cd1_libecan_single_joint"


def build(client) -> None:
    code, output = run_command(
        client, "umask 077 && mkdir -p -- " + shlex.quote(REMOTE_DIR), timeout=15
    )
    if code != 0:
        raise RuntimeError(output or "remote directory creation failed")
    sftp = client.open_sftp()
    try:
        sftp.put(str(LOCAL_SOURCE), REMOTE_SOURCE)
        sftp.chmod(REMOTE_SOURCE, 0o600)
    finally:
        sftp.close()
    script = (
        f"cd -- {shlex.quote(REMOTE_DIR)} && "
        "g++ -std=c++17 -O2 -Wall -Wextra -pedantic "
        "cd1_libecan_single_joint.cpp -o cd1_libecan_single_joint.upload "
        "-L/opt/robot/lib -Wl,-rpath,/opt/robot/lib "
        "-lecanmaster -llog4cplus -pthread && "
        "chmod 700 cd1_libecan_single_joint.upload && "
        "mv -f cd1_libecan_single_joint.upload cd1_libecan_single_joint && "
        "file cd1_libecan_single_joint && ldd cd1_libecan_single_joint"
    )
    code, output = run_command(client, script, timeout=60)
    print(f"LIBECAN_MOTION_BUILD_EXIT={code}\n{output}", flush=True)
    if code != 0 or "libecanmaster.so" not in output:
        raise RuntimeError("libecanmaster motion controller build failed")


def move(
    client,
    profile: dict[str, object],
    *,
    joint: int,
    duration: float,
    amplitude: float,
    wheel_speed: float,
) -> str:
    stop_script = (
        "sudo -n systemctl stop robot_server.service motion_master.service; "
        "i=0; while test $i -lt 20; do "
        "m=$(systemctl is-active motion_master.service 2>/dev/null || true); "
        "r=$(systemctl is-active robot_server.service 2>/dev/null || true); "
        "test \"$m\" != active && test \"$r\" != active && break; "
        "sleep 0.25; i=$((i+1)); done; "
        "echo LIBECAN_BUS_OWNED "
        "motion_master=$(systemctl is-active motion_master.service 2>/dev/null || true) "
        "robot_server=$(systemctl is-active robot_server.service 2>/dev/null || true)"
    )
    try:
        code, output = sudo_command(client, profile, stop_script, timeout=20)
        print(f"LIBECAN_MOTION_STOP_EXIT={code}\n{output}", flush=True)
        if code != 0:
            raise RuntimeError("failed to release ECAN services")
        timeout_seconds = int(duration) + 24
        command = (
            f"sudo -n timeout --signal=INT --kill-after=3s {timeout_seconds}s "
            f"{shlex.quote(REMOTE_BINARY)} "
            f"--joint {joint} --duration {duration:.3f} "
            f"--amplitude {amplitude:.3f} --frequency 0.20 "
            "--kp 80 --kd 4 "
            f"--wheel-speed {wheel_speed:.3f} --wheel-kd 1"
        )
        code, output = sudo_command(
            client, profile, command, timeout=timeout_seconds + 8
        )
        print(f"LIBECAN_MOTION_RUN_EXIT={code}\n{output}", flush=True)
        if code != 0 or "LIBECAN_DONE" not in output:
            raise RuntimeError("libecanmaster motion controller failed")
        return output
    finally:
        cleanup = (
            "pids=$(pgrep -f '[c]d1_libecan_single_joint' 2>/dev/null || true); "
            "for pid in $pids; do sudo -n kill -INT \"$pid\" 2>/dev/null || true; done; "
            "sleep 0.3; "
            "pids=$(pgrep -f '[c]d1_libecan_single_joint' 2>/dev/null || true); "
            "for pid in $pids; do sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; "
            "echo LIBECAN_MOTION_CLEAN"
        )
        clean_code, clean_output = sudo_command(
            client, profile, cleanup, timeout=12
        )
        print(f"LIBECAN_MOTION_CLEAN_EXIT={clean_code}\n{clean_output}", flush=True)
        restore_services(client, profile)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--joint", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--amplitude", type=float, default=0.10)
    parser.add_argument("--wheel-speed", type=float, default=1.0)
    args = parser.parse_args()
    if not 2.0 <= args.duration <= 120.0:
        parser.error("--duration must be between 2 and 120")
    if not 0.002 <= args.amplitude <= 0.10:
        parser.error("--amplitude must be between 0.002 and 0.10")
    if not 0.05 <= args.wheel_speed <= 3.0:
        parser.error("--wheel-speed must be between 0.05 and 3.0")

    client, profile = connect(True)
    print(f"LIBECAN_MOTION_CONNECTED host={profile['selected_host']}", flush=True)
    try:
        status(client)
        build(client)
        move(
            client,
            profile,
            joint=args.joint,
            duration=args.duration,
            amplitude=args.amplitude,
            wheel_speed=args.wheel_speed,
        )
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
