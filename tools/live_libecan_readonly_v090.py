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


LOCAL_SOURCE = ROOT / "payload" / "cd1_ecan_feedback_reader.cpp"
REMOTE_DIR = "/home/user/swing-leg-libecan-v090"
REMOTE_SOURCE = REMOTE_DIR + "/cd1_ecan_feedback_reader.cpp"
REMOTE_BINARY = REMOTE_DIR + "/cd1_ecan_feedback_reader"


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
        "cd1_ecan_feedback_reader.cpp -o cd1_ecan_feedback_reader.upload "
        "-L/opt/robot/lib -Wl,-rpath,/opt/robot/lib "
        "-lecanmaster -llog4cplus -pthread && "
        "chmod 700 cd1_ecan_feedback_reader.upload && "
        "mv -f cd1_ecan_feedback_reader.upload cd1_ecan_feedback_reader && "
        "file cd1_ecan_feedback_reader && ldd cd1_ecan_feedback_reader"
    )
    code, output = run_command(client, script, timeout=60)
    print(f"LIBECAN_BUILD_EXIT={code}\n{output}", flush=True)
    if code != 0 or "libecanmaster.so" not in output:
        raise RuntimeError("libecanmaster reader build failed")


def read_direct(
    client, profile: dict[str, object], *, enable_model: str = "NULL"
) -> str:
    stop_script = (
        "sudo -n systemctl stop robot_server.service motion_master.service; "
        "i=0; while test $i -lt 20; do "
        "m=$(systemctl is-active motion_master.service 2>/dev/null || true); "
        "r=$(systemctl is-active robot_server.service 2>/dev/null || true); "
        "test \"$m\" != active && test \"$r\" != active && break; "
        "sleep 0.25; i=$((i+1)); done; "
        "echo SERVICES_STOPPED "
        "motion_master=$(systemctl is-active motion_master.service 2>/dev/null || true) "
        "robot_server=$(systemctl is-active robot_server.service 2>/dev/null || true)"
    )
    try:
        code, output = sudo_command(client, profile, stop_script, timeout=20)
        print(f"LIBECAN_STOP_EXIT={code}\n{output}", flush=True)
        if code != 0:
            raise RuntimeError("failed to release ECAN services")
        run_script = (
            "sudo -n timeout --signal=INT --kill-after=3s 10s "
            + shlex.quote(REMOTE_BINARY)
            + " "
            + shlex.quote(enable_model)
        )
        code, output = sudo_command(client, profile, run_script, timeout=18)
        print(f"LIBECAN_READ_EXIT={code}\n{output}", flush=True)
        if code != 0 or "READER_DONE" not in output or "J index=" not in output:
            raise RuntimeError("libecanmaster did not return joint feedback")
        return output
    finally:
        restore_services(client, profile)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Read CD1 ECAN feedback without issuing a joint command."
    )
    parser.add_argument(
        "--enable-model",
        choices=("NULL", "CD1"),
        default="NULL",
        help="SDK listener handshake; this reader never calls SetJointsCMD",
    )
    args = parser.parse_args()
    client, profile = connect(True)
    print(f"LIBECAN_CONNECTED host={profile['selected_host']}", flush=True)
    try:
        status(client)
        build(client)
        read_direct(client, profile, enable_model=args.enable_model)
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
