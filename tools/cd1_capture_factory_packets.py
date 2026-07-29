from __future__ import annotations

import hashlib
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command, sudo_script


BINARY = ROOT.parent / "swing-leg-test-260603" / "swing_leg_run"
CONFIG = ROOT / "payload" / "cd1_direct_test_config.txt"
REMOTE_DIR = "/home/user/swing-leg-packet-capture"


def main() -> int:
    feedback_only = "--feedback" in sys.argv
    socket_flow = "--socket-flow" in sys.argv
    summary_mode = "--summary" in sys.argv
    fast_mode = "--fast" in sys.argv
    binary = ROOT / "payload" / "swing_leg_run_fast" if fast_mode else BINARY
    client, profile = connect()
    try:
        code, output = run_command(
            client,
            "mkdir -p -- " + shlex.quote(REMOTE_DIR),
            timeout=15,
        )
        if code:
            raise RuntimeError(output)
        sftp = client.open_sftp()
        try:
            sftp.put(str(binary), REMOTE_DIR + "/swing_leg_run")
            sftp.put(str(CONFIG), REMOTE_DIR + "/swing_leg_run.ini")
            sftp.chmod(REMOTE_DIR + "/swing_leg_run", 0o700)
            sftp.chmod(REMOTE_DIR + "/swing_leg_run.ini", 0o600)
        finally:
            sftp.close()

        expected = hashlib.sha256(binary.read_bytes()).hexdigest()
        code, output = run_command(
            client,
            "test \"$(sha256sum " + shlex.quote(REMOTE_DIR + "/swing_leg_run")
            + " | awk '{print $1}')\" = " + shlex.quote(expected)
            + "; systemctl is-active motion_master.service robot_server.service",
            timeout=20,
        )
        print("PRECHECK\n" + output)
        if code:
            raise RuntimeError("capture precheck failed")

        trace_calls = (
            "socket,ioctl,fcntl,epoll_create1,epoll_ctl,sendto,recvfrom"
            if socket_flow
            else ("sendto,recvfrom" if summary_mode else ("recvfrom" if feedback_only else "sendto"))
        )
        duration = "20s" if summary_mode else ("2.5s" if (feedback_only or socket_flow) else "7s")
        if summary_mode:
            packet_filter = (
                "echo INIT_SEND=$(grep -h 'sendto(4' trace* 2>/dev/null | grep -c '\\\\x11\\\\xb2'); "
                "echo JOINT_SEND=$(grep -h 'sendto(4' trace* 2>/dev/null | grep -c '\\\\x12\\\\x89'); "
                "echo FEEDBACK_RECV=$(grep -h 'recvfrom(4' trace* 2>/dev/null | grep -c '= 452$'); "
                "echo ACTIVE_SEND=$(grep -h 'sendto(4' trace* 2>/dev/null | grep '\\\\x12\\\\x89' | "
                "grep -c '\\\\x04\\\\x00\\\\x00\\\\x00'); "
                "echo LAST_ACTIVE; grep -h 'sendto(4' trace* 2>/dev/null | grep '\\\\x12\\\\x89' | "
                "grep '\\\\x04\\\\x00\\\\x00\\\\x00' | tail -1 | cut -c1-900"
            )
        elif socket_flow:
            packet_filter = (
                "echo SOCKETS; grep -h -E 'socket\\(AF_PACKET|SIOCGIF|fcntl\\(|epoll_' trace* "
                "2>/dev/null | head -160; "
                "echo ECAN_SEND; grep -h 'sendto(' trace* 2>/dev/null | "
                "grep -E '\\\\x44\\\\x52|AF_PACKET' | head -12; "
                "echo ECAN_RECEIVE; grep -h 'recvfrom(' trace* 2>/dev/null | "
                "grep -E '= 452$|\\\\xff\\\\xff\\\\xff\\\\xff\\\\xff\\\\xff' | head -12"
            )
        elif feedback_only:
            packet_filter = (
                "grep -h 'recvfrom(' trace* 2>/dev/null | "
                "grep -E '= 452$|\\\\xff\\\\xff\\\\xff\\\\xff\\\\xff\\\\xff' | head -20"
            )
        else:
            packet_filter = "grep -h 'sendto(' trace* 2>/dev/null | head -200"
        script = (
            "cd " + shlex.quote(REMOTE_DIR) + "; "
            "rm -f trace trace.*; "
            "set +e; sudo -n timeout --signal=INT --kill-after=2s " + duration + " "
            "strace -ff -xx -s 4096 -e trace=" + trace_calls + " -o trace ./swing_leg_run; "
            "rc=$?; echo CAPTURE_RC=$rc; "
            + packet_filter + "; "
            "exit 0"
        )
        code, output = sudo_script(client, profile, script, timeout=15)
        print("PACKETS\n" + output)
        if code:
            raise RuntimeError("packet capture command failed")

        code, output = run_command(
            client,
            "systemctl is-active motion_master.service robot_server.service; "
            "pgrep -af swing_leg_run || true",
            timeout=15,
        )
        print("POSTCHECK\n" + output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
