from __future__ import annotations

import hashlib
import shlex
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command, sudo_script


LOCAL_BINARY = ROOT / "payload" / "swing_leg_run_prewarm"
LOCAL_CONFIG = ROOT / "payload" / "cd1_direct_test_config.txt"
REMOTE_DIR = "/home/user/swing-leg-test-prewarm"
REMOTE_BINARY = REMOTE_DIR + "/swing_leg_run"
REMOTE_CONFIG = REMOTE_DIR + "/swing_leg_run.ini"
PID_FILE = REMOTE_DIR + "/.swing_leg_run.pid"
MOTION_SECONDS = 6.0


def deploy(client) -> None:
    code, output = run_command(client, f"umask 077; mkdir -p {shlex.quote(REMOTE_DIR)}")
    if code:
        raise RuntimeError(output)
    sftp = client.open_sftp()
    try:
        sftp.put(str(LOCAL_BINARY), REMOTE_BINARY + ".upload")
        sftp.chmod(REMOTE_BINARY + ".upload", 0o755)
        sftp.posix_rename(REMOTE_BINARY + ".upload", REMOTE_BINARY)
        sftp.put(str(LOCAL_CONFIG), REMOTE_CONFIG + ".upload")
        sftp.chmod(REMOTE_CONFIG + ".upload", 0o600)
        sftp.posix_rename(REMOTE_CONFIG + ".upload", REMOTE_CONFIG)
    finally:
        sftp.close()
    expected = hashlib.sha256(LOCAL_BINARY.read_bytes()).hexdigest()
    code, output = run_command(
        client,
        f"test \"$(sha256sum {shlex.quote(REMOTE_BINARY)} | awk '{{print $1}}')\" = {expected}",
    )
    if code:
        raise RuntimeError(output or "binary upload verification failed")


def stop_and_restore(client, profile) -> None:
    script = (
        "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
        "sudo -n kill -CONT $pid 2>/dev/null || true; sudo -n kill -INT $pid 2>/dev/null || true; done; "
        "i=0; while test -n \"$(pgrep -x swing_leg_run 2>/dev/null)\" && test $i -lt 30; do "
        "sleep 0.1; i=$((i+1)); done; "
        "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do sudo -n kill -TERM $pid; done; "
        "sudo -n systemctl start motion_master.service robot_server.service; "
        "rm -f " + shlex.quote(PID_FILE) + "; "
        "systemctl is-active motion_master.service robot_server.service"
    )
    code, output = sudo_script(client, profile, script, timeout=30)
    print("RESTORE", output, flush=True)
    if code:
        raise RuntimeError("restore failed")


def main() -> int:
    client, profile = connect()
    channel = None
    try:
        deploy(client)
        code, output = run_command(
            client,
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "test \"$(systemctl is-active motion_master.service)\" = active && echo PRECHECK_OK",
        )
        print(output, flush=True)
        if code:
            raise RuntimeError("precheck failed")
        root_script = (
            f"cd {shlex.quote(REMOTE_DIR)}; printf '%s\\n' \"$$\" > {shlex.quote(PID_FILE)}; "
            "exec stdbuf -oL -eL ./swing_leg_run"
        )
        start_command = "exec sudo -S -p '' sh -c " + shlex.quote(root_script)
        prepared_at = time.monotonic()
        channel = client.get_transport().open_session(timeout=15)
        channel.exec_command("sh -lc " + shlex.quote(start_command))
        channel.sendall((profile["sudo_password"] + "\n").encode())
        channel.shutdown_write()

        deadline = time.monotonic() + 8
        pid = ""
        while time.monotonic() < deadline:
            code, output = run_command(
                client,
                f"p=$(cat {shlex.quote(PID_FILE)} 2>/dev/null || true); "
                "test -n \"$p\" && case \"$(ps -o stat= -p $p 2>/dev/null)\" in T*) echo $p;; esac",
                timeout=3,
            )
            if code == 0 and output.strip().isdigit():
                pid = output.strip()
                break
            time.sleep(0.03)
        if not pid:
            raise RuntimeError("controller did not reach prewarmed stop point")
        print(f"PREWARM_READY latency={time.monotonic() - prepared_at:.3f}s pid={pid}", flush=True)

        code, output = sudo_script(
            client,
            profile,
            "sudo -n systemctl stop motion_master.service; "
            "test \"$(systemctl is-active motion_master.service)\" = inactive",
            timeout=20,
        )
        if code:
            raise RuntimeError("exclusive control switch failed: " + output)
        print("READY_FOR_INSTANT_START", flush=True)

        click_at = time.monotonic()
        code, output = sudo_script(client, profile, f"sudo -n kill -CONT {pid}", timeout=5)
        if code:
            raise RuntimeError(output or "resume failed")
        print(f"START_COMMAND_RETURNED latency={time.monotonic() - click_at:.3f}s", flush=True)

        marker = bytearray()
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if channel.recv_ready():
                chunk = channel.recv(65536)
                marker.extend(chunk)
                print(chunk.decode("utf-8", errors="replace"), end="", flush=True)
            if b"!!!" in marker:
                break
            time.sleep(0.005)
        print(f"MOTION_MARKER_LATENCY={time.monotonic() - click_at:.3f}s", flush=True)
        time.sleep(MOTION_SECONDS)
        print("MOTION_WINDOW_COMPLETE", flush=True)
        return 0
    finally:
        try:
            stop_and_restore(client, profile)
        finally:
            if channel is not None:
                channel.close()
            client.close()


if __name__ == "__main__":
    raise SystemExit(main())
