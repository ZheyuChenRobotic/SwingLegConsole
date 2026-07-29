from __future__ import annotations

import shlex
import sys
import tempfile
import time
from pathlib import Path

import paramiko

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command
from controller.archive import extract_payload
from controller.connection_defaults import load_cd1_connection_defaults


REMOTE_DIR = "/home/user/swing-leg-original"
RUN_SECONDS = 10
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"


def connect_control() -> tuple[paramiko.SSHClient, dict]:
    profile = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        profile["host"],
        port=int(profile["port"]),
        username=profile["username"],
        password=profile["ssh_password"],
        timeout=8,
        auth_timeout=8,
        banner_timeout=8,
    )
    return client, profile


def deploy_original(client) -> str:
    code, output = run_command(
        client,
        f"umask 077 && mkdir -p {shlex.quote(REMOTE_DIR)} && "
        "test \"$(uname -m)\" = aarch64",
        timeout=10,
    )
    if code != 0:
        raise RuntimeError(f"CD1 ARM64 环境检查失败: {output}")

    with tempfile.TemporaryDirectory(prefix="cd1-original-") as temp_dir:
        binary, ini = extract_payload(ARCHIVE, Path(temp_dir))
        sftp = client.open_sftp()
        try:
            remote_binary = REMOTE_DIR + "/swing_leg_run"
            remote_ini = REMOTE_DIR + "/swing_leg_run.ini"
            sftp.put(str(binary), remote_binary)
            sftp.put(str(ini), remote_ini)
            sftp.chmod(remote_binary, 0o755)
            sftp.chmod(remote_ini, 0o600)
        finally:
            sftp.close()

    code, output = run_command(
        client,
        f"cd {shlex.quote(REMOTE_DIR)} && "
        "test \"$(sha256sum swing_leg_run | cut -d' ' -f1)\" = "
        "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d && "
        "ldd ./swing_leg_run 2>&1 && "
        "! ldd ./swing_leg_run 2>&1 | grep -q 'not found'",
        timeout=15,
    )
    if code != 0:
        raise RuntimeError(f"原版程序上传后校验失败: {output}")
    print(
        "TERMINAL_ORIGINAL_DEPLOYED_AND_VERIFIED",
        flush=True,
    )
    return ""


def main() -> int:
    client, profile = connect_control()
    channel = None
    try:
        deploy_original(client)
        code, output = run_command(
            client,
            f"cd {shlex.quote(REMOTE_DIR)} && "
            "echo CONFIG && cat swing_leg_run.ini && "
            "echo BINARY && file swing_leg_run && sha256sum swing_leg_run && "
            "test -x swing_leg_run",
            timeout=12,
        )
        print(output, flush=True)
        if code != 0:
            print("TERMINAL_ORIGINAL_PREPARE_FAILED", flush=True)
            return code or 2

        root_command = (
            f"cd {shlex.quote(REMOTE_DIR)}; "
            f"exec timeout --signal=INT --kill-after=2s {RUN_SECONDS}s "
            "stdbuf -oL -eL ./swing_leg_run"
        )
        command = "exec sudo -S -p '' sh -c " + shlex.quote(root_command)
        channel = client.get_transport().open_session(timeout=12)
        channel.exec_command("sh -lc " + shlex.quote(command))
        channel.sendall((profile["sudo_password"] + "\n").encode("utf-8"))
        channel.shutdown_write()
        started = time.monotonic()
        print("TERMINAL_ORIGINAL_STARTED", flush=True)

        while True:
            if channel.recv_ready():
                print(
                    channel.recv(65536).decode("utf-8", errors="replace"),
                    end="",
                    flush=True,
                )
            if channel.recv_stderr_ready():
                print(
                    channel.recv_stderr(65536).decode("utf-8", errors="replace"),
                    end="",
                    flush=True,
                )
            if (
                channel.exit_status_ready()
                and not channel.recv_ready()
                and not channel.recv_stderr_ready()
            ):
                break
            time.sleep(0.02)

        exit_code = channel.recv_exit_status()
        print(
            f"TERMINAL_ORIGINAL_FINISHED exit={exit_code} "
            f"elapsed={time.monotonic() - started:.3f}s",
            flush=True,
        )
        return 0 if exit_code in {0, 124, 130} else exit_code
    finally:
        if channel is not None:
            channel.close()
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
