from __future__ import annotations

import json
import os
import shlex
import sys
import time
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
SETTINGS_PATH = Path(
    os.environ.get(
        "HOST_TEST_SETTINGS_PATH",
        str(Path.home() / "Desktop" / "host_test_backend_2" / "runtime_settings.json"),
    )
)
ARCHIVE_PATH = ROOT / "resources" / "swing-leg-test-260603.zip"
PAYLOAD_DIR = ROOT / ".runtime_cd1_probe"
REMOTE_DIR = "/home/user/swing-leg-test"
RUN_SECONDS = 8.0


def connect() -> tuple[paramiko.SSHClient, dict]:
    payload = json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
    profiles = payload["model_profiles"]
    last_error: Exception | None = None
    seen_passwords: set[str] = set()
    for name in ("CD1", "M20", "M20S"):
        profile = profiles[name]
        password = profile["ssh_password"]
        if password in seen_passwords:
            continue
        seen_passwords.add(password)
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            client.connect(
                profile["ssh_host"],
                username=profile["ssh_username"],
                password=password,
                timeout=8,
                auth_timeout=8,
                banner_timeout=8,
            )
        except Exception as exc:
            client.close()
            last_error = exc
            continue
        return client, profile
    raise RuntimeError("All configured SSH credentials failed") from last_error


def run_command(
    client: paramiko.SSHClient,
    command: str,
    *,
    timeout: float = 20,
    stdin_text: str = "",
) -> tuple[int, str]:
    stdin, stdout, stderr = client.exec_command(command, timeout=timeout)
    channel = stdout.channel
    channel.settimeout(timeout)
    if stdin_text:
        stdin.write(stdin_text)
        stdin.flush()
    stdin.channel.shutdown_write()
    stdout_buffer = bytearray()
    stderr_buffer = bytearray()
    deadline = time.monotonic() + timeout
    try:
        while True:
            if channel.recv_ready():
                stdout_buffer.extend(channel.recv(65536))
            if channel.recv_stderr_ready():
                stderr_buffer.extend(channel.recv_stderr(65536))
            if (
                channel.exit_status_ready()
                and not channel.recv_ready()
                and not channel.recv_stderr_ready()
            ):
                break
            if time.monotonic() >= deadline:
                partial = (stdout_buffer + stderr_buffer).decode(
                    "utf-8",
                    errors="replace",
                )
                raise TimeoutError(
                    f"remote command timed out after {timeout:.1f}s\n{partial}"
                )
            time.sleep(0.02)
        code = channel.recv_exit_status()
    finally:
        channel.close()
    output = (stdout_buffer + stderr_buffer).decode(
        "utf-8",
        errors="replace",
    )
    return code, output.strip()


def sudo_script(
    client: paramiko.SSHClient,
    profile: dict,
    script: str,
    *,
    timeout: float = 30,
) -> tuple[int, str]:
    command = "sh -lc " + shlex.quote(
        "set -e; sudo -S -p '' -v; " + script
    )
    return run_command(
        client,
        command,
        timeout=timeout,
        stdin_text=profile["sudo_password"] + "\n",
    )


def prepare_payload() -> tuple[Path, Path]:
    from controller.archive import extract_payload, inspect_archive, render_ini

    info = inspect_archive(ARCHIVE_PATH)
    print(
        "PACKAGE "
        f"arch={info['architecture']} binary_sha256={info['binary_sha256']}"
    )
    binary, ini = extract_payload(ARCHIVE_PATH, PAYLOAD_DIR)
    ini.write_text(
        render_ini(
            {
                "kp": 800,
                "kd": 40,
                "kp1": 0,
                "kd1": 0,
                "swing_freq": 0.5,
                "hipx_pos_list": "0,-0.174,-0.174,0,0.124,0.124",
                # 腿 1、腿 2、腿 4；明确排除异常的腿 3。
                "enable_legs_mask": "0xB",
            }
        ),
        encoding="utf-8",
        newline="\n",
    )
    return binary, ini


def upload_and_validate(
    client: paramiko.SSHClient,
    binary: Path,
    ini: Path,
) -> None:
    code, output = run_command(
        client,
        f"umask 077 && mkdir -p -- {shlex.quote(REMOTE_DIR)}",
    )
    if code != 0:
        raise RuntimeError(f"remote directory creation failed: {output}")
    sftp = client.open_sftp()
    try:
        remote_binary = REMOTE_DIR + "/swing_leg_run"
        remote_ini = REMOTE_DIR + "/swing_leg_run.ini"
        sftp.put(str(binary), remote_binary)
        sftp.put(str(ini), remote_ini)
        sftp.chmod(remote_binary, 0o755)
        sftp.chmod(remote_ini, 0o644)
    finally:
        sftp.close()
    code, output = run_command(
        client,
        f"cd -- {shlex.quote(REMOTE_DIR)} && "
        "echo CONFIG && cat swing_leg_run.ini && "
        "echo DEPENDENCIES && ldd ./swing_leg_run 2>&1 && "
        "echo INTERFACE && ip -brief link show eth1",
        timeout=25,
    )
    print(output)
    if code != 0 or "not found" in output.lower():
        raise RuntimeError("package dependency/interface validation failed")


def stop_probe(client: paramiko.SSHClient, profile: dict) -> str:
    script = (
        f"pidfile={shlex.quote(REMOTE_DIR + '/.swing_leg_run.pid')}; "
        "if test -r \"$pidfile\"; then "
        "pid=$(cat \"$pidfile\"); "
        "case \"$pid\" in (*[!0-9]*|'') exit 2;; esac; "
        f"expected=$(readlink -f -- {shlex.quote(REMOTE_DIR + '/swing_leg_run')}); "
        "actual=$(sudo -n readlink -f -- \"/proc/$pid/exe\" 2>/dev/null || true); "
        "if test \"$actual\" = \"$expected\"; then "
        "sudo -n kill -INT \"$pid\" 2>/dev/null || true; i=0; "
        "while sudo -n kill -0 \"$pid\" 2>/dev/null && test $i -lt 30; do "
        "sleep 0.1; i=$((i+1)); done; "
        "sudo -n kill -TERM \"$pid\" 2>/dev/null || true; "
        "fi; sudo -n rm -f -- \"$pidfile\"; fi; echo PROBE_STOPPED"
    )
    _code, output = sudo_script(client, profile, script, timeout=20)
    return output


def main() -> None:
    binary, ini = prepare_payload()
    client, profile = connect()
    run_channel: paramiko.Channel | None = None
    services_stopped = False
    try:
        upload_and_validate(client, binary, ini)
        code, output = run_command(
            client,
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "systemctl is-active motion_master.service robot_server.service",
        )
        print("PRE_START", output)
        if code != 0:
            raise RuntimeError("pre-start process/service check failed")

        code, output = sudo_script(
            client,
            profile,
            "sudo -n systemctl stop robot_server.service; "
            "sudo -n systemctl stop motion_master.service; "
            "test \"$(systemctl is-active robot_server.service)\" = inactive; "
            "test \"$(systemctl is-active motion_master.service)\" = inactive; "
            "echo CD1_SERVICES_STOPPED",
            timeout=35,
        )
        print(output)
        if code != 0:
            raise RuntimeError("failed to stop CD1 services")
        services_stopped = True

        root_start_script = (
            f"cd -- {shlex.quote(REMOTE_DIR)}; "
            "printf '%s\\n' \"$$\" > .swing_leg_run.pid; "
            "exec ./swing_leg_run"
        )
        start_script = "exec sudo -S -p '' sh -c " + shlex.quote(root_start_script)
        run_channel = client.get_transport().open_session(timeout=15)
        run_channel.exec_command("sh -lc " + shlex.quote(start_script))
        run_channel.sendall((profile["sudo_password"] + "\n").encode("utf-8"))
        run_channel.shutdown_write()
        print("MOTION_PROBE_STARTED legs=1,2,4 duration=8s")

        deadline = time.monotonic() + RUN_SECONDS
        while time.monotonic() < deadline:
            if run_channel.recv_ready():
                sys.stdout.buffer.write(run_channel.recv(65536))
                sys.stdout.buffer.flush()
            if run_channel.recv_stderr_ready():
                sys.stdout.buffer.write(run_channel.recv_stderr(65536))
                sys.stdout.buffer.flush()
            if run_channel.exit_status_ready():
                break
            time.sleep(0.05)
        print("\n" + stop_probe(client, profile))
        end_wait = time.monotonic() + 5
        while time.monotonic() < end_wait and not run_channel.exit_status_ready():
            time.sleep(0.05)
        if run_channel.recv_ready():
            sys.stdout.buffer.write(run_channel.recv(65536))
        if run_channel.recv_stderr_ready():
            sys.stdout.buffer.write(run_channel.recv_stderr(65536))
        if run_channel.exit_status_ready():
            print(f"MOTION_PROBE_EXIT={run_channel.recv_exit_status()}")
        else:
            print("MOTION_PROBE_EXIT=timeout-after-stop")
    finally:
        if run_channel is not None:
            run_channel.close()
        try:
            print(stop_probe(client, profile))
        except Exception as exc:
            print(f"STOP_CLEANUP_WARNING={exc}")
        if services_stopped:
            code, output = sudo_script(
                client,
                profile,
                "sudo -n systemctl start motion_master.service; "
                "sudo -n systemctl start robot_server.service; "
                "systemctl is-active motion_master.service robot_server.service",
                timeout=45,
            )
            print("RESTORE", output)
            if code != 0:
                print("RESTORE_FAILED", file=sys.stderr)
        client.close()


if __name__ == "__main__":
    main()
