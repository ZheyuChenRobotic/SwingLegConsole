from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import paramiko


SETTINGS_PATH = Path(
    os.environ.get(
        "HOST_TEST_SETTINGS_PATH",
        str(Path.home() / "Desktop" / "host_test_backend_2" / "runtime_settings.json"),
    )
)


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


def read_for(channel: paramiko.Channel, seconds: float) -> str:
    end = time.monotonic() + seconds
    chunks: list[bytes] = []
    while time.monotonic() < end:
        while channel.recv_ready():
            chunks.append(channel.recv(65536))
        time.sleep(0.05)
    while channel.recv_ready():
        chunks.append(channel.recv(65536))
    return b"".join(chunks).decode("utf-8", errors="replace")


def main() -> None:
    client, profile = connect()
    channel: paramiko.Channel | None = None
    try:
        stdin, stdout, stderr = client.exec_command(
            "sudo -S -p '' -v", get_pty=True, timeout=10
        )
        stdin.write(profile["sudo_password"] + "\n")
        stdin.flush()
        exit_code = stdout.channel.recv_exit_status()
        sudo_error = stderr.read().decode("utf-8", errors="replace")
        if exit_code != 0:
            raise RuntimeError(f"sudo validation failed: {sudo_error.strip()}")

        channel = client.invoke_shell(term="xterm", width=180, height=80)
        channel.settimeout(0.0)
        read_for(channel, 0.8)
        channel.send("sudo -S -p '' minicom -D /dev/ttyS0\n")
        time.sleep(0.2)
        channel.send(profile["sudo_password"] + "\n")
        opening = read_for(channel, 3.0)
        print("=== OPEN ===")
        print(opening)
        if "locked" in opening.lower():
            raise RuntimeError("/dev/ttyS0 is locked")

        channel.send("\n")
        wake = read_for(channel, 1.5)
        print("=== WAKE ===")
        print(wake)

        for command, wait_seconds in (
            ("show_all_error_code", 3.0),
            ("show_all_version", 3.0),
            ("show_all_canfd_txrx_count", 2.0),
        ):
            channel.send(command + "\n")
            output = read_for(channel, wait_seconds)
            print(f"=== {command} ===")
            print(output)
    finally:
        if channel is not None:
            try:
                channel.send("\x01x")
                time.sleep(0.2)
                channel.send("\n")
                read_for(channel, 0.5)
            except Exception:
                pass
            channel.close()
        client.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"PROBE_ERROR: {exc}", file=sys.stderr)
        raise
