from __future__ import annotations

import json
import os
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


def main() -> None:
    client, profile = connect()
    command = r'''
echo MODEL_MARKERS
dpkg-query -W -f='${Package} ${Version}\n' bsp-cd1-v1-3 motion_master ecan-master 2>/dev/null || true
echo SERIAL_DEVICE
command -v minicom || true
ls -l /dev/ttyS0 2>&1 || true
echo SERIAL_USERS
fuser -v /dev/ttyS0 2>&1 || true
echo SERIAL_LOCKS
ls -l /run/lock/LCK..ttyS0 /var/lock/LCK..ttyS0 2>&1 || true
echo SERVICES
systemctl show motion_master.service robot_server.service ecan_master.service \
  -p Id -p LoadState -p ActiveState -p SubState --no-pager 2>/dev/null || true
'''
    _stdin, stdout, stderr = client.exec_command(command, timeout=15)
    print(stdout.read().decode("utf-8", errors="replace"), end="")
    error_text = stderr.read().decode("utf-8", errors="replace")
    if error_text:
        print(error_text, end="")
    client.close()


if __name__ == "__main__":
    main()
