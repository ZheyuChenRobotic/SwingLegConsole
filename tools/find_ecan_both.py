from __future__ import annotations

import json
import os
import shlex
from pathlib import Path

import paramiko


SETTINGS = Path(
    os.environ.get(
        "HOST_TEST_SETTINGS_PATH",
        str(Path.home() / "Desktop" / "host_test_backend_2" / "runtime_settings.json"),
    )
)


def main() -> int:
    data = json.loads(SETTINGS.read_text(encoding="utf-8"))
    profile = data["model_profiles"]["M20"]
    password = profile["ssh_password"]
    sudo_password = profile["sudo_password"]
    found = False
    for host in ("10.21.33.103", "10.21.33.106"):
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            client.connect(
                host,
                username="user",
                password=password,
                timeout=5,
                auth_timeout=5,
                banner_timeout=5,
            )
            command = (
                "sudo -S -p '' sh -lc "
                + shlex.quote(
                    "find / -type f "
                    "\\( -name 'libecanmaster.so' -o -name 'libecanmaster.so.*' \\) "
                    "2>/dev/null | head -20"
                )
            )
            stdin, stdout, stderr = client.exec_command(command, timeout=25)
            stdin.write(sudo_password + "\n")
            stdin.flush()
            stdin.channel.shutdown_write()
            code = stdout.channel.recv_exit_status()
            output = stdout.read().decode("utf-8", errors="replace").strip()
            print(f"HOST={host} EXIT={code}")
            print(output or "NOT_FOUND")
            found = found or bool(output)
        except Exception as error:
            print(f"HOST={host} ERROR={error}")
        finally:
            client.close()
    return 0 if found else 2


if __name__ == "__main__":
    raise SystemExit(main())
