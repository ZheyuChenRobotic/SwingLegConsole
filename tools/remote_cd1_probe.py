from __future__ import annotations

import json
import getpass
import os
import sys
from pathlib import Path

import paramiko


SETTINGS_PATH = Path(
    os.environ.get(
        "HOST_TEST_SETTINGS_PATH",
        str(Path.home() / "Desktop" / "host_test_backend_2" / "runtime_settings.json"),
    )
)


def main() -> None:
    payload = json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
    profiles = payload["model_profiles"]
    temporary_password = (
        getpass.getpass("Temporary SSH password: ")
        if "--password-prompt" in sys.argv
        else None
    )

    candidates: list[tuple[str, dict, str]] = []
    if temporary_password is not None:
        candidates.append(("temporary", profiles["CD1"], temporary_password))
    for name in ("CD1", "M20", "M20S"):
        profile = profiles[name]
        candidates.append((name, profile, profile["ssh_password"]))

    client = None
    authenticated_profile = ""
    seen_passwords: set[str] = set()
    last_error: Exception | None = None
    for name, profile, password in candidates:
        if password in seen_passwords:
            continue
        seen_passwords.add(password)
        attempt = paramiko.SSHClient()
        attempt.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            attempt.connect(
                profile["ssh_host"],
                username=profile["ssh_username"],
                password=password,
                timeout=8,
                auth_timeout=8,
                banner_timeout=8,
            )
        except Exception as exc:
            attempt.close()
            last_error = exc
            continue
        client = attempt
        authenticated_profile = name
        break
    if client is None:
        raise RuntimeError("All configured SSH credentials failed") from last_error
    print(f"AUTH_PROFILE={authenticated_profile}")
    command = r'''
printf 'HOST=%s\nARCH=%s\n' "$(hostname)" "$(uname -m)"
for s in rl_deploy.service ecan_master.service; do
  printf '%s active=' "$s"
  systemctl is-active "$s" 2>/dev/null || true
  printf '%s enabled=' "$s"
  systemctl is-enabled "$s" 2>/dev/null || true
done
echo FILES
find /home/user /workspace -maxdepth 4 -type f \( \
  -iname '*swing*' -o -iname '*joint*' -o -iname '*leg*test*' \
\) -print 2>/dev/null | head -200
echo HOME_FILES
find /home/user -maxdepth 3 -type f -print 2>/dev/null | head -200
echo WORKSPACE_FILES
find /workspace -maxdepth 3 -type f -print 2>/dev/null | head -200
echo PACKAGES
dpkg-query -W -f='${Package} ${Version}\n' 2>/dev/null | grep -Ei 'motion|ecan|robot|bsp' | head -200 || true
echo SERVICES
systemctl list-unit-files --type=service --no-pager 2>/dev/null | grep -Ei 'motion|ecan|robot|deploy|master' | head -200 || true
echo CONTROL_FILES
find /usr /opt /var/opt -maxdepth 6 -type f \( \
  -iname '*motion*' -o -iname '*ecan*' -o -iname '*joint*' -o -iname '*robot*master*' \
\) -print 2>/dev/null | head -300
echo MOTION_STATUS
for s in motion_master.service robot_server.service ecan_master.service; do
  systemctl show "$s" -p Id -p LoadState -p ActiveState -p SubState -p UnitFileState --no-pager 2>/dev/null || true
done
echo MOTION_UNIT
systemctl cat motion_master.service --no-pager 2>/dev/null || true
echo ECAN_UNIT
systemctl cat ecan_master.service --no-pager 2>/dev/null || true
echo PROCESSES
ps -eo pid,comm,args 2>/dev/null | grep -Ei 'motion_master|ecan-master|robot_server' | grep -v grep || true
echo MOTION_CONFIG
sed -n '1,260p' /var/opt/robot/conf/robot_server/Motion.toml 2>/dev/null || true
echo MOTION_JOURNAL
journalctl -u motion_master.service -n 120 --no-pager 2>/dev/null || true
'''
    _stdin, stdout, stderr = client.exec_command(command, timeout=20)
    sys.stdout.buffer.write(stdout.read())
    error_bytes = stderr.read()
    if error_bytes:
        sys.stdout.buffer.write(error_bytes)
    client.close()


if __name__ == "__main__":
    main()
