from __future__ import annotations

"""Compare an existing robot-side SDK runner with the PC source; never upload."""

import argparse
import hashlib
import shlex
import sys
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from tools.remote_cd1_motion_probe import run_command


LOCAL = ROOT / "payload" / "cd1_joint_motion_test.txt"
REMOTE = "/home/user/swing-leg-test/cd1_joint_motion_test.txt"


def inspect(host: str, settings: dict[str, object]) -> tuple[int, str]:
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(
            host,
            username=str(settings["username"]),
            password=str(settings["ssh_password"]),
            timeout=8,
            auth_timeout=8,
            banner_timeout=8,
            allow_agent=False,
            look_for_keys=False,
        )
        return run_command(
            client,
            "test -r "
            + shlex.quote(REMOTE)
            + " && stat -c 'size=%s mode=%a' "
            + shlex.quote(REMOTE)
            + " && sha256sum "
            + shlex.quote(REMOTE),
            timeout=10,
        )
    finally:
        client.close()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--identity-host", default="10.21.41.1")
    args = parser.parse_args()
    settings = load_cd1_connection_defaults()
    local_hash = hashlib.sha256(LOCAL.read_bytes()).hexdigest()
    print(f"LOCAL sha256={local_hash} size={LOCAL.stat().st_size}")
    result = 0
    for label, host in (
        ("identity", args.identity_host),
        ("control", str(settings["host"])),
    ):
        code, output = inspect(host, settings)
        print(f"{label.upper()} host={host} exit={code}")
        print(output)
        if code != 0 or local_hash not in output:
            result = 2
    return result


if __name__ == "__main__":
    raise SystemExit(main())
