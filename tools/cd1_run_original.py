from __future__ import annotations

import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


LOCAL_BINARY = ROOT / "payload" / "swing_leg_run_fast"
LOCAL_CONFIG = ROOT / "payload" / "cd1_direct_test_config.txt"
REMOTE_DIR = "/home/user/swing-leg-original"


def main() -> int:
    client, profile = connect()
    try:
        run_command(client, "mkdir -p -- " + shlex.quote(REMOTE_DIR), timeout=10)
        sftp = client.open_sftp()
        try:
            sftp.put(str(LOCAL_BINARY), REMOTE_DIR + "/swing_leg_run")
            sftp.put(str(LOCAL_CONFIG), REMOTE_DIR + "/swing_leg_run.ini")
            sftp.chmod(REMOTE_DIR + "/swing_leg_run", 0o755)
            sftp.chmod(REMOTE_DIR + "/swing_leg_run.ini", 0o600)
        finally:
            sftp.close()

        root_command = (
            "cd " + shlex.quote(REMOTE_DIR) + "; "
            "exec timeout --signal=INT --kill-after=2s 20s ./swing_leg_run"
        )
        command = "sudo -S -p '' sh -c " + shlex.quote(root_command)
        code, output = run_command(
            client,
            command,
            timeout=26,
            stdin_text=profile["sudo_password"] + "\n",
        )
        print(output, flush=True)
        # timeout=124 is the expected end of this bounded factory run.
        return 0 if code in {0, 124, 130} else code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
