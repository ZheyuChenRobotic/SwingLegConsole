from __future__ import annotations

import hashlib
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


LOCAL_CONFIG = ROOT / "payload" / "cd1_direct_test_config.txt"
LOCAL_BINARY = ROOT / "payload" / "swing_leg_run_fast"
REMOTE_CONFIG = "/home/user/swing-leg-test-direct/swing_leg_run.ini"
REMOTE_BINARY = "/home/user/swing-leg-test-direct/swing_leg_run"


def main() -> int:
    if not LOCAL_BINARY.is_file():
        raise RuntimeError("run tools/patch_fast_swing_leg_binary.py first")
    expected = hashlib.sha256(LOCAL_CONFIG.read_bytes()).hexdigest()
    binary_hash = hashlib.sha256(LOCAL_BINARY.read_bytes()).hexdigest()
    client, _profile = connect()
    try:
        code, output = run_command(
            client,
            "umask 077 && mkdir -p /home/user/swing-leg-test-direct",
            timeout=10,
        )
        if code != 0:
            raise RuntimeError(f"remote directory creation failed: {output}")
        sftp = client.open_sftp()
        try:
            sftp.put(str(LOCAL_BINARY), REMOTE_BINARY + ".upload")
            sftp.chmod(REMOTE_BINARY + ".upload", 0o755)
            sftp.put(str(LOCAL_CONFIG), REMOTE_CONFIG + ".upload")
            sftp.chmod(REMOTE_CONFIG + ".upload", 0o600)
            sftp.posix_rename(REMOTE_BINARY + ".upload", REMOTE_BINARY)
            sftp.posix_rename(REMOTE_CONFIG + ".upload", REMOTE_CONFIG)
        finally:
            sftp.close()
        code, output = run_command(
            client,
            f"test \"$(sha256sum {REMOTE_BINARY} | awk '{{print $1}}')\" = {binary_hash} "
            f"&& test \"$(sha256sum {REMOTE_CONFIG} | awk '{{print $1}}')\" = {expected} "
            f"&& cat {REMOTE_CONFIG}",
            timeout=10,
        )
        print(output)
        return 0 if code == 0 else 1
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
