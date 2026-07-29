from __future__ import annotations

import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


LOCAL_SOURCE = ROOT / "payload" / "cd1_direct_controller.cpp"
REMOTE_DIR = "/home/user/swing-leg-direct-dev"
REMOTE_SOURCE = REMOTE_DIR + "/cd1_direct_controller.cpp"
REMOTE_BINARY = REMOTE_DIR + "/cd1_direct_controller"


def main() -> None:
    debug_sanitizers = "--asan-debug" in sys.argv[1:]
    gdb_debug = "--gdb-debug" in sys.argv[1:]
    client, _profile = connect()
    try:
        code, output = run_command(
            client, "mkdir -p -- " + shlex.quote(REMOTE_DIR), timeout=15
        )
        if code:
            raise RuntimeError(output)
        sftp = client.open_sftp()
        try:
            sftp.put(str(LOCAL_SOURCE), REMOTE_SOURCE)
        finally:
            sftp.close()
        if debug_sanitizers:
            build_flags = "-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer "
        elif gdb_debug:
            build_flags = "-O0 -g -fno-omit-frame-pointer "
        else:
            build_flags = "-O2 "
        command = (
            "g++ -std=c++17 " + build_flags + "-Wall -Wextra -pedantic "
            + shlex.quote(REMOTE_SOURCE)
            + " -o "
            + shlex.quote(REMOTE_BINARY)
            + " -pthread && file "
            + shlex.quote(REMOTE_BINARY)
        )
        code, output = run_command(client, command, timeout=45)
        print(output)
        if code:
            raise RuntimeError("remote compile failed")
    finally:
        client.close()


if __name__ == "__main__":
    main()
