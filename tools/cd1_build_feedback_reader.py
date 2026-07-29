from __future__ import annotations

import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


LOCAL_SOURCE = ROOT / "payload" / "cd1_ecan_feedback_reader.cpp"
REMOTE_DIR = "/home/user/swing-leg-direct-dev"
REMOTE_SOURCE = REMOTE_DIR + "/cd1_ecan_feedback_reader.cpp"
REMOTE_BINARY = REMOTE_DIR + "/cd1_ecan_feedback_reader"


def main() -> None:
    client, _profile = connect()
    try:
        code, output = run_command(
            client,
            "mkdir -p -- " + shlex.quote(REMOTE_DIR),
            timeout=15,
        )
        if code != 0:
            raise RuntimeError(output)

        sftp = client.open_sftp()
        try:
            sftp.put(str(LOCAL_SOURCE), REMOTE_SOURCE)
        finally:
            sftp.close()

        command = (
            "g++ -std=c++17 -O2 -Wall -Wextra -pedantic "
            + shlex.quote(REMOTE_SOURCE)
            + " -o "
            + shlex.quote(REMOTE_BINARY)
            + " -L/opt/robot/lib -Wl,-rpath,/opt/robot/lib "
              "-lecanmaster -llog4cplus -pthread && "
              "file "
            + shlex.quote(REMOTE_BINARY)
            + " && ldd "
            + shlex.quote(REMOTE_BINARY)
        )
        code, output = run_command(client, command, timeout=45)
        print(output)
        if code != 0:
            raise RuntimeError("remote compile failed")
    finally:
        client.close()


if __name__ == "__main__":
    main()
