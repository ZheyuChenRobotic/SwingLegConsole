from __future__ import annotations

"""Stream the PC-owned read-only temperature reader to the CD1 identity host."""

import argparse
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_existing_factory_no_deploy import connect_identity_host
from tools.remote_cd1_motion_probe import run_command


PAYLOAD = ROOT / "payload" / "cd1_temperature_capture.py"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--identity-host")
    parser.add_argument("--seconds", type=float, default=12.0)
    parser.add_argument("--interval", type=float, default=0.2)
    args = parser.parse_args()
    if not 3.0 <= args.seconds <= 300.0:
        parser.error("--seconds must be between 3 and 300")
    if not 0.1 <= args.interval <= 5.0:
        parser.error("--interval must be between 0.1 and 5.0")

    client, profile = connect_identity_host(args.identity_host)
    try:
        remote_args = (
            f"--duration {args.seconds:.3f} --interval {args.interval:.3f} "
            "--source ecan"
        )
        command = (
            "sudo -S -p '' python3 -u - "
            + shlex.quote(remote_args).replace("'", "")
        )
        code, output = run_command(
            client,
            command,
            timeout=int(args.seconds) + 15,
            stdin_text=(
                str(profile["sudo_password"])
                + "\n"
                + PAYLOAD.read_text(encoding="utf-8")
            ),
        )
        print(output, end="", flush=True)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
