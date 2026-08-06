from __future__ import annotations

"""Stream the PC-owned passive raw ECAN capture to the CD1 identity host."""

import argparse
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_existing_factory_no_deploy import connect_identity_host
from tools.remote_cd1_motion_probe import run_command


PAYLOAD = ROOT / "payload" / "cd1_raw_feedback_capture.py"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--identity-host")
    parser.add_argument("--seconds", type=float, default=3.0)
    parser.add_argument("--sample-interval", type=float, default=0.25)
    args = parser.parse_args()
    if not 1.0 <= args.seconds <= 60.0:
        parser.error("--seconds must be between 1 and 60")
    if not 0.10 <= args.sample_interval <= 2.0:
        parser.error("--sample-interval must be between 0.10 and 2.0")

    client, profile = connect_identity_host(args.identity_host)
    try:
        remote_args = (
            f"--interface eth1 --seconds {args.seconds:.3f} "
            f"--sample-interval {args.sample_interval:.3f}"
        )
        command = (
            "sudo -S -p '' python3 -u - "
            + shlex.quote(remote_args).replace("'", "")
        )
        code, output = run_command(
            client,
            command,
            timeout=int(args.seconds) + 12,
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
