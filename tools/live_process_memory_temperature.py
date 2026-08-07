from __future__ import annotations

"""Stream and run the PC-owned process-memory temperature tap read-only."""

import argparse
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_existing_factory_no_deploy import connect_identity_host
from tools.remote_cd1_motion_probe import run_command


PAYLOAD = ROOT / "payload" / "cd1_process_memory_temperature.py"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--identity-host")
    parser.add_argument("--seconds", type=float, default=15.0)
    parser.add_argument("--interval", type=float, default=0.2)
    args = parser.parse_args()
    client, profile = connect_identity_host(args.identity_host)
    try:
        command = (
            "sudo -S -p '' python3 -u - "
            f"--duration {args.seconds:.3f} --interval {args.interval:.3f}"
        )
        code, output = run_command(
            client,
            command,
            timeout=int(args.seconds) + 30,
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
