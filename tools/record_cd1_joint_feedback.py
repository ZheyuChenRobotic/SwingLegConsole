from __future__ import annotations

"""Record one CD1 joint's raw feedback without sending motor commands."""

import argparse
import re
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    FACTORY_DIR,
    connect,
    sudo_command,
)
from tools.live_factory_isolated_joint_v090 import REMOTE_SNIFFER


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Record CD1 raw joint feedback only; it never sends motion commands."
    )
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument("--joint", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument(
        "--joints",
        help="comma-separated extra/alternative joints to record, for example 1,2,3",
    )
    parser.add_argument("--duration", type=float, default=120.0)
    args = parser.parse_args()
    if not 10.0 <= args.duration <= 600.0:
        parser.error("--duration must be between 10 and 600 seconds")
    try:
        selected_joints = tuple(
            sorted({int(value) for value in (args.joints or str(args.joint)).split(",")})
        )
    except ValueError as exc:
        parser.error("--joints must be comma-separated joint numbers")
        raise AssertionError from exc
    if not selected_joints or any(joint not in (1, 2, 3, 4) for joint in selected_joints):
        parser.error("--joints must contain only 1,2,3,4")

    client, profile = connect(True)
    try:
        whole_seconds = int(round(args.duration))
        command = (
            f"cd {FACTORY_DIR}; "
            f"test -x {REMOTE_SNIFFER}; "
            f"sudo -n timeout --signal=INT --kill-after=3s {whole_seconds}s "
            f"{REMOTE_SNIFFER} --sniff {whole_seconds - 1}; "
            "rc=$?; echo RAW_RECORD_EXIT=$rc; exit 0"
        )
        code, output = sudo_command(client, profile, command, timeout=args.duration + 20)
        print(f"RAW_RECORD_COMMAND_EXIT={code}", flush=True)
        for joint in selected_joints:
            wanted = re.compile(
                rf"^SNIFF_RESULT leg={args.leg} joint={joint} .*", re.MULTILINE
            )
            matches = wanted.findall(output)
            print(
                f"RAW_RECORD_TARGET leg={args.leg} joint={joint} "
                f"result={'present' if matches else 'no_feedback'}",
                flush=True,
            )
            for line in matches:
                print(line, flush=True)
            if not matches:
                print(f"RAW_RECORD_NO_TARGET_FEEDBACK joint={joint}", flush=True)
        return 0 if code == 0 else 3
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
