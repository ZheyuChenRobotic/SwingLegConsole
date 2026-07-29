from __future__ import annotations

import re
import sys
import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command, sudo_command
from tools.live_factory_isolated_joint_v090 import REMOTE_SNIFFER


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--leg", type=int, choices=range(1, 5), default=4)
    args = parser.parse_args()
    leg = args.leg
    seconds = 35
    client, profile = connect(True)
    try:
        precheck = (
            "test -x " + REMOTE_SNIFFER + " && "
            "test -z \"$(pgrep -x AutoSetHome2 2>/dev/null)\" && "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "echo ENDPOINT_OBSERVER_READY"
        )
        code, output = run_command(client, precheck, timeout=15)
        print(output, flush=True)
        if code != 0 or "ENDPOINT_OBSERVER_READY" not in output:
            return 2
        print(
            f"ENDPOINT_OBSERVER_ACTIVE seconds={seconds} leg={leg} joints=1,2,3,4",
            flush=True,
        )
        code, output = sudo_command(
            client,
            profile,
            f"timeout --signal=INT --kill-after=3s {seconds + 5}s "
            f"{REMOTE_SNIFFER} --sniff {seconds}",
            timeout=seconds + 15,
        )
        print(f"ENDPOINT_OBSERVER_EXIT={code}", flush=True)
        if code != 0:
            print(output, flush=True)
        for joint in range(1, 5):
            match = re.search(
                rf"SNIFF_RESULT leg={leg} joint={joint} "
                r"min=([+-]?[0-9.]+) max=([+-]?[0-9.]+) range=([0-9.]+).*?"
                r"torque_abs_max=([0-9.]+).*?velocity_abs_max=([0-9.]+)",
                output,
            )
            if match:
                minimum, maximum, span, torque, velocity = match.groups()
                print(
                    "ENDPOINT_RESULT "
                    f"leg={leg} joint={joint} min={minimum} max={maximum} "
                    f"span={span} torque_abs_max={torque} velocity_abs_max={velocity}",
                    flush=True,
                )
        return 0 if code == 0 else code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
