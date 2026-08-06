from __future__ import annotations

"""Recover CD1's runtime feedback stack without deploying or editing files."""

import argparse
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


RUNTIME_LOCK = "/run/lock/cd1-motion.lock"


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Restart motion_master under the shared lock. This changes "
            "runtime state and is never performed unless --execute is explicit."
        )
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="explicitly authorize the runtime service restart",
    )
    args = parser.parse_args()
    if not args.execute:
        parser.error("refusing runtime restart without --execute")

    client, profile = connect()
    try:
        script = (
            "set -eu; "
            f"exec 9<> {shlex.quote(RUNTIME_LOCK)}; "
            "flock -n 9 || { echo RUNTIME_RECOVERY_LOCK_REFUSED; exit 31; }; "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" || exit 32; "
            "test -z \"$(pgrep -f '[c]d1_feedback_sniffer --sniff' "
            "2>/dev/null)\" || exit 33; "
            "echo RUNTIME_RECOVERY_BEGIN service=motion_master; "
            "systemctl restart motion_master.service; "
            "deadline=$(( $(date +%s) + 12 )); "
            "while test \"$(systemctl is-active motion_master.service)\" != active "
            "&& test \"$(date +%s)\" -lt \"$deadline\"; do sleep 1; done; "
            "test \"$(systemctl is-active motion_master.service)\" = active; "
            "sleep 5; "
            "echo RUNTIME_RECOVERY_ACTIVE; "
            "systemctl show motion_master.service "
            "-p ActiveState -p SubState -p MainPID -p ExecMainStatus --no-pager; "
            "echo RUNTIME_RECOVERY_RECENT; "
            "journalctl -u motion_master.service --since '-1 min' --no-pager "
            "2>/dev/null | "
            "grep -Eai 'joint.*not update|no signal|critical errors|running state' "
            "| tail -80 || true"
        )
        code, output = run_command(
            client,
            "sudo -S -p '' sh -c " + shlex.quote(script),
            timeout=25,
            stdin_text=str(profile["sudo_password"]) + "\n",
        )
        print(f"RUNTIME_RECOVERY_EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
