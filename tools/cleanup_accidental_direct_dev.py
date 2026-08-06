from __future__ import annotations

"""Remove only the accidental 2026-07-31 direct-dev probe artifacts."""

import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


TARGET = "/home/user/swing-leg-direct-dev"
ALLOWED = {"cd1_direct_controller.cpp", "cd1_direct_controller"}


def main() -> int:
    client, _profile = connect()
    try:
        inspect = (
            f"resolved=$(realpath -e {shlex.quote(TARGET)} 2>/dev/null || true); "
            "printf 'RESOLVED=%s\\n' \"$resolved\"; "
            f"find {shlex.quote(TARGET)} -mindepth 1 -maxdepth 1 "
            "-printf '%f\\n' 2>/dev/null | sort"
        )
        code, output = run_command(client, inspect, timeout=12)
        print(output, flush=True)
        lines = [line.strip() for line in output.splitlines() if line.strip()]
        resolved = next(
            (line.removeprefix("RESOLVED=") for line in lines if line.startswith("RESOLVED=")),
            "",
        )
        if not resolved:
            print("ACCIDENTAL_DIRECT_DEV_ALREADY_CLEAN", flush=True)
            return 0
        contents = {line for line in lines if not line.startswith("RESOLVED=")}
        if resolved != TARGET or not contents.issubset(ALLOWED):
            raise RuntimeError(
                f"cleanup refused: resolved={resolved!r} contents={sorted(contents)!r}"
            )
        cleanup = (
            f"rm -f -- {shlex.quote(TARGET + '/cd1_direct_controller.cpp')} "
            f"{shlex.quote(TARGET + '/cd1_direct_controller')}; "
            f"rmdir -- {shlex.quote(TARGET)}; "
            f"test ! -e {shlex.quote(TARGET)}; "
            "echo ACCIDENTAL_DIRECT_DEV_CLEAN; "
            "cd /home/user/swing-leg-test; "
            "sha256sum swing_leg_run swing_leg_run.ini "
            "libcd1_factory_joint_isolator.so cd1_feedback_sniffer"
        )
        code, output = run_command(client, cleanup, timeout=12)
        print(output, flush=True)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
