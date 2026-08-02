from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


def main() -> int:
    client, _profile = connect()
    try:
        command = (
            "sha256sum "
            "/home/user/swing-leg-test/swing_leg_run "
            "/home/user/swing-leg-factory-baseline/swing_leg_run "
            "/home/user/swing-leg-test/libcd1_factory_joint_isolator.so "
            "/home/user/swing-leg-factory-baseline/libcd1_factory_joint_isolator.so; "
            "diff -u /home/user/swing-leg-test/swing_leg_run.ini "
            "/home/user/swing-leg-factory-baseline/swing_leg_run.ini; "
            "stat -c '%n %s %Y' "
            "/home/user/swing-leg-test/swing_leg_run "
            "/home/user/swing-leg-factory-baseline/swing_leg_run "
            "/home/user/swing-leg-test/libcd1_factory_joint_isolator.so; "
            "strings /home/user/swing-leg-test/"
            "libcd1_factory_joint_isolator.so | "
            "grep -F 'mode=unbound_vendor_flags'"
        )
        code, output = run_command(client, command, timeout=20)
        print(f"REMOTE_COMPARE_EXIT={code}")
        print(output)
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
