from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, sudo_script


def main() -> int:
    client, profile = connect()
    try:
        # Do not reboot with a test process still able to emit commands.
        code, output = sudo_script(
            client,
            profile,
            "if pgrep -x swing_leg_run >/dev/null; then "
            "echo REBOOT_REFUSED_ACTIVE_TEST; exit 20; fi; "
            "echo REBOOT_ACCEPTED; sync; sudo -n systemctl reboot",
            timeout=8,
        )
        print(output)
        # A dropped SSH channel is expected once systemd begins rebooting.
        return 0 if code in {0, -1} or "REBOOT_ACCEPTED" in output else code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
