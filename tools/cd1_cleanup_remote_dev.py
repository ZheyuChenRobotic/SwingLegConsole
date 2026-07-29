from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command, sudo_script


def main() -> int:
    client, profile = connect()
    try:
        script = (
            "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
            "exe=$(readlink -f \"/proc/$pid/exe\" 2>/dev/null || true); "
            "case \"$exe\" in "
            "(/home/user/swing-leg-original/swing_leg_run|"
            "/home/user/swing-leg-test*/swing_leg_run) "
            "sudo -n kill -INT \"$pid\" 2>/dev/null || true;; "
            "esac; done; sleep 1; "
            "pids=$(ps -eo pid=,args= | awk "
            "'$0 ~ /sudo .*swing_leg_run|sudo -S -p .*swing-leg-test-prewarm/ "
            "{print $1}'); "
            "for pid in $pids; do sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; "
            "sudo -n systemctl start motion_master.service robot_server.service; "
            "systemctl is-active motion_master.service robot_server.service"
        )
        code, output = sudo_script(client, profile, script, timeout=30)
        print(output)
        check_code, check_output = run_command(
            client,
            "ps -eo pid,ppid,stat,args | grep -E '[s]wing_leg_run|[s]wing-leg-test-prewarm' || true",
            timeout=15,
        )
        print(check_output)
        return code or check_code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
