from __future__ import annotations

import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command, sudo_script


REMOTE_PROGRAM = "/home/user/swing-leg-test/cd1_joint_motion_test.txt"


def main() -> int:
    client, profile = connect()
    try:
        _code, output = sudo_script(
            client,
            profile,
            "for pid in $(pgrep -x swing_leg_run 2>/dev/null || true); do "
            "sudo -n kill -INT \"$pid\" 2>/dev/null || true; done; "
            "for pid in $(pgrep -f "
            "'^python3 -u /home/user/swing-leg-test/cd1_joint_motion_test.txt --server$' "
            "2>/dev/null || true); do kill -TERM \"$pid\" 2>/dev/null || true; done; "
            "sleep 0.5; echo TEST_PROCESSES_CLEANED",
            timeout=10,
        )
        print(output, flush=True)

        ros = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "timeout 5 ros2 service call /JOINTS/POWER "
            "drdds/srv/StdSrvInt32 '{command: 1}'"
        )
        power_code, power_output = run_command(
            client,
            "bash -lc " + shlex.quote(ros),
            timeout=8,
        )
        print(f"POWER_EXIT={power_code}", flush=True)
        print(power_output, flush=True)

        motion = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            f"exec python3 -u {shlex.quote(REMOTE_PROGRAM)} "
            "--legs 1 --joints 1 --duration 4 "
            "--amplitude 0.010 --wheel-amplitude 0.004 --frequency 0.05 "
            "--kp 80 --kd 4 --wheel-kp 8 --wheel-kd 0.8 "
            "--torque-limit 3 --wheel-torque-limit 2 "
            "--velocity-limit 0.3 --temperature-limit 65 "
            "--position-margin 0.03 --feedback-timeout 1.5"
        )
        code, output = run_command(
            client,
            "bash -lc " + shlex.quote(motion),
            timeout=18,
        )
        print(output, flush=True)
        print(f"MOTION_EXIT={code}", flush=True)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
