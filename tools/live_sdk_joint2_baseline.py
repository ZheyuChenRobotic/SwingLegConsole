from __future__ import annotations

import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.robot import RobotConnection


REMOTE_DIR = "/home/user/swing-leg-test"
PAYLOAD = ROOT / "payload" / "cd1_joint_motion_test.txt"
KNOWN_HOSTS = (
    Path.home()
    / "AppData"
    / "Local"
    / "SwingLegRobotTools"
    / "SwingLegConsole"
    / "known_hosts"
)


def main() -> int:
    defaults = load_cd1_connection_defaults()
    robot = RobotConnection(KNOWN_HOSTS)
    try:
        robot.connect(
            str(defaults["host"]),
            int(defaults["port"]),
            str(defaults["username"]),
            "password",
            password=str(defaults["ssh_password"]),
            accept_host_key=False,
        )
        print(f"SDK_CONNECTED={robot.host_label}", flush=True)
        robot.prepare_sdk_controller(PAYLOAD, REMOTE_DIR)
        parameters = {
            "motion_seconds": 12.0,
            "motion_amplitude": 0.100,
            "wheel_amplitude": 0.004,
            "swing_freq": 0.10,
            "kp": 140.0,
            "kd": 6.0,
            "kp1": 8.0,
            "kd1": 0.8,
            "torque_limit": 2.5,
            "wheel_torque_limit": 2.0,
            "velocity_limit": 1.0,
            "temperature_limit": 65.0,
            "position_margin": 0.10,
            "feedback_timeout": 1.5,
        }
        robot.start_sdk_motion(REMOTE_DIR, [2], [2], parameters)
        sequence = 0
        deadline = time.monotonic() + 30.0
        finished = False
        while time.monotonic() < deadline:
            sequence, rows = robot.logs_after(sequence)
            for row in rows:
                print(row, flush=True)
                if "RUN_FINISHED" in row:
                    finished = True
            if finished:
                break
            time.sleep(0.05)
        if not finished:
            raise TimeoutError("SDK baseline did not finish within 30 seconds")
        return 0
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
