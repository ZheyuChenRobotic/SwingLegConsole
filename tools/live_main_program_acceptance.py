from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.robot import RobotConnection


REMOTE_DIR = "/home/user/swing-leg-test"
PAYLOAD = PROJECT_ROOT / "payload" / "cd1_joint_motion_test.txt"
KNOWN_HOSTS = (
    Path.home()
    / "AppData"
    / "Local"
    / "SwingLegRobotTools"
    / "SwingLegConsole"
    / "known_hosts"
)

STAGES = {
    "single-joint": ([1], [1]),
    "single-leg": ([1], [1, 2, 3, 4]),
    "four-legs": ([1, 2, 3, 4], [1, 2, 3, 4]),
}

PARAMETERS = {
    "motion_seconds": 5.0,
    "motion_amplitude": 0.010,
    "wheel_amplitude": 0.004,
    "swing_freq": 0.10,
    "kp": 80.0,
    "kd": 4.0,
    "kp1": 8.0,
    "kd1": 0.8,
    "torque_limit": 3.0,
    "wheel_torque_limit": 2.0,
    "velocity_limit": 0.30,
    "temperature_limit": 65.0,
    "position_margin": 0.03,
    "feedback_timeout": 1.5,
}


def wait_for_finish(robot: RobotConnection, sequence: int, timeout: float) -> tuple[int, list[str]]:
    deadline = time.monotonic() + timeout
    rows: list[str] = []
    while time.monotonic() < deadline:
        sequence, new_rows = robot.logs_after(sequence)
        rows.extend(new_rows)
        if any("RUN_FINISHED" in row for row in new_rows):
            return sequence, rows
        time.sleep(0.02)
    raise TimeoutError("RUN_FINISHED timeout")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("stage", choices=tuple(STAGES))
    args = parser.parse_args()

    legs, joints = STAGES[args.stage]
    defaults = load_cd1_connection_defaults()
    robot = RobotConnection(KNOWN_HOSTS)
    try:
        robot.connect(
            defaults["host"],
            int(defaults["port"]),
            defaults["username"],
            "password",
            password=defaults["ssh_password"],
            accept_host_key=False,
        )
        print(f"CONNECTED={robot.host_label}", flush=True)
        robot.prepare_sdk_controller(PAYLOAD, REMOTE_DIR)
        sequence, initial_rows = robot.logs_after(0)
        for row in initial_rows:
            if "SERVER_READY" in row:
                print(row, flush=True)

        print(
            f"STAGE={args.stage} LEGS={','.join(map(str, legs))} "
            f"JOINTS={','.join(map(str, joints))}",
            flush=True,
        )
        robot.start_sdk_motion(REMOTE_DIR, legs, joints, PARAMETERS)
        _sequence, rows = wait_for_finish(robot, sequence, 15.0)
        relevant_tokens = (
            "RUN_STARTED",
            "JOINT_POWER",
            "SDK_ENTER",
            "MOVEMENT ",
            "MOTION_METRICS",
            "UNSELECTED_MOVEMENT_MAX",
            "MOTION_CONFIRMED",
            "MOTION_NOT_CONFIRMED",
            "MONITOR_WARNING",
            "ERROR ",
            "RUN_FINISHED",
        )
        for row in rows:
            if any(token in row for token in relevant_tokens):
                print(row, flush=True)
        success = any("RUN_FINISHED" in row and "code=0" in row for row in rows)
        print(f"STAGE_RESULT={'PASS' if success else 'FAIL'}", flush=True)
        return 0 if success else 3
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
