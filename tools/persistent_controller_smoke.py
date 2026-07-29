from __future__ import annotations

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

PARAMETERS = {
    "motion_seconds": 4.0,
    "motion_amplitude": 0.020,
    "wheel_amplitude": 0.004,
    "swing_freq": 0.05,
    "kp": 80.0,
    "kd": 4.0,
    "kp1": 8.0,
    "kd1": 0.8,
    "torque_limit": 0.80,
    "wheel_torque_limit": 0.20,
    "velocity_limit": 0.03,
    "temperature_limit": 65.0,
    "position_margin": 0.03,
    "feedback_timeout": 1.5,
}


def wait_for_log(
    robot: RobotConnection,
    sequence: int,
    marker: str,
    timeout: float,
) -> tuple[int, list[str], float]:
    deadline = time.monotonic() + timeout
    collected: list[str] = []
    started = time.monotonic()
    while time.monotonic() < deadline:
        sequence, rows = robot.logs_after(sequence)
        collected.extend(rows)
        if any(marker in row for row in rows):
            return sequence, collected, time.monotonic() - started
        time.sleep(0.01)
    raise TimeoutError(f"等待日志 {marker!r} 超时")


def run_once(robot: RobotConnection, sequence: int, run_number: int) -> tuple[int, float, list[str]]:
    sent_at = time.monotonic()
    robot.start_sdk_motion(REMOTE_DIR, [1], [1], PARAMETERS)
    sequence, first_rows, _ = wait_for_log(robot, sequence, "RUN_STARTED", 2.0)
    start_latency = time.monotonic() - sent_at
    sequence, last_rows, _ = wait_for_log(robot, sequence, "RUN_FINISHED", 12.0)
    rows = first_rows + last_rows
    print(f"RUN_{run_number}_START_LATENCY={start_latency:.3f}s")
    for row in rows:
        if any(
            token in row
            for token in (
                "RUN_STARTED",
                "CONFIG ",
                "MOTION ",
                "MOTION_",
                "TORQUE_STOP",
                "UNSELECTED",
                "SDK_",
                "ERROR ",
                "RUN_FINISHED",
            )
        ):
            print(row)
    return sequence, start_latency, rows


def main() -> int:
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
        print(f"CONNECTED={robot.host_label}")
        prepared_at = time.monotonic()
        robot.prepare_sdk_controller(PAYLOAD, REMOTE_DIR)
        print(f"CONTROLLER_READY_LATENCY={time.monotonic() - prepared_at:.3f}s")
        sequence, initial_rows = robot.logs_after(0)
        for row in initial_rows:
            if "SERVER_READY" in row:
                print(row)

        sequence, latency_1, rows_1 = run_once(robot, sequence, 1)
        if not any("RUN_FINISHED seq=1 code=0" in row for row in rows_1):
            print("FIRST_RUN_FAILED_ABORTING_SECOND=1")
            return 3
        run_ok = "RUN_FINISHED seq=1 code=0" in "\n".join(rows_1)
        latency_ok = latency_1 < 1.0
        print("POST_RUN_HOLD_SECONDS=8")
        time.sleep(8.0)
        print(f"SINGLE_SELECTED_RUN_OK={int(run_ok and latency_ok)}")
        return 0 if run_ok and latency_ok else 3
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
