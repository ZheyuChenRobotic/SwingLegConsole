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
BASE_SOURCE = PROJECT_ROOT / "payload" / "cd1_direct_controller.cpp"
CYCLE_SOURCE = PROJECT_ROOT / "payload" / "cd1_cycle_controller.cpp"
KNOWN_HOSTS = (
    Path.home()
    / "AppData"
    / "Local"
    / "SwingLegRobotTools"
    / "SwingLegConsole"
    / "known_hosts"
)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Test four J4 wheels with the low-gain direct controller."
    )
    parser.add_argument("--speed", type=float, default=0.15)
    parser.add_argument("--kd", type=float, default=1.0)
    parser.add_argument("--seconds", type=float, default=12.0)
    args = parser.parse_args()
    if not 0.05 <= args.speed <= 3.0:
        parser.error("--speed must be between 0.05 and 3.0 rad/s")
    if not 0.0 <= args.kd <= 10.0:
        parser.error("--kd must be between 0 and 10")
    if not 2.0 <= args.seconds <= 30.0:
        parser.error("--seconds must be between 2 and 30")

    defaults = load_cd1_connection_defaults()
    robot = RobotConnection(KNOWN_HOSTS)
    sequence = 0
    try:
        robot.connect(
            defaults["identity_host"],
            int(defaults["port"]),
            defaults["username"],
            "password",
            password=defaults["ssh_password"],
            accept_host_key=False,
        )
        print(f"DIRECT_WHEEL_CONNECTED={robot.host_label}", flush=True)
        robot.prepare_direct_cycle_controller(
            BASE_SOURCE,
            CYCLE_SOURCE,
            REMOTE_DIR,
        )
        print("DIRECT_WHEEL_DEPLOYED", flush=True)
        sequence, _rows = robot.logs_after(sequence)
        robot.start_direct_cycle_motion(
            REMOTE_DIR,
            [1, 2, 3, 4],
            [4],
            {
                "cycle_count": 1000,
                "motion_amplitude": 0.10,
                "swing_freq": 0.10,
                "kp": 80.0,
                "kd": 4.0,
                "torque_limit": 3.0,
                "velocity_limit": 0.03,
                "tracking_error": 0.01,
                "position_margin": 0.015,
                "wheel_speed": args.speed,
                "kd1": args.kd,
                "wheel_torque_limit": 2.0,
                "feedback_timeout": 1.5,
            },
            str(defaults["sudo_password"]),
        )
        print(
            f"DIRECT_WHEEL_BEGIN speed={args.speed:.3f} kd={args.kd:.1f} "
            f"seconds={args.seconds:.1f}",
            flush=True,
        )
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline and robot.running:
            sequence, rows = robot.logs_after(sequence)
            for row in rows:
                if any(
                    token in row
                    for token in (
                        "DIRECT_CONTROL_READY",
                        "FEEDBACK ",
                        "WARNING",
                        "ERROR",
                        "WHEEL_",
                        "[结果]",
                    )
                ):
                    print(row, flush=True)
            time.sleep(0.05)
        if robot.running:
            robot.stop(REMOTE_DIR, str(defaults["sudo_password"]))
        stop_deadline = time.monotonic() + 12.0
        while robot.running and time.monotonic() < stop_deadline:
            time.sleep(0.05)
        sequence, rows = robot.logs_after(sequence)
        for row in rows:
            print(row, flush=True)
        print(
            "DIRECT_WHEEL_END running="
            + ("1" if robot.running else "0"),
            flush=True,
        )
        return 0 if not robot.running else 3
    finally:
        if robot.running:
            try:
                robot.stop(REMOTE_DIR, str(defaults["sudo_password"]))
            except Exception as exc:
                print(f"DIRECT_WHEEL_STOP_ERROR={exc}", flush=True)
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
