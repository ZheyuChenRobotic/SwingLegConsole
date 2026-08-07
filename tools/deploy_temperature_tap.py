from __future__ import annotations

"""Prepare the Runtime7 receive-only temperature tap for the next run."""

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.robot import RobotConnection
from controller.runtime_package import REMOTE_RUNTIME_DIR


def main() -> int:
    settings = load_cd1_connection_defaults()
    robot = RobotConnection(
        ROOT / "test-data" / "temperature_known_hosts",
        temperature_tap_source_path=(
            ROOT / "payload" / "cd1_temperature_tap.cpp"
        ),
    )
    try:
        robot.connect(
            str(settings["identity_host"]),
            int(settings["port"]),
            str(settings["username"]),
            "password",
            password=str(settings["ssh_password"]),
            accept_host_key=True,
        )
        result = robot.ensure_temperature_feedback_tap(REMOTE_RUNTIME_DIR)
        print(
            "TEMPERATURE_TAP_DEPLOYED "
            + " ".join(f"{name}={state}" for name, state in result.items()),
            flush=True,
        )
        return 0
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
