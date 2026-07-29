from __future__ import annotations

import sys
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.robot import RobotConnection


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
            defaults["host"],
            int(defaults["port"]),
            defaults["username"],
            "password",
            password=defaults["ssh_password"],
            accept_host_key=False,
        )
        script = r'''bash -lc '
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
echo TOPICS
ros2 topic list | grep JOINTS_DATA || true
echo PRIMARY
timeout 4 ros2 topic echo --once /JOINTS_DATA || true
echo TEN_HZ
timeout 4 ros2 topic echo --once /JOINTS_DATA_10HZ || true
' '''
        code, output = robot._run(script, timeout=20)
        print(f"EXIT={code}")
        print(output)
        return 0
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
