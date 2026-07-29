from __future__ import annotations

import re
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.robot import RobotConnection


LOCAL = ROOT / "payload" / "cd1_rewrite_one_wheel.txt"
REMOTE = "/home/user/swing-leg-test/cd1_rewrite_one_wheel.txt"
KNOWN_HOSTS = (
    Path.home()
    / "AppData"
    / "Local"
    / "SwingLegRobotTools"
    / "SwingLegConsole"
    / "known_hosts"
)


def main() -> int:
    compile(LOCAL.read_text(encoding="utf-8"), str(LOCAL), "exec")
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
        cleanup = (
            "for pid in $(pgrep -f "
            "'[c]d1_joint_motion_test|[c]d1_one_joint_minimal|[c]d1_rewrite_one_wheel' "
            "2>/dev/null || true); do kill -TERM $pid 2>/dev/null || true; done; "
            "sleep 1"
        )
        robot._run(cleanup, timeout=5)
        graph = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "timeout 6 ros2 topic info /JOINTS_CMD"
        )
        code, output = robot._run("bash -lc " + shlex.quote(graph), timeout=10)
        print(output)
        match = re.search(r"Publisher count:\s*(\d+)", output)
        if code != 0 or match is None or int(match.group(1)) != 1:
            print("ABORT unexpected JOINTS_CMD publisher count")
            return 4

        assert robot._client is not None
        sftp = robot._client.open_sftp()
        try:
            sftp.put(str(LOCAL), REMOTE)
            sftp.chmod(REMOTE, 0o700)
        finally:
            sftp.close()
        command = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            f"exec python3 -u {shlex.quote(REMOTE)}"
        )
        code, output = robot._run("bash -lc " + shlex.quote(command), timeout=15)
        print(output)
        print(f"EXIT={code}")
        return code
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
