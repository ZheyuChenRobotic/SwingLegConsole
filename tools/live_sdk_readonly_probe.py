from __future__ import annotations

import shlex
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
        ros_script = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "echo SERVICES; ros2 service list -t | grep -E 'SDK_MODE|MOTION_SDK' || true; "
            "echo WHEEL_INTERFACES; "
            "timeout 5 ros2 topic list -t | grep -Ei 'wheel|motor|joint|cmd' || true; "
            "timeout 5 ros2 service list -t | grep -Ei 'wheel|motor|joint|cmd' || true; "
            "echo NODES; ros2 node list | grep -E 'motion|robot' || true; "
            "echo SDK_TYPES; "
            "for s in /SDK_MODE /MOTION_SDK_MODE; do "
            "printf '%s=' \"$s\"; ros2 service type \"$s\" 2>/dev/null || true; done; "
            "echo MOTION_INTERFACES; "
            "for t in drdds/msg/NavCmd drdds/msg/Steer; do "
            "echo ===$t; ros2 interface show \"$t\" 2>/dev/null || true; done; "
            "echo NAV_TOPIC_INFO; ros2 topic info -v /NAV_CMD 2>/dev/null || true; "
            "echo ALL_MOTION_TOPICS; "
            "ros2 topic list -t | grep -Eai 'motion|state|gait|nav|cmd' || true; "
            "echo NAV_SAMPLE; timeout 4 ros2 topic echo /NAV_CMD --once "
            "2>/dev/null || true; "
            "echo MOTION_STATE_TYPES; "
            "for t in drdds/msg/MotionState drdds/msg/MotionInfo "
            "drdds/msg/MotionStatus drdds/msg/Gait; do "
            "echo ===$t; ros2 interface show \"$t\" 2>/dev/null || true; done; "
            "echo MOTION_STATE_SAMPLE; timeout 4 ros2 topic echo "
            "/MOTION_STATE --once 2>/dev/null || true; "
            "echo MOTION_INFO_SAMPLE; timeout 4 ros2 topic echo "
            "/MOTION_INFO --once 2>/dev/null || true; "
            "echo JOINTSCMD; ros2 interface show drdds/msg/JointsCmd; "
            "echo JOINTCMDVALUE; ros2 interface show drdds/msg/JointCmdValue; "
            "echo TOPIC_INFO; ros2 topic info -v /JOINTS_CMD"
        )
        code, output = robot._run(
            "bash -lc " + shlex.quote(ros_script), timeout=60
        )
        print(f"ROS_GRAPH_EXIT={code}")
        print(output)

        sample_script = (
            "echo SAMPLE; "
            "sed -n '1,260p' /opt/robot/samples/drdds-ros2/src/joints/jointscmd_pub.py "
            "2>/dev/null || true; "
            "echo REFERENCES; "
            "grep -RInE --exclude='*.so*' "
            "'SDK_MODE|MOTION_SDK_MODE|StartSdkControl|StopSdkControl|"
            "JOINTS_CMD|NAV_CMD|NavCmd' "
            "/opt/robot/samples /opt/robot/share 2>/dev/null | head -500"
        )
        code, output = robot._run(sample_script, timeout=20)
        print(f"REFERENCE_EXIT={code}")
        print(output)

        process_script = (
            "echo PROCESSES; "
            "ps -eo pid,ppid,user,args | grep -Ei '[m]otion_master|[r]obot_server'; "
            "echo EXECUTABLES; "
            "for pid in $(pgrep -f 'motion_master|robot_server' 2>/dev/null); do "
            "exe=$(readlink -f /proc/$pid/exe 2>/dev/null || true); "
            "echo pid=$pid exe=$exe; "
            "test -n \"$exe\" || continue; "
            "strings -a \"$exe\" 2>/dev/null | "
            "grep -Ei 'MOTION_SDK_MODE|SDK_MODE|StartSdk|StopSdk|sdk.control' | head -120; "
            "done"
        )
        code, output = robot._run(process_script, timeout=20)
        print(f"PROCESS_EXIT={code}")
        print(output)
        return 0
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
