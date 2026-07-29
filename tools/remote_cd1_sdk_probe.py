from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


READ_ONLY_PROBES = (
    (
        "FOCUSED_SDK_MAPPING",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "echo ====HANDLE_FIELDS; objdump -d -C --start-address=0xd0820 --stop-address=0xd0920 "
        "$m 2>/dev/null; "
        "echo ====HARDWARE_MAPPING; objdump -d -C --start-address=0xb8c20 --stop-address=0xb8f00 "
        "$m 2>/dev/null",
    ),
    (
        "ROS_GRAPH",
        "bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
        "echo TOPICS; timeout 10 ros2 topic list -t; "
        "echo SERVICES; timeout 10 ros2 service list -t'",
    ),
    (
        "DRDDS_INTERFACES",
        "bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
        "for i in drdds/msg/JointsCmd drdds/msg/JointCmdValue "
        "drdds/msg/JointsData drdds/srv/StdSrvInt32; do "
        "echo ====\u0024i; timeout 5 ros2 interface show \u0024i 2>&1 || true; done'",
    ),
    (
        "SDK_REFERENCES",
        "grep -RInE --exclude='*.pyc' --exclude='*.so*' "
        "'SDK_MODE|StartSdkControl|JOINTS_CMD|JointsCmd|control_word' "
        "/opt/robot/samples /opt/robot/share /opt/ros/jazzy/share/drdds "
        "2>/dev/null | head -300",
    ),
    (
        "JOINT_SAMPLE",
        "sed -n '1,260p' /opt/robot/samples/drdds-ros2/src/joints/jointscmd_pub.py "
        "2>/dev/null || true",
    ),
    (
        "SERVICE_FILES",
        "find /opt/ros/jazzy/share/drdds -maxdepth 4 -type f "
        "\\( -iname '*sdk*' -o -iname '*joints*' -o -iname '*stdsrvint32*' \\) "
        "-print 2>/dev/null | sort | head -300",
    ),
    (
        "ROS_NODES",
        "bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
        "echo NODES; timeout 10 ros2 node list; "
        "for n in /motion_master /robot_server; do "
        "echo ====\u0024n; timeout 10 ros2 node info \u0024n 2>&1 || true; done; "
        "for s in /SDK_MODE /MOTION_SDK_MODE; do "
        "echo ====\u0024s; timeout 10 ros2 service type \u0024s 2>&1 || true; done'",
    ),
    (
        "CONTROL_BINARY_REFERENCES",
        "for s in motion_master.service robot_server.service; do "
        "echo ====\u0024s; pid=\u0024(systemctl show -p MainPID --value \u0024s); "
        "exe=\u0024(readlink -f /proc/\u0024pid/exe 2>/dev/null || true); "
        "echo pid=\u0024pid exe=\u0024exe; test -n \"\u0024exe\" || continue; "
        "strings -a \"\u0024exe\" 2>/dev/null | "
        "grep -Ei 'SDK_MODE|MOTION_SDK_MODE|StartSdk|StopSdk|sdk.control|JOINTS_CMD|JOINTS_DATA' "
        "| head -300; done",
    ),
    (
        "LIVE_JOINT_INTERFACES",
        "bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
        "for i in drdds/msg/JointsDataCmd drdds/msg/JointsDataCmdValue "
        "drdds/msg/JointDataCmd; do "
        "echo ====\u0024i; ros2 interface show \u0024i 2>&1 || true; done; "
        "echo ====TOPIC_INFO; timeout 10 ros2 topic info -v /JOINTS_CMD 2>&1 || true; "
        "echo ====ONE_JOINT_FRAME; timeout 12 ros2 topic echo --once /JOINTS_DATA "
        "2>&1 || true'",
    ),
    (
        "SERVICE_PROCESS_TREE",
        "for s in motion_master.service robot_server.service; do "
        "echo ====\u0024s; systemctl cat \u0024s --no-pager 2>/dev/null; "
        "pid=\u0024(systemctl show -p MainPID --value \u0024s); "
        "pstree -ap \u0024pid 2>/dev/null || true; done; "
        "echo ====MATCHING_PROCESSES; "
        "ps -eo pid,ppid,user,args | grep -Ei '[m]otion_master|[r]obot_server'",
    ),
    (
        "LIVE_COMMAND_FRAME",
        "bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
        "timeout 12 ros2 topic echo --once /JOINTS_CMD 2>&1 || true'",
    ),
    (
        "CONTROL_PROGRAM_DETAILS",
        "echo ====MOTION_RUN_SH; "
        "sed -n '1,240p' /opt/robot/share/motion_master/scripts/run.sh 2>/dev/null; "
        "echo ====ROBOT_RUN_SH; "
        "sed -n '1,240p' /opt/robot/share/robot_server/scripts/run.sh 2>/dev/null; "
        "for p in motion_master robot_server; do "
        "echo ====\u0024p; pid=\u0024(pgrep -x \u0024p | head -1); "
        "exe=\u0024(readlink -f /proc/\u0024pid/exe 2>/dev/null || true); "
        "echo pid=\u0024pid exe=\u0024exe; strings -a \"\u0024exe\" 2>/dev/null | "
        "grep -Ei 'SDK_MODE|MOTION_SDK_MODE|StartSdk|StopSdk|sdk.control|JOINTS_CMD|JOINTS_DATA|StdSrvInt32' "
        "| head -500; done; "
        "echo ====SDK_LOGS; journalctl -u motion_master.service -u robot_server.service "
        "--no-pager 2>/dev/null | grep -Ei 'sdk|JOINTS_CMD' | tail -300",
    ),
    (
        "MOTION_BINARY_SDK_SYMBOLS",
        "exe=/opt/robot/share/motion_master/bin/motion_master; "
        "echo ====FILE; file \u0024exe; "
        "echo ====SYMBOLS; nm -C \u0024exe 2>/dev/null | "
        "grep -Ei 'sdk|JointsCmd|StartSdk|StopSdk' | head -500; "
        "echo ====DYNAMIC_SYMBOLS; objdump -T -C \u0024exe 2>/dev/null | "
        "grep -Ei 'sdk|JointsCmd|StartSdk|StopSdk' | head -500; "
        "echo ====STRINGS; strings -a -t x \u0024exe 2>/dev/null | "
        "grep -Ei 'SDK_MODE|MOTION_SDK_MODE|StartSdk|StopSdk|sdk.control|JOINTS_CMD|JOINTS_DATA|SetJointCommand' "
        "| head -1000; "
        "echo ====CONFIG_TEXT; find /opt/robot/share/motion_master "
        "-maxdepth 5 -type f \\! -path '*/bin/*' -print 2>/dev/null | sort; "
        "grep -RInE --exclude='*.so*' 'sdk|SDK_MODE|JOINTS_CMD' "
        "/opt/robot/share/motion_master /opt/robot/share/robot_server "
        "2>/dev/null | head -500",
    ),
    (
        "SDK_FUNCTION_DISASSEMBLY",
        "exe=/opt/robot/share/motion_master/bin/motion_master; "
        "echo ====SIZES; nm -S -C \u0024exe 2>/dev/null | "
        "grep -E 'DdsInterface::StartSdkControl|qw::SdkControlState::(HandleCMD|OnEnter|LoseControlJudge)' ; "
        "echo ====START_SDK; objdump -d -C --start-address=0xd20a0 --stop-address=0xd2400 "
        "\u0024exe 2>/dev/null; "
        "echo ====HANDLE_CMD; objdump -d -C --start-address=0xd06b0 --stop-address=0xd0d80 "
        "\u0024exe 2>/dev/null; "
        "echo ====ON_ENTER; objdump -d -C --start-address=0xc93f0 --stop-address=0xc9a80 "
        "\u0024exe 2>/dev/null; "
        "echo ====LOSE_CONTROL; objdump -d -C --start-address=0x9e6b0 --stop-address=0x9ec00 "
        "\u0024exe 2>/dev/null",
    ),
    (
        "SDK_ENTRY_EXIT_DETAILS",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "r=/opt/robot/share/robot_server/bin/robot_server; "
        "echo ====START_SDK_TAIL; objdump -d -C --start-address=0xd23e0 --stop-address=0xd2590 "
        "\u0024m 2>/dev/null; "
        "echo ====MOTION_RODATA; objdump -s --start-address=0x159000 --stop-address=0x159140 "
        "\u0024m 2>/dev/null; "
        "echo ====CHANGELOG; grep -nEi 'sdk|joint' "
        "/opt/robot/share/motion_master/change_log.md 2>/dev/null | tail -200; "
        "echo ====ROBOT_SERVER_SDK_SYMBOLS; file \u0024r; nm -S -C \u0024r 2>/dev/null | "
        "grep -Ei 'sdk|MOTION_SDK_MODE|StdSrvInt32' | head -500; "
        "echo ====ROBOT_SERVER_SDK_STRINGS; strings -a -t x \u0024r 2>/dev/null | "
        "grep -Ei 'sdk|MOTION_SDK_MODE|/SDK_MODE' | head -500",
    ),
    (
        "SDK_STATE_FUNCTIONS",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "echo ====SIZES; nm -S -C \u0024m 2>/dev/null | "
        "grep -E 'qw::SdkControlState::(Run|OnEnter|OnExit)|EcanHardwareInterface::SetJointCommand_sdk'; "
        "echo ====RUN; objdump -d -C --start-address=0xb8f00 --stop-address=0xb9800 "
        "\u0024m 2>/dev/null; "
        "echo ====ON_ENTER; objdump -d -C --start-address=0xc93f0 --stop-address=0xc96c0 "
        "\u0024m 2>/dev/null; "
        "echo ====ON_EXIT; objdump -d -C --start-address=0xceba0 --stop-address=0xcf000 "
        "\u0024m 2>/dev/null",
    ),
    (
        "LIVE_MOTION_STATE",
        "bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
        "for t in /MOTION_STATE /MOTION_STATUS /fault_event; do "
        "echo ====\u0024t; timeout 8 ros2 topic echo --once \u0024t 2>&1 || true; done'",
    ),
    (
        "PYTHON_MESSAGE_RUNTIME",
        "bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; python3 - <<\"PY\"\n"
        "import rclpy\n"
        "from drdds.msg import JointsDataCmd\n"
        "from drdds.srv import StdSrvInt32\n"
        "m = JointsDataCmd()\n"
        "print(\"rclpy\", rclpy.__file__)\n"
        "print(\"joint_count\", len(m.data.joints_data))\n"
        "print(\"joint_type\", type(m.data.joints_data[0]).__name__)\n"
        "print(\"service_request\", StdSrvInt32.Request())\n"
        "PY'",
    ),
)


def main() -> None:
    import sys

    selected = set(sys.argv[1:])
    client, _profile = connect()
    try:
        for label, command in READ_ONLY_PROBES:
            if selected and label not in selected:
                continue
            print(f"\n===== {label} =====")
            code, output = run_command(client, command, timeout=45)
            print(f"exit={code}")
            print(output)
    finally:
        client.close()


if __name__ == "__main__":
    main()
