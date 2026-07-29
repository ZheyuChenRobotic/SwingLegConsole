from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


COMMANDS = (
    (
        "ECAN_HEADERS_AND_MODES",
        "find /opt/robot/include /opt/robot/share /opt/ros/jazzy/include "
        "-type f \\( -iname '*ecan*.h' -o -iname '*ecan*.hpp' "
        "-o -iname '*joint*.h' -o -iname '*joint*.hpp' \\) "
        "-print 2>/dev/null | sort | head -800; "
        "echo MODE_STRINGS; "
        "strings -a /opt/robot/lib/libecanmaster.so 2>/dev/null | "
        "grep -Eai 'velocity|speed|operation.?mode|position|torque|control' "
        "| head -500",
    ),
    (
        "SDK_MAPPING_SYMBOLS",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "nm -S -C $m 2>/dev/null | "
        "grep -E 'EcanHardwareInterface::SetJointCommand_sdk|"
        "SdkControlState::HandleCMD|OperationModeChange|SetJointsCMD' "
        "| head -300; "
        "strings -a -t x $m 2>/dev/null | "
        "grep -Eai 'velocity.?mode|speed.?mode|wheel|SetJointCommand_sdk|"
        "operation.?mode|control_word' | head -500",
    ),
    (
        "SDK_FIELD_MAPPING",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -d -C --no-show-raw-insn "
        "--start-address=0xd06b0 --stop-address=0xd0d80 $m 2>/dev/null",
    ),
    (
        "HARDWARE_FIELD_MAPPING",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -d -C --no-show-raw-insn "
        "--start-address=0xb8c20 --stop-address=0xb8f00 $m 2>/dev/null",
    ),
    (
        "ECAN_DDS_HANDLER",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "nm -S -C $m 2>/dev/null | grep 'ecan::ECAN2DDS::Handler'; "
        "objdump -d -C --no-show-raw-insn "
        "--start-address=0xf9ee0 --stop-address=0xfa800 $m 2>/dev/null",
    ),
    (
        "MOTION_COMMAND_REFERENCES",
        "grep -RInE --exclude='*.so*' --exclude='*.pyc' "
        "'MOTION_CMD|motion.?cmd|wheel|velocity.?mode|control_word|SDK_MODE' "
        "/opt/robot/samples /opt/robot/share /opt/ros/jazzy/share/drdds "
        "2>/dev/null | head -1000",
    ),
    (
        "OPERATION_MODE_CALLERS",
        "for m in /opt/robot/share/ecan_master/bin/ecan-master "
        "/opt/robot/share/motion_master/bin/motion_master; do "
        "echo ====FILE=$m; "
        "objdump -d -C --no-show-raw-insn $m 2>/dev/null | "
        "grep -B40 -A18 'Motor::OperationModeChange.*@plt' | head -1800; "
        "done",
    ),
    (
        "MOTOR_CONSTRUCTOR_CALLERS",
        "for m in /opt/robot/share/ecan_master/bin/ecan-master "
        "/opt/robot/share/motion_master/bin/motion_master; do "
        "echo ====FILE=$m; "
        "objdump -d -C --no-show-raw-insn $m 2>/dev/null | "
        "grep -B34 -A12 'Motor::Motor.*@plt' | head -1000; "
        "done",
    ),
)


def main() -> int:
    selected = set(sys.argv[1:])
    client, _ = connect(True)
    try:
        for label, command in COMMANDS:
            if selected and label not in selected:
                continue
            code, output = run_command(client, command, timeout=60)
            print(f"===== {label} exit={code} =====")
            print(output)
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
