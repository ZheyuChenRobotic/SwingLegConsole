from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


COMMANDS = (
    (
        "MOTION_SDK_SYMBOLS",
        "for m in /opt/robot/share/motion_master/bin/motion_master "
        "/opt/robot/share/robot_server/bin/robot_server; do "
        "echo ====FILE=$m; "
        "nm -S -C $m 2>/dev/null | "
        "grep -Eai 'Motion.*Sdk|Sdk.*Motion|NavCmd|HandleNav|"
        "MOTION_SDK_MODE|UpdateWheelParams|GetCommandWheelParams|"
        "UserCommandInterface' | head -800; "
        "echo STRINGS; strings -a -t x $m 2>/dev/null | "
        "grep -Eai 'MOTION_SDK_MODE|NAV_CMD|wheel.?params|"
        "sdk.?motion|motion.?sdk' | head -500; "
        "done",
    ),
    (
        "WHEEL_PARAM_CALLERS",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -d -C --no-show-raw-insn $m 2>/dev/null | "
        "grep -B100 -A60 "
        "'ThreadSafeUserCommandWrapper::UpdateWheelParams' | head -2400",
    ),
    (
        "VELOCITY_CALLERS",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -d -C --no-show-raw-insn $m 2>/dev/null | "
        "grep -B80 -A24 "
        "'bl.*ThreadSafeUserCommandWrapper::UpdateVelocity' | head -3600",
    ),
    (
        "DDS_INTERFACE_SYMBOLS",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "nm -S -C $m 2>/dev/null | "
        "grep -E 'DdsInterface::|DrDDS.*NavCmd|DrDDS.*Steer' | head -1200",
    ),
    (
        "DDS_CONSTRUCTOR_MAPPING",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "echo TOPIC_STRINGS; strings -a -t x $m 2>/dev/null | "
        "grep -E '/(CHARGE_CMD|NAV_CMD|GAIT|MOTION_SDK_MODE)|"
        "CHARGE_CMD|NAV_CMD' | head -300; "
        "echo CONSTRUCTOR; objdump -d -C --no-show-raw-insn "
        "--start-address=0xf2260 --stop-address=0xf2bc0 $m 2>/dev/null",
    ),
    (
        "STEER_HANDLERS",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "echo HANDLER_STEER; objdump -d -C --no-show-raw-insn "
        "--start-address=0xbab20 --stop-address=0xbb080 $m 2>/dev/null; "
        "echo HANDLER_VEL; objdump -d -C --no-show-raw-insn "
        "--start-address=0xc79b0 --stop-address=0xc7b50 $m 2>/dev/null",
    ),
    (
        "DDS_TOPIC_RODATA",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -s --start-address=0x15bcc0 --stop-address=0x15bd90 "
        "$m 2>/dev/null",
    ),
    (
        "MOTION_STATE_HANDLER",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -d -C --no-show-raw-insn "
        "--start-address=0xd0b60 --stop-address=0xd1260 $m 2>/dev/null",
    ),
    (
        "MOTION_STATE_NAMES",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -s --start-address=0x158900 --stop-address=0x158b90 "
        "$m 2>/dev/null; "
        "echo STATE_STRINGS; strings -a -t x $m 2>/dev/null | "
        "grep -Eai 'target_mode|motion.?state|damping|stand|normal|"
        "wheel.?mode|control.?mode' | head -800",
    ),
    (
        "MOTION_STATE_RODATA",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -s --start-address=0x158960 --stop-address=0x158a20 "
        "$m 2>/dev/null",
    ),
    (
        "CART_STATE_SYMBOLS",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "echo SYMBOLS; nm -S -C $m 2>/dev/null | "
        "grep -Eai 'car|vehicle|wheel|skate|roll|drive|move.?state' "
        "| head -1800; "
        "echo STRINGS; strings -a -t x $m 2>/dev/null | "
        "grep -Eai 'car|vehicle|wheel|skate|roll|drive|small.?car' "
        "| head -1200",
    ),
    (
        "CART_POLICY_SYMBOLS",
        "for m in "
        "/opt/robot/share/motion_master/run_policy/lib/arm/CD1/"
        "libCD1RunPolicy.so "
        "/opt/robot/share/motion_master/run_policy/lib/arm/*/*.so; do "
        "test -f \"$m\" || continue; echo ====FILE=$m; "
        "nm -S -C \"$m\" 2>/dev/null | "
        "grep -Eai 'car|vehicle|wheel|skate|roll|drive|move.?state' "
        "| head -1800; "
        "strings -a -t x \"$m\" 2>/dev/null | "
        "grep -Eai 'car|vehicle|wheel|skate|roll|drive|small.?car' "
        "| head -1200; done",
    ),
    (
        "CART_POLICY_CALLERS",
        "m=/opt/robot/share/motion_master/run_policy/lib/arm/CD1/"
        "libCD1RunPolicy.so; "
        "echo MODEL_SYMBOLS; nm -S -C \"$m\" 2>/dev/null | "
        "grep -E 'CD1ModelInference|CD1CargoPolicy|wheel_idx' | head -1200; "
        "echo SWITCH_CALLERS; objdump -d -C --no-show-raw-insn \"$m\" "
        "2>/dev/null | grep -B90 -A130 "
        "'bl.*CD1ModelInference::switchToCargo' | head -1800",
    ),
    (
        "CART_POLICY_COMMAND_MAPPING",
        "m=/opt/robot/share/motion_master/run_policy/lib/arm/CD1/"
        "libCD1RunPolicy.so; "
        "echo SWITCH; objdump -d -C --no-show-raw-insn "
        "--start-address=0xc280 --stop-address=0xc2a0 \"$m\" 2>/dev/null; "
        "echo UPDATE_COMMAND; objdump -d -C --no-show-raw-insn "
        "--start-address=0xc360 --stop-address=0xc610 \"$m\" 2>/dev/null; "
        "echo LOG_STRINGS; strings -a -t x \"$m\" 2>/dev/null | "
        "grep -Eai 'cargo|function.?group|target.?mode|target.?gait|"
        "wheel|user.?command' | head -1800",
    ),
    (
        "CART_POLICY_CONFIG_REFERENCES",
        "grep -RInaE --exclude='*.so*' --exclude='*.bin' "
        "--exclude='*.onnx' "
        "'cargo|Cargo|CARGO|wheel_idx|switchToCargo|FunctionGroup' "
        "/opt/robot/share/motion_master /opt/robot/config "
        "2>/dev/null | head -2500",
    ),
    (
        "CART_POLICY_CONSTRUCTOR",
        "m=/opt/robot/share/motion_master/run_policy/lib/arm/CD1/"
        "libCD1RunPolicy.so; "
        "echo CONSTRUCTOR_CALLS; objdump -d -C --no-show-raw-insn "
        "--start-address=0x119b0 --stop-address=0x12b80 \"$m\" "
        "2>/dev/null | grep -B18 -A24 -E "
        "'_M_allocate_node|_M_emplace|_M_insert|operator\\[|#0x100|"
        "#0x200|#0xf0|#0x10|#0x11'; "
        "echo RELOCATIONS; readelf -rW \"$m\" 2>/dev/null | "
        "grep -Eai 'cargo|gait|function|policy' | head -1200",
    ),
    (
        "CART_POLICY_FUNCTION_GROUP_DISPATCH",
        "m=/opt/robot/share/motion_master/run_policy/lib/arm/CD1/"
        "libCD1RunPolicy.so; "
        "objdump -d -C --no-show-raw-insn "
        "--start-address=0x10f00 --stop-address=0x112b0 \"$m\" "
        "2>/dev/null",
    ),
    (
        "QW_STATE_SYMBOLS",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "nm -S -C \"$m\" 2>/dev/null | "
        "grep -E 'qw::.*State|QwStateMachine::' | head -2400",
    ),
    (
        "QW_STATE_MACHINE_DISASM",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "echo GET_STATE; objdump -d -C --no-show-raw-insn "
        "--start-address=0xc9ab0 --stop-address=0xc9c90 \"$m\" 2>/dev/null; "
        "echo STATE_TRANSITIONS; nm -S -C \"$m\" 2>/dev/null | "
        "grep -E 'QwStateMachine::.*(State|Mode|Switch|Trans|Run|Update)' "
        "| head -1000",
    ),
    (
        "QW_NEXT_STATE_DISASM",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "echo IDLE_NEXT; objdump -d -C --no-show-raw-insn "
        "--start-address=0xcd3b0 --stop-address=0xcd790 \"$m\" 2>/dev/null; "
        "echo RL_NEXT; objdump -d -C --no-show-raw-insn "
        "--start-address=0xcf7a0 --stop-address=0xcfc90 \"$m\" 2>/dev/null; "
        "echo STAND_NEXT; objdump -d -C --no-show-raw-insn "
        "--start-address=0xce140 --stop-address=0xce3e0 \"$m\" 2>/dev/null",
    ),
    (
        "MOTION_STATE_LOG_HISTORY",
        "grep -RInaE '小车移动|target_mode: 16|target_mode.*0x10|"
        "Motion State.*16|MOTION_STATE.*16' "
        "/var/opt/robot/log 2>/dev/null | tail -800",
    ),
    (
        "MOTION_STATE_RECENT_CONTEXT",
        "f=/var/opt/robot/log/2026_0731/"
        "motion_master.2026_0731.log; "
        "n=$(grep -n 'target_mode: 16' \"$f\" 2>/dev/null | "
        "tail -1 | cut -d: -f1); "
        "test -n \"$n\" || exit 0; "
        "start=$((n>60 ? n-60 : 1)); end=$((n+180)); "
        "sed -n \"${start},${end}p\" \"$f\"",
    ),
    (
        "MOTION_STATE_PROBE_TIME_LOGS",
        "grep -RInaE '13:30:(1[4-9]|2[0-5])' "
        "/var/opt/robot/log/2026_0731 2>/dev/null | tail -1600",
    ),
    (
        "MOTION_SDK_SERVICE",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -d -C --no-show-raw-insn "
        "--start-address=0xd20a0 --stop-address=0xd2590 $m 2>/dev/null",
    ),
    (
        "GAIT_MAPPING",
        "echo TEXT_REFERENCES; "
        "grep -RInE --exclude='*.so*' --exclude='*.pyc' "
        "'0x2001|0x2002|0x2003|0x2004|0x2006|0x2008|"
        "8193|8194|8195|8196|8198|8200|wheel.?gait|gait.?wheel' "
        "/opt/robot/share /opt/robot/config /opt/robot/samples "
        "2>/dev/null | head -1500; "
        "echo SYMBOLS; "
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "nm -S -C $m 2>/dev/null | "
        "grep -Eai 'gait|wheel' | head -1600; "
        "echo STRINGS; strings -a -t x $m 2>/dev/null | "
        "grep -Eai 'gait|wheel|skate|roll|drive' | head -1800",
    ),
    (
        "GAIT_HANDLER",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -d -C --no-show-raw-insn "
        "--start-address=0xd1340 --stop-address=0xd1ef0 $m 2>/dev/null",
    ),
    (
        "GAIT_1001_BRANCH",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -d -C --no-show-raw-insn "
        "--start-address=0xd1340 --stop-address=0xd1ef0 $m 2>/dev/null | "
        "grep -B50 -A80 -E 'mov[[:space:]]+w[0-9]+, #0x1001'",
    ),
    (
        "GAIT_NAMES",
        "m=/opt/robot/share/motion_master/bin/motion_master; "
        "objdump -s --start-address=0x158b00 --stop-address=0x159080 "
        "$m 2>/dev/null",
    ),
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
