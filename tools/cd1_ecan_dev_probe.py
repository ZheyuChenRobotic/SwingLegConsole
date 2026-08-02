from __future__ import annotations

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


COMMANDS = (
    (
        "MOTOR_ENABLE_DISASM",
        "b=/opt/robot/lib/libecanmaster.so; "
        "objdump -d -C --no-show-raw-insn "
        "--start-address=0x1ed80 --stop-address=0x1f390 $b",
    ),
    (
        "APP_SYMBOLS",
        "b=/home/user/swing-leg-test-direct/swing_leg_run; "
        "nm -C -n $b | grep -E ' (main|ECANDeviceInit|handleMotorData|jointMask|jointIds|joint_unit|ecanMotor|motor)($|\\()'",
    ),
    (
        "APP_DISASM_INIT",
        "b=/home/user/swing-leg-test-direct/swing_leg_run; "
        "objdump -d -C --no-show-raw-insn $b | "
        "sed -n '/<ECANDeviceInit()/,/^$/p; /<handleMotorData(/,/^$/p'",
    ),
    (
        "SOCKET_SYMBOLS",
        "b=/home/user/swing-leg-test-direct/swing_leg_run; "
        "nm -C -n $b | grep -E 'SocketRaw|JointUnit|joint_unit|jointIds|jointMask'",
    ),
    (
        "SOCKET_DISASM",
        "b=/home/user/swing-leg-test-direct/swing_leg_run; "
        "objdump -d -C --no-show-raw-insn $b | "
        "sed -n '/<SocketRaw::SocketRaw/,/^$/p; /<SocketRaw::Send(/,/^$/p; /<SocketRaw::Receive(/,/^$/p'",
    ),
    (
        "APP_RODATA",
        "b=/home/user/swing-leg-test-direct/swing_leg_run; "
        "objdump -s --start-address=0x8e50 --stop-address=0x9000 $b",
    ),
    (
        "LIB_MOTOR_DISASM",
        "b=/opt/robot/lib/libecanmaster.so; "
        "objdump -d -C --no-show-raw-insn --start-address=0x1beb0 --stop-address=0x1cc10 $b; "
        "objdump -d -C --no-show-raw-insn --start-address=0x1f380 --stop-address=0x1f900 $b",
    ),
    (
        "LIB_SET_CMD_ONLY",
        "b=/opt/robot/lib/libecanmaster.so; "
        "objdump -d -C --no-show-raw-insn --start-address=0x1ca60 --stop-address=0x1cbdc $b",
    ),
    (
        "ECAN_CMD_CALLBACK_ONLY",
        "b=/opt/robot/share/ecan_master/bin/ecan-master; "
        "objdump -d -C --no-show-raw-insn --start-address=0x51a00 --stop-address=0x51cc0 $b",
    ),
    (
        "MOTOR_CALLERS",
        "sym=$(nm -D /opt/robot/lib/libecanmaster.so | awk '/ecan.*MotorC1/ {print $3; exit}'); "
        "echo SYMBOL=$sym; "
        "find /opt/robot /home/user -type f -size -100M -print0 2>/dev/null | "
        "xargs -0 -r grep -a -l -m1 \"$sym\" 2>/dev/null | head -100",
    ),
    (
        "MOTOR_CALL_SITES",
        "for b in /opt/robot/share/ecan_master/bin/ecan-master /opt/robot/share/motion_master/bin/motion_master; do "
        "echo ==== $b; objdump -d -C --no-show-raw-insn $b 2>/dev/null | "
        "grep -B24 -A16 'ecan::Motor::Motor.*@plt' | head -500; done",
    ),
    (
        "ECAN_SERVICE_INFO",
        "systemctl list-unit-files --no-legend 2>/dev/null | grep -i ecan || true; "
        "strings -a /opt/robot/share/ecan_master/bin/ecan-master | "
        "grep -Ei 'usage|help|eth[0-9]|interface|joint|port|config' | head -300",
    ),
    (
        "ECAN_CMD_SYMBOLS",
        "b=/opt/robot/share/ecan_master/bin/ecan-master; nm -C -n $b | "
        "grep -E 'joint.*cmd|cmd.*joint|ECAN2DDS::.*callback|motor_callback' | head -200",
    ),
    (
        "ECAN_SET_CMD_CALLS",
        "b=/opt/robot/share/ecan_master/bin/ecan-master; "
        "objdump -d -C --no-show-raw-insn $b 2>/dev/null | "
        "grep -B100 -A24 'Motor::SetJointsCMD.*@plt' | head -1800",
    ),
    (
        "BINARY_DEPS",
        "b=/home/user/swing-leg-test-direct/swing_leg_run; "
        "file $b; ldd $b; readelf -d $b 2>/dev/null | grep NEEDED; "
        "nm -D -C $b 2>/dev/null | grep -E 'ecan::|JointUnit|Motor::' | head -500",
    ),
    (
        "HEADERS_AND_LIBS",
        "find /opt/robot/include /opt/robot/share -maxdepth 7 -type f "
        "\\( -iname '*ecan*.h' -o -iname '*ecan*.hpp' -o -iname '*joint*.h' "
        "-o -iname '*joint*.hpp' -o -iname 'libecan*.so*' \\) "
        "-print 2>/dev/null | sort | head -1200",
    ),
    (
        "COMPILER",
        "command -v g++; g++ --version | head -2; command -v cmake; "
        "echo ECAN_SYMBOLS; nm -D -C /opt/robot/lib/libecanmaster.so 2>/dev/null | "
        "grep -E 'ecan::|RobotConfig|JointUnit|SetJointsCMD' | head -1000",
    ),
    (
        "ACTOR_SYMBOLS",
        "nm -D -C /opt/robot/lib/libecanmaster.so 2>/dev/null | "
        "grep -E 'BaseActor|Motor::(MotorEnable|GetJointsRawData|SetJointsCMD|~Motor)' | head -300; "
        "echo LDD; ldd /opt/robot/lib/libecanmaster.so",
    ),
    (
        "OFFICIAL_RODATA",
        "echo ECAN_MASTER; "
        "objdump -s --start-address=0x70f40 --stop-address=0x71020 "
        "/opt/robot/share/ecan_master/bin/ecan-master; "
        "echo MOTION_MASTER; "
        "objdump -s --start-address=0x15be90 --stop-address=0x15bf30 "
        "/opt/robot/share/motion_master/bin/motion_master",
    ),
    (
        "DIRECT_BINARY_SOURCE_INFO",
        "b=/home/user/swing-leg-test-direct/swing_leg_run; "
        "echo SECTIONS; readelf -S $b | grep -E 'debug|symtab|strtab'; "
        "echo SOURCE_STRINGS; strings -a $b | grep -E '\\.(cc|cpp|cxx|hpp|h):?$|/home/|/workspace/|/src/' | head -300; "
        "echo FULL_SYMBOLS; nm -C -n $b | grep -E ' T | t | B | b ' | head -500",
    ),
    (
        "DIRECT_HELPERS_DISASM",
        "b=/home/user/swing-leg-test-direct/swing_leg_run; "
        "objdump -d -C --no-show-raw-insn --start-address=0x5ee8 --stop-address=0x60c8 $b",
    ),
    (
        "DIRECT_SOURCE_SEARCH",
        "find /home /opt /usr/local/src -type f "
        "\\( -iname 'swing_leg_run.cpp' -o -iname '*swing*leg*.cpp' -o -iname 'socketraw.cpp' "
        "-o -iname 'socketraw.h' -o -iname 'socketraw.hpp' \\) -print 2>/dev/null | head -300",
    ),
    (
        "REMOTE_DEBUG_TOOLS",
        "for x in strace tcpdump gdb perf; do printf '%s=' $x; command -v $x || true; done; "
        "echo PROCESSES; ps -eo pid,ppid,stat,args | grep -E '[s]wing_leg_run|[s]wing-leg-test-prewarm' || true",
    ),
    (
        "DIRECT_CORES",
        "echo COREDUMPCTL; sudo -n coredumpctl --no-pager --reverse info cd1_direct_controller 2>/dev/null | head -240 || true; "
        "echo CORE_FILES; find /home/user /tmp -maxdepth 3 -type f -name 'core*' -printf '%p %s bytes\\n' 2>/dev/null | head -50; "
        "echo KERNEL; dmesg --ctime 2>/dev/null | tail -30 || true",
    ),
)


def main() -> int:
    selected = set(sys.argv[1:])
    client, _profile = connect()
    try:
        for label, command in COMMANDS:
            if selected and label not in selected:
                continue
            code, output = run_command(client, command, timeout=60)
            print(f"===== {label} exit={code} =====")
            print(output)
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
