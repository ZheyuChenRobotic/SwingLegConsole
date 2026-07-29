#!/bin/sh

# CD1 simple entry point.  Joint 4 is automatically treated as a wheel.
# Defaults are intentionally usable: leg 1, joint 1, 10 cycles.

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
BASE_SOURCE="$SCRIPT_DIR/cd1_direct_controller.cpp"
CYCLE_SOURCE="$SCRIPT_DIR/cd1_cycle_controller.cpp"
BINARY="$SCRIPT_DIR/cd1_cycle_controller"

show_help() {
    echo "用法："
    echo "  ./joint_test.sh joint 腿 关节 次数"
    echo "  ./joint_test.sh joints 腿 关节列表 次数"
    echo "  ./joint_test.sh legs 腿列表 次数"
    echo ""
    echo "例子："
    echo "  ./joint_test.sh joint 1 2 10"
    echo "  ./joint_test.sh joints 1 1,2,4 10"
    echo "  ./joint_test.sh legs 1,2,3,4 10"
    echo ""
    echo "关节4是轮子；次数自动按圈数计算。"
}

if [ "${1:-}" = "--help" ] || [ "${1:-}" = "-h" ]; then
    show_help
    exit 0
fi

if [ "$(id -u)" -ne 0 ]; then
    exec sudo "$0" "$@"
fi

if [ ! -f "$BASE_SOURCE" ] || [ ! -f "$CYCLE_SOURCE" ]; then
    echo "ERROR 缺少 cd1_direct_controller.cpp 或 cd1_cycle_controller.cpp"
    exit 1
fi

if [ ! -x "$BINARY" ] ||
   [ "$BASE_SOURCE" -nt "$BINARY" ] ||
   [ "$CYCLE_SOURCE" -nt "$BINARY" ]; then
    echo "BUILD 正在编译控制器"
    if ! g++ -std=c++17 -O2 -Wall -Wextra -pedantic \
        "$CYCLE_SOURCE" -o "$BINARY" -pthread; then
        echo "ERROR 编译失败；设备需要安装 g++"
        exit 1
    fi
fi

MODE=${1:-joint}
case "$MODE" in
    joint)
        LEGS=${2:-1}
        JOINTS=${3:-1}
        COUNT=${4:-10}
        ;;
    joints)
        LEGS=${2:-1}
        JOINTS=${3:-1,2,3,4}
        COUNT=${4:-10}
        ;;
    legs)
        LEGS=${2:-1,2,3,4}
        JOINTS=1,2,3,4
        COUNT=${3:-10}
        ;;
    *)
        echo "WARNING 未识别模式 $MODE，自动使用：腿1、关节1、10次"
        LEGS=1
        JOINTS=1
        COUNT=10
        ;;
esac

restore_services() {
    systemctl start motion_master.service robot_server.service >/dev/null 2>&1 || true
}
trap restore_services EXIT

# Replace an older copy instead of rejecting this start request.
for OLD_PID in $(pgrep -f '[c]d1_cycle_controller --cycle' 2>/dev/null || true); do
    kill -INT "$OLD_PID" 2>/dev/null || true
done

# Direct ECAN motion owns the command path during the test.  Service failures
# are warnings only; the controller is still started and reports live status.
systemctl stop robot_server.service motion_master.service >/dev/null 2>&1 || \
    echo "WARNING 控制服务未完全停止，仍继续启动直连测试"

"$BINARY" --cycle \
    --legs "$LEGS" \
    --joints "$JOINTS" \
    --count "$COUNT" \
    --max-travel 0.10 \
    --frequency 0.10 \
    --kp 80 \
    --kd 4 \
    --torque-limit 3.0 \
    --wheel-speed 0.50 \
    --wheel-kd 1 \
    --wheel-torque-limit 2.0
RESULT=$?

exit "$RESULT"
