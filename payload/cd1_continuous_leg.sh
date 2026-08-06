#!/bin/sh
set -eu

LEG="${1:-1}"
MINUTES="${2:-1}"
SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
RUNTIME_DIR="${CD1_RUNTIME_DIR:-$SCRIPT_DIR}"

case "$LEG" in
    1) LEGS_MASK=1 ;;
    2) LEGS_MASK=2 ;;
    3) LEGS_MASK=4 ;;
    4) LEGS_MASK=8 ;;
    *)
        echo "腿编号只能是 1、2、3、4" >&2
        exit 2
        ;;
esac

case "$MINUTES" in
    ''|*[!0-9]*)
        echo "运行分钟数必须是 1～360 的整数" >&2
        exit 2
        ;;
esac
if [ "$MINUTES" -lt 1 ] || [ "$MINUTES" -gt 360 ]; then
    echo "运行分钟数必须是 1～360 的整数" >&2
    exit 2
fi

TEST_SECONDS="${CD1_TEST_SECONDS_OVERRIDE:-$((MINUTES * 60))}"
case "$TEST_SECONDS" in
    ''|*[!0-9]*)
        echo "内部运行秒数无效" >&2
        exit 2
        ;;
esac
if [ "$TEST_SECONDS" -lt 2 ] || [ "$TEST_SECONDS" -gt 21600 ]; then
    echo "内部运行秒数必须是 2～21600" >&2
    exit 2
fi

cd -- "$RUNTIME_DIR"
test -x ./swing_leg_run
test -r ./swing_leg_run.ini
test -r ./libcd1_factory_joint_isolator.so
test "$(systemctl is-active motion_master.service)" = active
test "$(systemctl is-active robot_server.service)" = active
ip -brief link show eth1 | grep -q LOWER_UP
test -z "$(pgrep -x swing_leg_run 2>/dev/null || true)"

sed -i -E \
    "s/^enable_legs_mask=.*/enable_legs_mask=0x$(printf '%X' "$LEGS_MASK")/" \
    ./swing_leg_run.ini

echo "整腿持续测试开始：腿${LEG}，关节1～3往复，关节4持续转动，${MINUTES}分钟"
echo "需要提前结束时按 Ctrl+C"

RUN_TIMEOUT=$((TEST_SECONDS + 22))
set +e
timeout --signal=INT --kill-after=4s "${RUN_TIMEOUT}s" \
    env \
    LD_PRELOAD=./libcd1_factory_joint_isolator.so \
    CD1_LEGS_MASK="$LEGS_MASK" \
    CD1_JOINTS_MASK=15 \
    CD1_TEST_SECONDS="$TEST_SECONDS" \
    CD1_POSITION_AMPLITUDE=0.20 \
    CD1_POSITION_FREQUENCY=0.15 \
    CD1_BODY_KP=180 \
    CD1_BODY_KD=2 \
    CD1_J23_KP=140 \
    CD1_J23_KD=6 \
    CD1_WHEEL_SPEED=1.0 \
    CD1_WHEEL_KD=100 \
    CD1_WHEEL_ALTERNATE=0 \
    CD1_LIMIT_BOUNCE=1 \
    CD1_LIMIT_SPEED=0.55 \
    CD1_LIMIT_STALL_VELOCITY=0.06 \
    CD1_LIMIT_SEAT_SECONDS=0.30 \
    CD1_LIMIT_BACKOFF_SECONDS=0.80 \
    CD1_LIMIT_APPROACH_SECONDS=12 \
    ./swing_leg_run
RESULT=$?
set -e

if [ "$RESULT" -eq 0 ] || [ "$RESULT" -eq 124 ] || [ "$RESULT" -eq 130 ]; then
    echo "整腿持续测试结束：腿${LEG}"
    exit 0
fi
echo "整腿持续测试异常退出：exit=${RESULT}" >&2
exit "$RESULT"
