from __future__ import annotations

"""Read-only inspection of the factory motion-state 0x12 joint-test route."""

import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command


READ_ONLY_SCRIPT = r"""
set -u
m=/opt/robot/share/motion_master/bin/motion_master
p=/opt/robot/share/motion_master/run_policy/lib/arm/CD1/libCD1RunPolicy.so
echo JOINT_TEST_ROS_INTERFACES
bash -lc 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
ros2 topic list -t | grep -Eai "joint|test|motion_state|gait|steer" || true
ros2 service list -t | grep -Eai "joint|test|motion|sdk|home" || true'
echo MOTION_MASTER_JOINT_TEST_SYMBOLS
nm -S -C "$m" 2>/dev/null |
grep -Eai 'joint.*(test|state|mode|command)|test.*joint|JointControl|JointCmd' |
head -1200 || true
echo MOTION_MASTER_JOINT_TEST_STRINGS
strings -a -t x "$m" 2>/dev/null |
grep -Eai 'joint.?test|test.?joint|关节测试|target_mode|MOTION_STATE|JOINTS_CMD' |
head -1200 || true
echo POLICY_JOINT_TEST_SYMBOLS
nm -S -C "$p" 2>/dev/null |
grep -Eai 'joint.*(test|state|mode|command)|test.*joint|JointControl|JointCmd' |
head -1600 || true
echo POLICY_JOINT_TEST_STRINGS
strings -a -t x "$p" 2>/dev/null |
grep -Eai 'joint.?test|test.?joint|关节测试|target_mode|joint.?command' |
head -1200 || true
echo JOINT_TEST_CONFIG_REFERENCES
grep -RInaE --exclude='*.so*' --exclude='*.bin' --exclude='*.onnx' \
'0x12|target_mode[^0-9]*18|joint.?test|test.?joint|关节测试' \
/opt/robot/config /opt/robot/share /opt/robot/samples 2>/dev/null |
head -1600 || true
echo JOINT_TEST_LOG_HISTORY
grep -RInaE 'target_mode: 18|target_mode: 0x12|joint.?test|关节测试' \
/var/opt/robot/log 2>/dev/null | tail -1200 || true
"""


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    client, _profile = connect()
    try:
        code, output = run_command(client, READ_ONLY_SCRIPT, timeout=45)
        print(f"JOINT_TEST_INSPECTION_EXIT={code}")
        print(output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
