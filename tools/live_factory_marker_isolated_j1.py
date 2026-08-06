from __future__ import annotations

import argparse
import math
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    FACTORY_BINARY,
    FACTORY_CONFIG,
    FACTORY_DIR,
    connect,
    run_command,
)
from tools.live_factory_isolated_joint_v090 import (
    REMOTE_ISOLATOR,
    REMOTE_SNIFFER,
    stage_and_build,
)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run leg-1 J1 after the vendor start marker with exclusive ECAN ownership"
    )
    parser.add_argument("--seconds", type=float, default=6.0)
    parser.add_argument("--amplitude", type=float, default=0.25)
    parser.add_argument("--frequency", type=float, default=0.10)
    parser.add_argument("--kp", type=int, default=800)
    parser.add_argument("--kd", type=int, default=40)
    parser.add_argument("--torque", type=float, default=5.0)
    args = parser.parse_args()
    if not 2.0 <= args.seconds <= 15.0:
        parser.error("--seconds must be within 2..15")
    if not 0.02 <= args.amplitude <= 0.40:
        parser.error("--amplitude must be within 0.02..0.40 rad")
    if not 0.05 <= args.frequency <= 0.20:
        parser.error("--frequency must be within 0.05..0.20 Hz")
    if not 0 <= args.kp <= 1000 or not 0 <= args.kd <= 100:
        parser.error("--kp/--kd are outside the test range")
    if not 0.0 <= args.torque <= 30.0:
        parser.error("--torque must be within 0..30 Nm")

    client, profile = connect(True)
    command_timeout = math.ceil(args.seconds) + 35
    sniff_timeout = math.ceil(args.seconds) + 18
    try:
        print(f"MARKER_ISOLATED_CONNECTED host={profile['selected_host']}", flush=True)
        stage_and_build(client)
        script = (
            f"cd -- {shlex.quote(FACTORY_DIR)}; "
            "factory_pid=''; sniff_pid=''; "
            "cleanup() { "
            "if test -n \"$factory_pid\"; then "
            "kill -INT \"$factory_pid\" 2>/dev/null || true; "
            "sleep 0.2; kill -TERM \"$factory_pid\" 2>/dev/null || true; "
            "wait \"$factory_pid\" 2>/dev/null || true; fi; "
            "if test -n \"$sniff_pid\"; then "
            "kill -INT \"$sniff_pid\" 2>/dev/null || true; "
            "wait \"$sniff_pid\" 2>/dev/null || true; fi; "
            "systemctl start robot_server.service motion_master.service "
            ">/dev/null 2>&1 || true; "
            "i=0; while test -z \"$(pgrep -x motion_master 2>/dev/null)\" "
            "&& test $i -lt 30; do sleep 1; i=$((i+1)); done; "
            "echo MARKER_ISOLATED_RESTORED "
            "motion_master=$(systemctl is-active motion_master.service) "
            "robot_server=$(systemctl is-active robot_server.service); "
            "}; trap cleanup EXIT INT TERM; "
            "test \"$(systemctl is-active motion_master.service)\" = active; "
            "test \"$(systemctl is-active robot_server.service)\" = active; "
            "ip -brief link show eth1 | grep -q LOWER_UP; "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
            "sed -i -E "
            + shlex.quote("s/^enable_legs_mask=.*/enable_legs_mask=0x1/")
            + " "
            + shlex.quote(FACTORY_CONFIG)
            + "; "
            "rm -f marker_factory.log marker_sniff.log; "
            f"timeout --signal=INT --kill-after=3s {sniff_timeout}s "
            f"{shlex.quote(REMOTE_SNIFFER)} --sniff {sniff_timeout - 1} "
            ">marker_sniff.log 2>&1 & sniff_pid=$!; "
            "sleep 0.5; "
            f"timeout --signal=INT --kill-after=3s {command_timeout - 5}s "
            "stdbuf -oL -eL env "
            f"LD_PRELOAD={shlex.quote(REMOTE_ISOLATOR)} "
            "CD1_ISOLATE_LEG=1 CD1_LEGS_MASK=1 "
            "CD1_ISOLATE_JOINT=1 CD1_TARGET_JOINT=1 CD1_JOINTS_MASK=1 "
            f"CD1_TEST_SECONDS={args.seconds:.3f} "
            f"CD1_POSITION_AMPLITUDE={args.amplitude:.3f} "
            f"CD1_POSITION_FREQUENCY={args.frequency:.3f} "
            f"CD1_BODY_KP={args.kp} CD1_BODY_KD={args.kd} "
            f"CD1_BODY_TORQUE_FF={args.torque:.3f} "
            "CD1_BYPASS_VENDOR_GAIN_GATE=1 "
            "CD1_PRESERVE_UNSELECTED_CONTROL_CODES=1 "
            "CD1_J1_ONE_SIDED=1 CD1_POSITION_CENTER_SHIFT=0 "
            f"{shlex.quote(FACTORY_BINARY)} "
            ">marker_factory.log 2>&1 & factory_pid=$!; "
            "deadline=$(( $(date +%s) + 10 )); "
            "while ! grep -q '测试开始' marker_factory.log 2>/dev/null "
            "&& kill -0 \"$factory_pid\" 2>/dev/null "
            "&& test $(date +%s) -lt $deadline; do sleep 0.01; done; "
            "grep -q '测试开始' marker_factory.log "
            "|| { echo MARKER_ISOLATED_FAILED stage=start_marker; "
            "cat marker_factory.log; exit 31; }; "
            "echo MARKER_ISOLATED_START_MARKER; "
            "systemctl stop motion_master.service "
            "|| { echo MARKER_ISOLATED_FAILED stage=motion_master_stop; exit 32; }; "
            "test \"$(systemctl is-active motion_master.service)\" != active "
            "|| { echo MARKER_ISOLATED_FAILED stage=motion_master_state; exit 33; }; "
            "test \"$(systemctl is-active robot_server.service)\" = active "
            "|| { echo MARKER_ISOLATED_FAILED stage=robot_server_state; exit 34; }; "
            "echo MARKER_ISOLATED_EXCLUSIVE motion_master=inactive robot_server=active; "
            f"sleep {args.seconds + 0.5:.3f}; "
            "kill -INT \"$factory_pid\" 2>/dev/null || true; "
            "sleep 0.3; kill -TERM \"$factory_pid\" 2>/dev/null || true; "
            "wait \"$factory_pid\" 2>/dev/null || true; factory_pid=''; "
            "kill -INT \"$sniff_pid\" 2>/dev/null || true; "
            "wait \"$sniff_pid\" 2>/dev/null || true; sniff_pid=''; "
            "echo MARKER_FACTORY_LOG_BEGIN; cat marker_factory.log; "
            "echo MARKER_FACTORY_LOG_END; "
            "echo MARKER_SNIFF_LOG_BEGIN; cat marker_sniff.log; "
            "echo MARKER_SNIFF_LOG_END; "
            "exit 0"
        )
        code, output = run_command(
            client,
            "sudo -S -p '' sh -c " + shlex.quote(script),
            timeout=command_timeout,
            stdin_text=str(profile["sudo_password"]) + "\n",
        )
        print(output, flush=True)
        if code != 0:
            raise RuntimeError(f"marker-isolated run failed with exit={code}")
        required = (
            "MARKER_ISOLATED_START_MARKER",
            "MARKER_ISOLATED_EXCLUSIVE",
            "ISOLATED_MOTION_BEGIN",
        )
        if not all(marker in output for marker in required):
            raise RuntimeError("marker-isolated ownership sequence was incomplete")
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
