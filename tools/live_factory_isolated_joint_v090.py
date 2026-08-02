from __future__ import annotations

import argparse
import math
import shlex
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    FACTORY_BINARY,
    FACTORY_CONFIG,
    FACTORY_DIR,
    REMOTE_BASE,
    REMOTE_DIR,
    connect,
    restore_services,
    run_command,
    status,
    sudo_command,
)


LOCAL_FACTORY = ROOT.parent / "swing-leg-test-260603" / "swing_leg_run"
LOCAL_CONFIG = ROOT / "payload" / "cd1_direct_test_config.txt"
LOCAL_ISOLATOR = ROOT / "payload" / "cd1_factory_joint_isolator.cpp"
LOCAL_CONTINUOUS_LEG = ROOT / "payload" / "cd1_continuous_leg.sh"
REMOTE_ISOLATOR_SOURCE = FACTORY_DIR + "/cd1_factory_joint_isolator.cpp"
REMOTE_ISOLATOR = FACTORY_DIR + "/libcd1_factory_joint_isolator.so"
REMOTE_SNIFFER = REMOTE_DIR + "/cd1_direct_controller"
REMOTE_CONTINUOUS_LEG = FACTORY_DIR + "/cd1_continuous_leg.sh"
EXCLUSIVE_READY = "/tmp/cd1_factory_isolator.ready"
EXCLUSIVE_GO = "/tmp/cd1_factory_isolator.go"
EXCLUSIVE_PAUSED_PID = "/tmp/cd1_factory_motion_master.paused.pid"


def stage_and_build(client) -> None:
    code, output = run_command(
        client,
        "umask 077 && mkdir -p -- "
        + shlex.quote(FACTORY_DIR)
        + " "
        + shlex.quote(REMOTE_DIR),
        timeout=15,
    )
    if code != 0:
        raise RuntimeError(output or "remote directory creation failed")
    code, output = run_command(
        client,
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
        "test -z \"$(pgrep -f '[c]d1_direct_controller --sniff' "
        "2>/dev/null)\" && "
        "echo FACTORY_CONTROL_IDLE",
        timeout=15,
    )
    if code != 0 or "FACTORY_CONTROL_IDLE" not in output:
        raise RuntimeError("existing swing_leg_run is still active; refusing to overwrite it")

    for local, remote, mode in (
        (LOCAL_FACTORY, FACTORY_BINARY, 0o700),
        (LOCAL_CONFIG, FACTORY_CONFIG, 0o600),
        (LOCAL_ISOLATOR, REMOTE_ISOLATOR_SOURCE, 0o600),
        (LOCAL_CONTINUOUS_LEG, REMOTE_CONTINUOUS_LEG, 0o700),
        (ROOT / "payload" / "cd1_direct_controller.cpp", REMOTE_BASE, 0o600),
    ):
        last_error: OSError | None = None
        for attempt in range(1, 4):
            sftp = client.open_sftp()
            try:
                sftp.put(str(local), remote)
                sftp.chmod(remote, mode)
                last_error = None
                break
            except OSError as exc:
                last_error = exc
                print(
                    f"SFTP_RETRY file={local.name} attempt={attempt} error={exc}",
                    flush=True,
                )
            finally:
                sftp.close()
            time.sleep(0.8 * attempt)
        if last_error is not None:
            raise RuntimeError(f"upload failed after retry: {local.name}: {last_error}")

    script = (
        f"cd -- {shlex.quote(FACTORY_DIR)} && "
        "g++ -std=c++17 -O2 -Wall -Wextra -pedantic -shared -fPIC "
        "cd1_factory_joint_isolator.cpp -o libcd1_factory_joint_isolator.upload.so "
        "-ldl -pthread && chmod 700 libcd1_factory_joint_isolator.upload.so && "
        "mv -f libcd1_factory_joint_isolator.upload.so "
        "libcd1_factory_joint_isolator.so && "
        f"cd -- {shlex.quote(REMOTE_DIR)} && "
        "g++ -std=c++17 -O2 -Wall -Wextra -pedantic "
        "cd1_direct_controller.cpp -o cd1_direct_controller.upload -pthread && "
        "chmod 700 cd1_direct_controller.upload && "
        "mv -f cd1_direct_controller.upload cd1_direct_controller && "
        f"cd -- {shlex.quote(FACTORY_DIR)} && "
        "file libcd1_factory_joint_isolator.so swing_leg_run && "
        "env LD_PRELOAD=./libcd1_factory_joint_isolator.so /bin/true && "
        "sha256sum swing_leg_run"
    )
    code, output = run_command(client, script, timeout=60)
    print(f"ISOLATOR_BUILD_EXIT={code}\n{output}", flush=True)
    if (
        code != 0
        or "shared object" not in output
        or "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d"
        not in output
    ):
        raise RuntimeError("isolator build or factory validation failed")


def run_isolated(
    client,
    profile: dict[str, object],
    *,
    leg: int,
    joint: int,
    seconds: float,
    wheel_speed: float,
    position_amplitude: float,
    position_frequency: float,
    body_kp: int,
    body_kd: int,
    body_torque: float,
    joint23_kp: int,
    joint23_kd: int,
    limit_bounce: bool = False,
    limit_speed: float = 0.55,
    limit_arm_delay: float = 0.0,
    start_reverse: bool = False,
    j1_one_sided: bool = False,
    center_shift: float = 0.0,
    use_feedback_center: bool = False,
    factory_trajectory: bool = False,
    companion_joint: int | None = None,
    trace_feedback: bool = False,
    legs_mask_override: int | None = None,
    joints_mask_override: int | None = None,
    factory_j23: bool = False,
    factory_j23_reverse: bool = False,
    trajectory_blend_seconds: float = 2.0,
    factory_j23_range_scale: float = 1.0,
    torque_guard: bool = False,
    torque_guard_arm_seconds: float = 0.10,
    torque_guard_soft_nm: float = 10.0,
    torque_guard_hard_nm: float = 18.0,
    torque_guard_backoff_speed: float = 0.12,
    torque_guard_backoff_distance: float = 0.10,
    wheel_alternate: bool = True,
    exclusive_after_init: bool = False,
    hold_selected_leg_companions: bool = False,
    preserve_unselected_control_codes: bool = False,
    active_command_burst: int = 1,
    exclusive_stop_service: bool = False,
) -> str:
    print(
        "ISOLATED_RUN_ENTER "
        f"leg={leg} joint={joint} seconds={seconds:.1f} "
        f"factory_j23={int(factory_j23)}",
        f"factory_j23_reverse={int(factory_j23_reverse)}",
        flush=True,
    )
    # The shared feedback path must become ready within eight seconds.  Keep a
    # bounded vendor countdown and cleanup allowance instead of holding the
    # controller in a 60/90-second no-feedback retry/log loop.
    initialization_allowance = 25
    command_timeout = math.ceil(seconds) + initialization_allowance
    sniff_timeout = command_timeout + 2
    leg_mask = (
        1 << (leg - 1)
        if legs_mask_override is None
        else legs_mask_override
    )
    joints_mask = (
        (1 << (joint - 1))
        | (0 if companion_joint is None else 1 << (companion_joint - 1))
        if joints_mask_override is None
        else joints_mask_override
    )
    trace_prefix = (
        "strace -ff -xx -s 4096 -e trace=recvfrom -o live_recv_trace "
        if trace_feedback
        else ""
    )
    gate_setup = ""
    gate_env = ""
    gate_finish = ""
    if exclusive_after_init:
        gate_prefix = (
            f"sudo -n rm -f {shlex.quote(EXCLUSIVE_READY)} "
            f"{shlex.quote(EXCLUSIVE_GO)} {shlex.quote(EXCLUSIVE_PAUSED_PID)}; "
            "rm -f exclusive_gate.log; "
            "( deadline=$(( $(date +%s) + 15 )); "
            f"while test ! -e {shlex.quote(EXCLUSIVE_READY)} "
            "&& test $(date +%s) -lt $deadline; do sleep 0.02; done; "
            f"if test ! -e {shlex.quote(EXCLUSIVE_READY)}; then "
            "echo EXCLUSIVE_GATE_SUPERVISOR_FAILED stage=ready_timeout; exit 21; fi; "
            "echo EXCLUSIVE_GATE_SUPERVISOR_READY first_active_frame=blocked; "
        )
        if exclusive_stop_service:
            gate_setup = (
                gate_prefix
                + "systemctl stop motion_master.service; "
                "if test \"$(systemctl is-active motion_master.service 2>/dev/null)\" "
                "= active; then echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
                "stage=motion_master_stop; exit 24; fi; "
                "if test \"$(systemctl is-active robot_server.service 2>/dev/null)\" "
                "!= active; then echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
                "stage=robot_server_state; exit 23; fi; "
                f"touch {shlex.quote(EXCLUSIVE_GO)}; "
                "echo EXCLUSIVE_CONTROL_READY motion_master=inactive "
                "robot_server=active ) >exclusive_gate.log 2>&1 & gate_pid=$!; "
            )
        else:
            gate_setup = (
                gate_prefix
                + "motion_pid=$(pgrep -x motion_master | head -1); "
                "if test -z \"$motion_pid\"; then "
                "echo EXCLUSIVE_GATE_SUPERVISOR_FAILED stage=motion_master_pid; "
                "exit 22; fi; "
                f"printf '%s\\n' \"$motion_pid\" > {shlex.quote(EXCLUSIVE_PAUSED_PID)}; "
                "kill -STOP \"$motion_pid\"; "
                "motion_state=$(awk '/^State:/{print $2}' "
                "\"/proc/$motion_pid/status\" 2>/dev/null || true); "
                "if test \"$motion_state\" != T; then "
                "echo EXCLUSIVE_GATE_SUPERVISOR_FAILED stage=motion_master_pause "
                "state=$motion_state; exit 24; fi; "
                "if test \"$(systemctl is-active robot_server.service 2>/dev/null)\" "
                "!= active; then echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
                "stage=robot_server_state; exit 23; fi; "
                f"touch {shlex.quote(EXCLUSIVE_GO)}; "
                "echo EXCLUSIVE_CONTROL_READY motion_master=paused "
                "robot_server=active ) >exclusive_gate.log 2>&1 & gate_pid=$!; "
            )
        gate_env = (
            "CD1_REQUIRE_EXCLUSIVE_GATE=1 "
            "CD1_REPLAY_HANDSHAKE_AFTER_GATE=1 "
        )
        if exclusive_stop_service:
            gate_finish = (
                "gate_rc=0; wait \"$gate_pid\" || gate_rc=$?; "
                "systemctl start motion_master.service; "
                "echo EXCLUSIVE_CONTROL_RESTORED motion_master=started; "
                "cat exclusive_gate.log; "
                "echo EXCLUSIVE_GATE_SUPERVISOR_EXIT=$gate_rc; "
            )
        else:
            gate_finish = (
                "gate_rc=0; wait \"$gate_pid\" || gate_rc=$?; "
                f"if test -r {shlex.quote(EXCLUSIVE_PAUSED_PID)}; then "
                f"motion_pid=$(cat {shlex.quote(EXCLUSIVE_PAUSED_PID)}); "
                "kill -CONT \"$motion_pid\" 2>/dev/null || true; "
                "echo EXCLUSIVE_CONTROL_RESTORED motion_master=continued; fi; "
                "cat exclusive_gate.log; "
                "echo EXCLUSIVE_GATE_SUPERVISOR_EXIT=$gate_rc; "
            )
    script = (
        f"set -e; cd -- {shlex.quote(FACTORY_DIR)}; "
        "exec 9>/run/lock/cd1-motion.lock; "
        "if ! flock -n 9; then "
        "echo MOTION_LOCK_REFUSED owner=another_test; exit 22; fi; "
        "sed -i -E "
        + shlex.quote(
            f"s/^enable_legs_mask=.*/enable_legs_mask=0x{leg_mask:X}/"
        )
        + " "
        + shlex.quote(FACTORY_CONFIG)
        + "; "
        "sed -i -E "
        + shlex.quote(
            f"s/^swing_freq=.*/swing_freq={position_frequency:.3f}/"
        )
        + " "
        + shlex.quote(FACTORY_CONFIG)
        + "; "
        f"echo FACTORY_SPEED_PROFILE frequency={position_frequency:.3f} "
        f"trajectory_blend_seconds={trajectory_blend_seconds:.3f} "
        f"j23_range_scale={factory_j23_range_scale:.3f}; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "ip -brief link show eth1 | grep -q LOWER_UP; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        "test -z \"$(pgrep -f '[c]d1_direct_controller --sniff' "
        "2>/dev/null)\"; "
        "load1=$(cut -d' ' -f1 /proc/loadavg); cpus=$(nproc); "
        "if ! awk -v load=\"$load1\" -v cpus=\"$cpus\" "
        "'BEGIN { exit !(load <= cpus * 2.0) }'; then "
        "echo RESOURCE_GUARD_REFUSED load1=$load1 cpus=$cpus; exit 23; fi; "
        "sudo -n rm -f live_recv_trace live_recv_trace.*; "
        "sudo -n rm -f isolated_sniff.log "
        "/dev/shm/cd1_joint_feedback_v1; "
        f"sudo -n timeout --signal=INT --kill-after=3s {sniff_timeout}s "
        f"{shlex.quote(REMOTE_SNIFFER)} --sniff {sniff_timeout - 1} "
        ">isolated_sniff.log 2>&1 & sniff_pid=$!; "
        "sleep 0.5; "
        f"{gate_setup}"
        "set +e; "
        f"sudo -n timeout --signal=INT --kill-after=4s {command_timeout}s "
        f"{trace_prefix}"
        "env "
        f"{gate_env}"
        f"LD_PRELOAD={shlex.quote(REMOTE_ISOLATOR)} "
        "CD1_RAW_FEEDBACK_FALLBACK=0 "
        "CD1_FEEDBACK_READY_TIMEOUT=8 "
        f"CD1_ISOLATE_LEG={leg} "
        f"CD1_LEGS_MASK={leg_mask} "
        f"CD1_ISOLATE_JOINT={joint} "
        f"CD1_TARGET_JOINT={joint} "
        f"CD1_JOINTS_MASK={joints_mask} "
        f"CD1_HOLD_SELECTED_LEG_COMPANIONS="
        f"{1 if hold_selected_leg_companions else 0} "
        f"CD1_PRESERVE_UNSELECTED_CONTROL_CODES="
        f"{1 if preserve_unselected_control_codes else 0} "
        f"CD1_ACTIVE_COMMAND_BURST={active_command_burst} "
        f"CD1_TEST_SECONDS={seconds:.3f} "
        f"CD1_WHEEL_SPEED={wheel_speed:.3f} "
        f"CD1_WHEEL_ALTERNATE={1 if wheel_alternate else 0} "
        f"CD1_POSITION_AMPLITUDE={position_amplitude:.3f} "
        f"CD1_POSITION_FREQUENCY={position_frequency:.3f} "
        f"CD1_TRAJECTORY_BLEND_SECONDS={trajectory_blend_seconds:.3f} "
        f"CD1_FACTORY_J23_RANGE_SCALE={factory_j23_range_scale:.3f} "
        f"CD1_TORQUE_GUARD={1 if torque_guard else 0} "
        f"CD1_TORQUE_GUARD_ARM_SECONDS={torque_guard_arm_seconds:.3f} "
        f"CD1_TORQUE_GUARD_SOFT_NM={torque_guard_soft_nm:.3f} "
        f"CD1_TORQUE_GUARD_HARD_NM={torque_guard_hard_nm:.3f} "
        f"CD1_TORQUE_GUARD_BACKOFF_SPEED={torque_guard_backoff_speed:.3f} "
        f"CD1_TORQUE_GUARD_BACKOFF_DISTANCE={torque_guard_backoff_distance:.3f} "
        "CD1_TORQUE_GUARD_SOFT_SAMPLES=2 "
        f"CD1_BODY_KP={body_kp} "
        f"CD1_BODY_KD={body_kd} "
        f"CD1_BODY_TORQUE_FF={body_torque:.3f} "
        f"CD1_J23_KP={joint23_kp} "
        f"CD1_J23_KD={joint23_kd} "
        f"CD1_LIMIT_BOUNCE={1 if limit_bounce else 0} "
        f"CD1_LIMIT_SPEED={limit_speed:.3f} "
        f"CD1_LIMIT_ARM_DELAY={limit_arm_delay:.3f} "
        f"CD1_START_REVERSE={1 if start_reverse else 0} "
        f"CD1_J1_ONE_SIDED={1 if j1_one_sided else 0} "
        f"CD1_POSITION_CENTER_SHIFT={center_shift:.3f} "
        f"CD1_USE_FEEDBACK_CENTER={1 if use_feedback_center else 0} "
        f"CD1_USE_FACTORY_TRAJECTORY={1 if factory_trajectory else 0} "
        f"CD1_USE_FACTORY_J23={1 if factory_j23 else 0} "
        f"CD1_FACTORY_J23_REVERSE={1 if factory_j23_reverse else 0} "
        f"CD1_HOLD_COMPANION_JOINT={companion_joint or 0} "
        "CD1_J23_RETURN_ON_STALL=1 "
        "CD1_LIMIT_STALL_VELOCITY=0.06 "
        "CD1_LIMIT_SEAT_SECONDS=0.30 "
        "CD1_LIMIT_BACKOFF_SECONDS=0.80 "
        "CD1_LIMIT_APPROACH_SECONDS=12 "
        f"{shlex.quote(FACTORY_BINARY)}; "
        "factory_rc=$?; "
        "sudo -n chmod a+r live_recv_trace live_recv_trace.* "
        "2>/dev/null || true; "
        "sudo -n kill -INT \"$sniff_pid\" 2>/dev/null || true; "
        "wait \"$sniff_pid\"; sniff_rc=$?; "
        f"{gate_finish}"
        "echo FACTORY_EXIT=$factory_rc SNIFFER_EXIT=$sniff_rc; "
        "cat isolated_sniff.log; "
        "sudo -n rm -f /dev/shm/cd1_joint_feedback_v1; exit 0"
    )
    try:
        if exclusive_after_init:
            # The gate supervisor runs in the background. A plain `sudo -v`
            # ticket is process-scoped on this image, so its later `sudo -n`
            # cannot reuse the foreground ticket. Run the complete bounded
            # script inside one authenticated root shell instead.
            code, output = run_command(
                client,
                "sudo -S -p '' sh -c " + shlex.quote(script),
                timeout=command_timeout + 15,
                stdin_text=str(profile["sudo_password"]) + "\n",
            )
        else:
            code, output = sudo_command(
                client, profile, script, timeout=command_timeout + 15
            )
        print(f"ISOLATED_RUN_EXIT={code}\n{output}", flush=True)
        if code != 0 or not any(
            marker in output
            for marker in ("ISOLATED_MOTION_BEGIN", "FACTORY_TRAJECTORY_BEGIN")
        ):
            raise RuntimeError("isolated vendor motion did not reach its ready state")
        if exclusive_after_init and not all(
            marker in output
            for marker in ("EXCLUSIVE_GATE_OPEN", "EXCLUSIVE_CONTROL_READY")
        ):
            raise RuntimeError("exclusive control gate did not open safely")
        return output
    finally:
        cleanup = (
            "pids=$(pgrep -f "
            "'[s]wing-leg-factory-baseline/swing_leg_run|"
            "[c]d1_direct_controller --sniff' 2>/dev/null || true); "
            "for pid in $pids; do sudo -n kill -INT \"$pid\" 2>/dev/null || true; done; "
            "sleep 0.3; "
            "pids=$(pgrep -f "
            "'[s]wing-leg-factory-baseline/swing_leg_run|"
            "[c]d1_direct_controller --sniff' 2>/dev/null || true); "
            "for pid in $pids; do sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; "
            f"if test -r {shlex.quote(EXCLUSIVE_PAUSED_PID)}; then "
            f"motion_pid=$(cat {shlex.quote(EXCLUSIVE_PAUSED_PID)}); "
            "sudo -n kill -CONT \"$motion_pid\" 2>/dev/null || true; fi; "
            f"sudo -n rm -f {shlex.quote(EXCLUSIVE_READY)} "
            f"{shlex.quote(EXCLUSIVE_GO)} {shlex.quote(EXCLUSIVE_PAUSED_PID)}; "
            "echo ISOLATED_PROCESSES_CLEAN"
        )
        clean_code, clean_output = sudo_command(
            client, profile, cleanup, timeout=12
        )
        print(f"ISOLATED_CLEAN_EXIT={clean_code}\n{clean_output}", flush=True)
        restore_services(client, profile)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), default=1)
    parser.add_argument(
        "--legs-mask",
        type=lambda value: int(value, 0),
        help="override selected legs with a low-four-bit mask",
    )
    parser.add_argument("--joint", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument(
        "--joints-mask",
        type=lambda value: int(value, 0),
        help="override selected joints with a low-four-bit mask",
    )
    parser.add_argument(
        "--companion-joint",
        type=int,
        choices=(1, 2, 3, 4),
        help="also keep this joint's vendor slot for coupled-motion diagnosis",
    )
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--wheel-speed", type=float, default=1.0)
    parser.add_argument(
        "--no-wheel-alternate",
        action="store_true",
        help="keep wheel velocity in one direction instead of changing sign",
    )
    parser.add_argument("--position-amplitude", type=float, default=0.03)
    parser.add_argument("--position-frequency", type=float, default=0.10)
    parser.add_argument("--body-kp", type=int, default=400)
    parser.add_argument("--body-kd", type=int, default=20)
    parser.add_argument("--body-torque", type=float, default=0.0)
    parser.add_argument("--joint23-kp", type=int, default=400)
    parser.add_argument("--joint23-kd", type=int, default=40)
    parser.add_argument("--limit-bounce", action="store_true")
    parser.add_argument("--limit-speed", type=float, default=0.55)
    parser.add_argument("--limit-arm-delay", type=float, default=0.0)
    parser.add_argument("--start-reverse", action="store_true")
    parser.add_argument(
        "--j1-one-sided",
        action="store_true",
        help="move joint 1 from its current position toward the positive side and back",
    )
    parser.add_argument("--center-shift", type=float, default=0.0)
    parser.add_argument(
        "--use-feedback-center",
        action="store_true",
        help="center selected position joints on their fresh ECAN feedback position",
    )
    parser.add_argument(
        "--factory-trajectory",
        action="store_true",
        help="keep the selected vendor trajectory and gain ramp byte-for-byte",
    )
    parser.add_argument(
        "--factory-j23",
        action="store_true",
        help="keep the vendor J2/J3 trajectories while custom J1/J4 modes run",
    )
    parser.add_argument(
        "--factory-j23-reverse",
        action="store_true",
        help="mirror only the moving J2/J3 vendor slot; use with --factory-j23",
    )
    parser.add_argument(
        "--trajectory-blend-seconds",
        type=float,
        default=2.0,
        help="smoothly join the J2/J3 vendor target over this many seconds",
    )
    parser.add_argument(
        "--factory-j23-range-scale",
        type=float,
        default=1.0,
        help="scale paired J2/J3 travel around their vendor centers",
    )
    parser.add_argument(
        "--torque-guard",
        action="store_true",
        help="reverse and unload the selected body joints when torque indicates contact",
    )
    parser.add_argument("--torque-arm-seconds", type=float, default=0.10)
    parser.add_argument("--torque-soft-nm", type=float, default=10.0)
    parser.add_argument("--torque-hard-nm", type=float, default=18.0)
    parser.add_argument("--torque-backoff-speed", type=float, default=0.12)
    parser.add_argument("--torque-backoff-distance", type=float, default=0.10)
    parser.add_argument(
        "--trace-feedback",
        action="store_true",
        help="capture the vendor process recvfrom frames for displacement analysis",
    )
    parser.add_argument(
        "--exclusive-after-init",
        action="store_true",
        help="block the first active vendor frame, stop motion_master, then release it",
    )
    parser.add_argument(
        "--hold-selected-leg-companions",
        action="store_true",
        help="hold other selected slots on the target leg at their captured centers",
    )
    parser.add_argument(
        "--preserve-unselected-control-codes",
        action="store_true",
        help="keep zero-gain motor-control codes on unselected slots",
    )
    parser.add_argument(
        "--active-command-burst",
        type=int,
        default=1,
        help="repeat each isolated active frame 1..20 times",
    )
    args = parser.parse_args()
    if not 2.0 <= args.seconds <= 3600.0:
        parser.error("--seconds must be between 2 and 3600")
    if not 0.05 <= args.wheel_speed <= 3.0:
        parser.error("--wheel-speed must be between 0.05 and 3.0")
    if not 0.002 <= args.position_amplitude <= 2.00:
        parser.error("--position-amplitude must be between 0.002 and 2.00")
    if not 0.005 <= args.position_frequency <= 0.50:
        parser.error("--position-frequency must be between 0.005 and 0.50")
    if not 0 <= args.body_kp <= 1000:
        parser.error("--body-kp must be between 0 and 1000")
    if not 0 <= args.body_kd <= 100:
        parser.error("--body-kd must be between 0 and 100")
    if not 0.0 <= args.body_torque <= 30.0:
        parser.error("--body-torque must be between 0 and 30 Nm")
    if not 0 <= args.joint23_kp <= 1000:
        parser.error("--joint23-kp must be between 0 and 1000")
    if not 0 <= args.joint23_kd <= 100:
        parser.error("--joint23-kd must be between 0 and 100")
    if not 0.10 <= args.limit_speed <= 1.0:
        parser.error("--limit-speed must be between 0.10 and 1.0")
    if not 0.0 <= args.limit_arm_delay <= 30.0:
        parser.error("--limit-arm-delay must be between 0 and 30")
    if not -3.0 <= args.center_shift <= 3.0:
        parser.error("--center-shift must be between -3.0 and 3.0")
    if not 0.0 <= args.trajectory_blend_seconds <= 10.0:
        parser.error("--trajectory-blend-seconds must be between 0 and 10")
    if not 0.05 <= args.factory_j23_range_scale <= 1.0:
        parser.error("--factory-j23-range-scale must be between 0.05 and 1.0")
    if not 0.0 <= args.torque_arm_seconds <= 5.0:
        parser.error("--torque-arm-seconds must be between 0 and 5.0")
    if not 1.0 <= args.torque_soft_nm <= 100.0:
        parser.error("--torque-soft-nm must be between 1 and 100")
    if not args.torque_soft_nm <= args.torque_hard_nm <= 100.0:
        parser.error("--torque-hard-nm must be between soft threshold and 100")
    if not 0.02 <= args.torque_backoff_speed <= 0.50:
        parser.error("--torque-backoff-speed must be between 0.02 and 0.50")
    if not 0.02 <= args.torque_backoff_distance <= 0.30:
        parser.error("--torque-backoff-distance must be between 0.02 and 0.30")
    if args.companion_joint == args.joint:
        parser.error("--companion-joint must differ from --joint")
    if args.legs_mask is not None and not 1 <= args.legs_mask <= 0xF:
        parser.error("--legs-mask must be between 0x1 and 0xF")
    if args.joints_mask is not None and not 1 <= args.joints_mask <= 0xF:
        parser.error("--joints-mask must be between 0x1 and 0xF")
    if not 1 <= args.active_command_burst <= 20:
        parser.error("--active-command-burst must be between 1 and 20")

    client, profile = connect(True)
    print(f"ISOLATED_CONNECTED host={profile['selected_host']}", flush=True)
    try:
        status(client)
        stage_and_build(client)
        print(
            "ISOLATED_RUN_REQUEST "
            f"legs=0x{(args.legs_mask or (1 << (args.leg - 1))):X} "
            f"joints=0x{(args.joints_mask or (1 << (args.joint - 1))):X} "
            f"seconds={args.seconds:.1f} factory_j23={int(args.factory_j23)} "
            f"factory_trajectory={int(args.factory_trajectory)}",
            flush=True,
        )
        run_isolated(
            client,
            profile,
            leg=args.leg,
            joint=args.joint,
            seconds=args.seconds,
            wheel_speed=args.wheel_speed,
            position_amplitude=args.position_amplitude,
            position_frequency=args.position_frequency,
            body_kp=args.body_kp,
            body_kd=args.body_kd,
            body_torque=args.body_torque,
            joint23_kp=args.joint23_kp,
            joint23_kd=args.joint23_kd,
            limit_bounce=args.limit_bounce,
            limit_speed=args.limit_speed,
            limit_arm_delay=args.limit_arm_delay,
            start_reverse=args.start_reverse,
            j1_one_sided=args.j1_one_sided,
            center_shift=args.center_shift,
            use_feedback_center=args.use_feedback_center,
            factory_trajectory=args.factory_trajectory,
            companion_joint=args.companion_joint,
            trace_feedback=args.trace_feedback,
            legs_mask_override=args.legs_mask,
            joints_mask_override=args.joints_mask,
            factory_j23=args.factory_j23,
            factory_j23_reverse=args.factory_j23_reverse,
            trajectory_blend_seconds=args.trajectory_blend_seconds,
            factory_j23_range_scale=args.factory_j23_range_scale,
            torque_guard=args.torque_guard,
            torque_guard_arm_seconds=args.torque_arm_seconds,
            torque_guard_soft_nm=args.torque_soft_nm,
            torque_guard_hard_nm=args.torque_hard_nm,
            torque_guard_backoff_speed=args.torque_backoff_speed,
            torque_guard_backoff_distance=args.torque_backoff_distance,
            wheel_alternate=not args.no_wheel_alternate,
            exclusive_after_init=args.exclusive_after_init,
            hold_selected_leg_companions=args.hold_selected_leg_companions,
            preserve_unselected_control_codes=args.preserve_unselected_control_codes,
            active_command_burst=args.active_command_burst,
        )
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
