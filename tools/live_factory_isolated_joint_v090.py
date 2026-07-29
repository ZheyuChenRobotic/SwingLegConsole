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
    joint23_kp: int,
    joint23_kd: int,
    limit_bounce: bool = False,
    limit_speed: float = 0.55,
    start_reverse: bool = False,
    j1_one_sided: bool = False,
    center_shift: float = 0.0,
    factory_trajectory: bool = False,
    companion_joint: int | None = None,
    trace_feedback: bool = False,
    legs_mask_override: int | None = None,
    joints_mask_override: int | None = None,
    factory_j23: bool = False,
    factory_j23_reverse: bool = False,
    wheel_alternate: bool = True,
) -> str:
    print(
        "ISOLATED_RUN_ENTER "
        f"leg={leg} joint={joint} seconds={seconds:.1f} "
        f"factory_j23={int(factory_j23)}",
        f"factory_j23_reverse={int(factory_j23_reverse)}",
        flush=True,
    )
    if factory_trajectory:
        initialization_allowance = 8
    elif factory_j23:
        # The original J2/J3 ramp can spend well over the five-second vendor
        # countdown establishing its coupled gains.  A 12-second test needs a
        # full 60-second setup budget; the old 18-second budget sent SIGINT
        # mid-motion (FACTORY_EXIT=130) and made runs look intermittent.
        initialization_allowance = 60
    elif limit_bounce:
        # A limit scan deliberately waits for the raw feedback stream before
        # arming.  On CD1 that stream can take roughly a minute to appear
        # after the vendor countdown; it must not consume the requested scan
        # window or the outer timeout will stop the test before either end is
        # reached.  Budget: 60 s feedback wait + 15 s arming + vendor
        # countdown / scheduling margin, then ``seconds`` of real scanning.
        initialization_allowance = 90
    elif joint == 4:
        initialization_allowance = 15
    else:
        initialization_allowance = 18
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
    script = (
        f"cd -- {shlex.quote(FACTORY_DIR)}; "
        "sed -i -E "
        + shlex.quote(
            f"s/^enable_legs_mask=.*/enable_legs_mask=0x{leg_mask:X}/"
        )
        + " "
        + shlex.quote(FACTORY_CONFIG)
        + "; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "ip -brief link show eth1 | grep -q LOWER_UP; "
        "sudo -n rm -f live_recv_trace live_recv_trace.*; "
        "sudo -n rm -f isolated_sniff.log; "
        f"sudo -n timeout --signal=INT --kill-after=3s {sniff_timeout}s "
        f"{shlex.quote(REMOTE_SNIFFER)} --sniff {sniff_timeout - 1} "
        ">isolated_sniff.log 2>&1 & sniff_pid=$!; "
        "sleep 0.5; set +e; "
        f"sudo -n timeout --signal=INT --kill-after=4s {command_timeout}s "
        f"{trace_prefix}"
        "env "
        f"LD_PRELOAD={shlex.quote(REMOTE_ISOLATOR)} "
        f"CD1_ISOLATE_LEG={leg} "
        f"CD1_LEGS_MASK={leg_mask} "
        f"CD1_ISOLATE_JOINT={joint} "
        f"CD1_JOINTS_MASK={joints_mask} "
        f"CD1_TEST_SECONDS={seconds:.3f} "
        f"CD1_WHEEL_SPEED={wheel_speed:.3f} "
        f"CD1_WHEEL_ALTERNATE={1 if wheel_alternate else 0} "
        f"CD1_POSITION_AMPLITUDE={position_amplitude:.3f} "
        f"CD1_POSITION_FREQUENCY={position_frequency:.3f} "
        f"CD1_BODY_KP={body_kp} "
        f"CD1_BODY_KD={body_kd} "
        f"CD1_J23_KP={joint23_kp} "
        f"CD1_J23_KD={joint23_kd} "
        f"CD1_LIMIT_BOUNCE={1 if limit_bounce else 0} "
        f"CD1_LIMIT_SPEED={limit_speed:.3f} "
        f"CD1_START_REVERSE={1 if start_reverse else 0} "
        f"CD1_J1_ONE_SIDED={1 if j1_one_sided else 0} "
        f"CD1_POSITION_CENTER_SHIFT={center_shift:.3f} "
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
        "echo FACTORY_EXIT=$factory_rc SNIFFER_EXIT=$sniff_rc; "
        "cat isolated_sniff.log; exit 0"
    )
    try:
        code, output = sudo_command(
            client, profile, script, timeout=command_timeout + 15
        )
        print(f"ISOLATED_RUN_EXIT={code}\n{output}", flush=True)
        if code != 0 or not any(
            marker in output
            for marker in ("ISOLATED_MOTION_BEGIN", "FACTORY_TRAJECTORY_BEGIN")
        ):
            raise RuntimeError("isolated vendor motion did not reach its ready state")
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
    parser.add_argument("--joint23-kp", type=int, default=400)
    parser.add_argument("--joint23-kd", type=int, default=40)
    parser.add_argument("--limit-bounce", action="store_true")
    parser.add_argument("--limit-speed", type=float, default=0.55)
    parser.add_argument("--start-reverse", action="store_true")
    parser.add_argument(
        "--j1-one-sided",
        action="store_true",
        help="move joint 1 from its current position toward the positive side and back",
    )
    parser.add_argument("--center-shift", type=float, default=0.0)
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
        "--trace-feedback",
        action="store_true",
        help="capture the vendor process recvfrom frames for displacement analysis",
    )
    args = parser.parse_args()
    if not 2.0 <= args.seconds <= 3600.0:
        parser.error("--seconds must be between 2 and 3600")
    if not 0.05 <= args.wheel_speed <= 3.0:
        parser.error("--wheel-speed must be between 0.05 and 3.0")
    if not 0.002 <= args.position_amplitude <= 2.00:
        parser.error("--position-amplitude must be between 0.002 and 2.00")
    if not 0.05 <= args.position_frequency <= 0.50:
        parser.error("--position-frequency must be between 0.05 and 0.50")
    if not 0 <= args.body_kp <= 1000:
        parser.error("--body-kp must be between 0 and 1000")
    if not 0 <= args.body_kd <= 100:
        parser.error("--body-kd must be between 0 and 100")
    if not 0 <= args.joint23_kp <= 1000:
        parser.error("--joint23-kp must be between 0 and 1000")
    if not 0 <= args.joint23_kd <= 100:
        parser.error("--joint23-kd must be between 0 and 100")
    if not 0.10 <= args.limit_speed <= 1.0:
        parser.error("--limit-speed must be between 0.10 and 1.0")
    if not -3.0 <= args.center_shift <= 3.0:
        parser.error("--center-shift must be between -3.0 and 3.0")
    if args.companion_joint == args.joint:
        parser.error("--companion-joint must differ from --joint")
    if args.legs_mask is not None and not 1 <= args.legs_mask <= 0xF:
        parser.error("--legs-mask must be between 0x1 and 0xF")
    if args.joints_mask is not None and not 1 <= args.joints_mask <= 0xF:
        parser.error("--joints-mask must be between 0x1 and 0xF")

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
            joint23_kp=args.joint23_kp,
            joint23_kd=args.joint23_kd,
            limit_bounce=args.limit_bounce,
            limit_speed=args.limit_speed,
            start_reverse=args.start_reverse,
            j1_one_sided=args.j1_one_sided,
            center_shift=args.center_shift,
            factory_trajectory=args.factory_trajectory,
            companion_joint=args.companion_joint,
            trace_feedback=args.trace_feedback,
            legs_mask_override=args.legs_mask,
            joints_mask_override=args.joints_mask,
            factory_j23=args.factory_j23,
            factory_j23_reverse=args.factory_j23_reverse,
            wheel_alternate=not args.no_wheel_alternate,
        )
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
