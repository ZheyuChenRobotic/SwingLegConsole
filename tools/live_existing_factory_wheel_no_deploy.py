from __future__ import annotations

"""Run only installed J4 slots without changing robot persistent files.

This is the S10 PRO-029 wheel entry.  It reuses the hash-pinned vendor binary
and preload isolator already present on the robot, selects J4 only, and keeps
all implementation on the PC.  Runtime lock/feedback markers are removed by
the existing no-deploy runner after every attempt.
"""

import argparse
import ctypes
import re
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_existing_factory_no_deploy import (
    BRIDGE_HANDOFF,
    BRIDGE_RELEASED,
    BRIDGE_SNIFFER_PID,
    EXCLUSIVE_GO,
    EXCLUSIVE_PAUSED_PID,
    EXCLUSIVE_READY,
    EXPECTED_HASHES,
    REMOTE_DIR,
    RUNTIME_FEEDBACK,
    RUNTIME_LOCK,
    build_motion_script,
    connect_identity_host,
    feedback_preflight,
    identity_preflight,
)
from tools.remote_cd1_motion_probe import run_command


MUTEX_NAME = "Global\\Codex_CD1_Official_SDK_Motion"
WAIT_OBJECT_0 = 0
WAIT_ABANDONED = 0x80
KERNEL32 = (
    ctypes.WinDLL("kernel32", use_last_error=True)
    if sys.platform == "win32"
    else None
)
if KERNEL32 is not None:
    KERNEL32.CreateMutexW.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.c_wchar_p,
    ]
    KERNEL32.CreateMutexW.restype = ctypes.c_void_p
    KERNEL32.WaitForSingleObject.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    KERNEL32.WaitForSingleObject.restype = ctypes.c_uint32
    KERNEL32.ReleaseMutex.argtypes = [ctypes.c_void_p]
    KERNEL32.ReleaseMutex.restype = ctypes.c_int
    KERNEL32.CloseHandle.argtypes = [ctypes.c_void_p]
    KERNEL32.CloseHandle.restype = ctypes.c_int

# Deliberately false in source control.  A written cross-page authorization
# temporarily enables exactly one invocation, then the flag is locked again.
LIVE_WHEEL_MOVE_ENABLED = False

SNIFF_PATTERN = re.compile(
    r"^SNIFF_RESULT leg=(\d+) joint=(\d+) .*?"
    r"range=([0-9.]+) torque_abs_max=([0-9.]+) "
    r"velocity_abs_max=([0-9.]+) .*?"
    r"velocity_signed_avg=([-+0-9.eE]+) "
    r"velocity_abs_avg=([0-9.eE+-]+)",
    re.MULTILINE,
)


def acquire_motion_mutex() -> int:
    if KERNEL32 is None:
        raise RuntimeError("the shared PC motion mutex requires Windows")
    handle = KERNEL32.CreateMutexW(None, False, MUTEX_NAME)
    if not handle:
        raise OSError("failed to create the PC motion mutex")
    result = KERNEL32.WaitForSingleObject(handle, 0)
    if result not in (WAIT_OBJECT_0, WAIT_ABANDONED):
        KERNEL32.CloseHandle(handle)
        raise RuntimeError("another PC motion task owns the motion mutex")
    return int(handle)


def release_motion_mutex(handle: int) -> None:
    if KERNEL32 is None:
        raise RuntimeError("the shared PC motion mutex requires Windows")
    KERNEL32.ReleaseMutex(handle)
    KERNEL32.CloseHandle(handle)


def expected_hash_command() -> str:
    checks = []
    for name, digest in EXPECTED_HASHES.items():
        path = shlex.quote(f"{REMOTE_DIR}/{name}")
        checks.append(
            f"test \"$(sha256sum {path} | awk '{{print $1}}')\" = "
            f"{shlex.quote(digest)}"
        )
    return " && ".join(checks)


def wheel_read_only_gate(client) -> str:
    capability_markers = (
        "CD1_WHEEL_POSITION_SERVO",
        "CD1_WHEEL_POSITION_OVERSPEED",
        "WHEEL_POSITION_GUARD_TRIP",
        "WHEEL_POSITION_SAMPLE",
    )
    capability_checks = " && ".join(
        "strings "
        + shlex.quote(f"{REMOTE_DIR}/libcd1_factory_joint_isolator.so")
        + " | grep -q "
        + shlex.quote(marker)
        for marker in capability_markers
    )
    script = (
        "set -e; "
        f"{expected_hash_command()}; "
        f"{capability_checks}; "
        f"test -f {shlex.quote(RUNTIME_LOCK)}; "
        f"test ! -L {shlex.quote(RUNTIME_LOCK)}; "
        f"test \"$(stat -c %u {shlex.quote(RUNTIME_LOCK)})\" = 1000; "
        f"exec 9< {shlex.quote(RUNTIME_LOCK)}; "
        "flock -n 9; "
        "sender_count=0; "
        "for proc in /proc/[0-9]*; do "
        "comm=$(cat \"$proc/comm\" 2>/dev/null || true); "
        "args=$(tr '\\0' ' ' < \"$proc/cmdline\" 2>/dev/null || true); "
        "case \"$comm\" in "
        "swing_leg_run|AutoSetHome2|cd1_*controller) "
        "echo \"POSSIBLE_SENDER pid=${proc##*/} comm=$comm args=$args\"; "
        "sender_count=$((sender_count+1));; "
        "ros2) case \" $args \" in *' topic pub '*) "
        "echo \"POSSIBLE_SENDER pid=${proc##*/} comm=$comm args=$args\"; "
        "sender_count=$((sender_count+1));; esac;; "
        "python3) case \" $args \" in *' -u - '*) "
        "echo \"POSSIBLE_SENDER pid=${proc##*/} comm=$comm args=$args\"; "
        "sender_count=$((sender_count+1));; esac;; "
        "esac; done; "
        "test \"$sender_count\" -eq 0; "
        f"test ! -e {shlex.quote(RUNTIME_FEEDBACK)}; "
        "echo WHEEL_NO_DEPLOY_GATE_OK "
        "persistent_hashes=4/4 capabilities=4/4 "
        "runtime_lock=available senders=none robot_files_changed=0"
    )
    code, output = run_command(client, script, timeout=20)
    if code != 0 or "WHEEL_NO_DEPLOY_GATE_OK" not in output:
        raise RuntimeError("J4-only no-deploy gate failed\n" + output)
    return output


def cleanup_gate(client) -> str:
    marker_checks = " ".join(
        "test ! -e " + shlex.quote(path) + ";"
        for path in (
            RUNTIME_FEEDBACK,
            EXCLUSIVE_READY,
            EXCLUSIVE_GO,
            EXCLUSIVE_PAUSED_PID,
            BRIDGE_HANDOFF,
            BRIDGE_RELEASED,
            BRIDGE_SNIFFER_PID,
        )
    )
    script = (
        "set -e; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        "test -z \"$(pgrep -f '[c]d1_feedback_sniffer --sniff' 2>/dev/null)\"; "
        f"{marker_checks} "
        f"test -f {shlex.quote(RUNTIME_LOCK)}; "
        f"exec 9< {shlex.quote(RUNTIME_LOCK)}; flock -n 9; "
        f"{expected_hash_command()}; "
        "echo WHEEL_NO_DEPLOY_CLEAN_OK services=active senders=none "
        "runtime=clean remote_flock=released persistent_hashes=4/4 "
        "robot_files_changed=0"
    )
    code, output = run_command(client, script, timeout=20)
    if code != 0 or "WHEEL_NO_DEPLOY_CLEAN_OK" not in output:
        raise RuntimeError("J4-only cleanup gate failed\n" + output)
    return output


def parse_sniff_results(output: str) -> dict[tuple[int, int], dict[str, float]]:
    return {
        (int(leg), int(joint)): {
            "range": float(travel),
            "torque": float(torque),
            "velocity_max": float(velocity_max),
            "velocity_signed_avg": float(velocity_signed_avg),
            "velocity_abs_avg": float(velocity_abs_avg),
        }
        for (
            leg,
            joint,
            travel,
            torque,
            velocity_max,
            velocity_signed_avg,
            velocity_abs_avg,
        ) in SNIFF_PATTERN.findall(output)
    }


def evaluate_single_wheel(
    output: str,
    *,
    leg: int,
    minimum_travel: float,
    body_limit: float,
    other_wheel_limit: float,
    torque_limit: float,
    overspeed_limit: float,
) -> tuple[bool, str]:
    results = parse_sniff_results(output)
    target = results.get((leg, 4))
    body_max = max(
        (value["range"] for key, value in results.items() if key[1] <= 3),
        default=float("inf"),
    )
    other_wheel_max = max(
        (
            value["range"]
            for key, value in results.items()
            if key[1] == 4 and key[0] != leg
        ),
        default=float("inf"),
    )
    reasons = []
    if len(results) != 16:
        reasons.append(f"feedback_axes={len(results)}/16")
    for marker in (
        f"ISOLATED_MOTION_BEGIN legs_mask={1 << (leg - 1)} joints_mask=8",
        "WHEEL_POSITION_PROFILE",
        "ISOLATOR_ARMED ",
        "feedback_mask=0xffff",
        "other_joints=passive",
        "WHEEL_POSITION_SAMPLE",
        "ISOLATED_MOTION_END",
        "NO_DEPLOY_RUNTIME_CLEAN",
    ):
        if marker not in output:
            reasons.append("missing=" + marker.strip())
    if "WHEEL_POSITION_GUARD_TRIP" in output:
        reasons.append("wheel_position_guard_trip")
    if target is None:
        reasons.append("target_feedback_missing")
    else:
        if target["range"] < minimum_travel:
            reasons.append(
                f"target_range={target['range']:.6f}<{minimum_travel:.6f}"
            )
        if target["torque"] > torque_limit:
            reasons.append(
                f"target_torque={target['torque']:.6f}>{torque_limit:.6f}"
            )
        if target["velocity_max"] > overspeed_limit:
            reasons.append(
                "target_velocity="
                f"{target['velocity_max']:.6f}>{overspeed_limit:.6f}"
            )
    if body_max > body_limit:
        reasons.append(f"body_range={body_max:.6f}>{body_limit:.6f}")
    if other_wheel_max > other_wheel_limit:
        reasons.append(
            f"other_wheel_range={other_wheel_max:.6f}>{other_wheel_limit:.6f}"
        )
    passed = not reasons
    target_text = (
        "missing"
        if target is None
        else (
            f"range={target['range']:.6f} torque={target['torque']:.6f} "
            f"vmax={target['velocity_max']:.6f} "
            f"vavg={target['velocity_signed_avg']:.6f}"
        )
    )
    summary = (
        f"target_leg={leg} target_{target_text} body_range_max={body_max:.6f} "
        f"other_wheel_range_max={other_wheel_max:.6f} "
        f"axes={len(results)}/16 reasons={';'.join(reasons) or 'none'}"
    )
    return passed, summary


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Use only the already-installed factory isolator for one J4; "
            "never upload, compile, edit, or replace robot files."
        )
    )
    parser.add_argument("--stage", choices=("preflight", "move"), default="preflight")
    parser.add_argument("--identity-host", default="10.21.41.1")
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), default=1)
    parser.add_argument("--seconds", type=float, default=4.0)
    parser.add_argument("--wheel-speed", type=float, default=0.05)
    parser.add_argument("--wheel-position-kp", type=int, default=10)
    parser.add_argument("--wheel-position-kd", type=int, default=1)
    parser.add_argument("--wheel-max-error", type=float, default=0.005)
    parser.add_argument("--wheel-overspeed", type=float, default=0.15)
    parser.add_argument("--feedback-timeout", type=float, default=0.20)
    parser.add_argument("--minimum-travel", type=float, default=0.020)
    return parser


def main() -> int:
    args = make_parser().parse_args()
    if not 4.0 <= args.seconds <= 8.0:
        raise SystemExit("--seconds must be between 4 and 8")
    if args.stage == "move" and not LIVE_WHEEL_MOVE_ENABLED:
        print(
            "WHEEL_NO_DEPLOY_MOVE_REFUSED "
            "reason=single_j4_live_authorization_not_enabled",
            flush=True,
        )
        return 2

    mutex: int | None = None
    client = None
    cleanup_ok = False
    try:
        if args.stage == "move":
            mutex = acquire_motion_mutex()
            print(f"PC_MOTION_MUTEX_ACQUIRED name={MUTEX_NAME}", flush=True)
        client, profile = connect_identity_host(args.identity_host)
        print(identity_preflight(client), flush=True)
        print(feedback_preflight(), flush=True)
        print(wheel_read_only_gate(client), flush=True)
        if args.stage == "preflight":
            print(
                "WHEEL_NO_DEPLOY_READY "
                f"leg={args.leg} joint=4 legs_mask=0x{1 << (args.leg - 1):x} "
                "joints_mask=0x8 position_servo=1 "
                f"target_speed={args.wheel_speed:.3f} "
                f"kp={args.wheel_position_kp} kd={args.wheel_position_kd} "
                f"max_error={args.wheel_max_error:.4f} "
                f"overspeed={args.wheel_overspeed:.3f} "
                "robot_files_changed=0 command_count=0",
                flush=True,
            )
            return 0

        args.allow_wheel = True
        args.target_joint = 4
        args.joints_mask = 0x8
        args.legs_mask = 1 << (args.leg - 1)
        args.profile = "smoke"
        args.feedback_mode = "raw"
        args.exclusive_mode = "shared"
        args.position_amplitude = 0.02
        args.position_frequency = 0.02
        args.trajectory_blend_seconds = 0.0
        args.active_command_burst = 1
        args.bypass_vendor_gain_gate = False
        args.hold_coupled_companion = False
        args.start_reverse = False
        args.torque_soft = 18.0
        args.torque_hard = 25.0
        args.wheel_position_kp_leg1 = args.wheel_position_kp
        args.wheel_position_kp_leg2 = args.wheel_position_kp
        args.wheel_position_kp_leg3 = args.wheel_position_kp
        args.wheel_position_kp_leg4 = args.wheel_position_kp
        args.wheel_position_max_error = args.wheel_max_error
        args.wheel_position_overspeed = args.wheel_overspeed
        args.wheel_position_feedback_timeout = args.feedback_timeout

        script = build_motion_script(args)
        code, output = run_command(
            client,
            "sudo -S -p '' sh -c " + shlex.quote(script),
            timeout=int(args.seconds) + 55,
            stdin_text=str(profile["sudo_password"]) + "\n",
        )
        print(f"WHEEL_NO_DEPLOY_MOTION_EXIT={code}", flush=True)
        print(output, flush=True)
        passed, summary = evaluate_single_wheel(
            output,
            leg=args.leg,
            minimum_travel=args.minimum_travel,
            body_limit=0.010,
            other_wheel_limit=0.010,
            torque_limit=5.0,
            overspeed_limit=args.wheel_overspeed,
        )
        print(
            f"WHEEL_NO_DEPLOY_SINGLE_RESULT passed={int(passed)} {summary}",
            flush=True,
        )
        return 0 if code in (0, 124, 130) and passed else 3
    finally:
        if client is not None:
            try:
                print(cleanup_gate(client), flush=True)
                print(feedback_preflight(), flush=True)
                cleanup_ok = True
            except Exception as exc:
                print(f"WHEEL_NO_DEPLOY_POSTCHECK_FAILED error={exc}", flush=True)
            client.close()
        if mutex is not None:
            release_motion_mutex(mutex)
            print(f"PC_MOTION_MUTEX_RELEASED name={MUTEX_NAME}", flush=True)
        print(
            "WHEEL_NO_DEPLOY_FINAL "
            f"cleanup_ok={int(cleanup_ok)} pc_mutex_released={int(mutex is not None)} "
            "robot_files_changed=0",
            flush=True,
        )


if __name__ == "__main__":
    raise SystemExit(main())
