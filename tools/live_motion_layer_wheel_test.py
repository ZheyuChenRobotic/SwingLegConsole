from __future__ import annotations

"""Stream the high-level vendor motion controller without robot-side files."""

import argparse
import ctypes
import re
import shlex
import sys
import time
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from tools.remote_cd1_motion_probe import run_command


SOURCE = ROOT / "payload" / "cd1_motion_layer_wheel_controller.py"
MUTEX_NAME = "Global\\Codex_CD1_Official_SDK_Motion"
WAIT_OBJECT_0 = 0
LIVE_MOVE_ENABLED = False
LIVE_TOPIC_PROBE_ENABLED = False
LIVE_ZERO_HOLD_ENABLED = False
LIVE_CART_PROBE_ENABLED = False
LIVE_CARGO_ENTRY_PROBE_ENABLED = False
LIVE_CARGO_PROBE_ENABLED = False
RUNTIME_LOCK = "/run/lock/cd1-motion.lock"

KERNEL32 = ctypes.WinDLL("kernel32", use_last_error=True)
KERNEL32.CreateMutexW.argtypes = [
    ctypes.c_void_p,
    ctypes.c_int,
    ctypes.c_wchar_p,
]
KERNEL32.CreateMutexW.restype = ctypes.c_void_p
KERNEL32.WaitForSingleObject.argtypes = [
    ctypes.c_void_p,
    ctypes.c_uint32,
]
KERNEL32.WaitForSingleObject.restype = ctypes.c_uint32
KERNEL32.ReleaseMutex.argtypes = [ctypes.c_void_p]
KERNEL32.ReleaseMutex.restype = ctypes.c_int
KERNEL32.CloseHandle.argtypes = [ctypes.c_void_p]
KERNEL32.CloseHandle.restype = ctypes.c_int


def acquire_mutex() -> int:
    handle = KERNEL32.CreateMutexW(None, False, MUTEX_NAME)
    if not handle:
        raise OSError("failed to create PC motion mutex")
    result = KERNEL32.WaitForSingleObject(handle, 0)
    if result != WAIT_OBJECT_0:
        KERNEL32.CloseHandle(handle)
        raise RuntimeError("another PC motion task owns the mutex")
    return int(handle)


def connect(settings: dict[str, object], host_key: str) -> paramiko.SSHClient:
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        str(settings[host_key]),
        username=str(settings["username"]),
        password=str(settings["ssh_password"]),
        timeout=8,
        auth_timeout=8,
        banner_timeout=8,
        allow_agent=False,
        look_for_keys=False,
    )
    return client


def acquire_runtime_flock(client: paramiko.SSHClient) -> paramiko.Channel:
    transport = client.get_transport()
    if transport is None:
        raise RuntimeError("identity SSH transport unavailable")
    channel = transport.open_session()
    lock_command = (
        f"exec 9>{RUNTIME_LOCK}; "
        "if ! flock -n 9; then "
        "echo MOTION_LOCK_REFUSED owner=another_test; exit 22; fi; "
        "echo MOTION_LOCK_ACQUIRED; "
        "read release_token"
    )
    channel.exec_command("sh -lc " + shlex.quote(lock_command))
    deadline = time.monotonic() + 5.0
    output = b""
    while time.monotonic() < deadline:
        if channel.recv_ready():
            output += channel.recv(4096)
            if b"MOTION_LOCK_ACQUIRED" in output:
                print("MOTION_LOCK_ACQUIRED host=103", flush=True)
                return channel
        if channel.exit_status_ready():
            break
        time.sleep(0.02)
    channel.close()
    raise RuntimeError(
        "103 runtime motion flock unavailable "
        + output.decode("utf-8", errors="replace").strip()
    )


def release_runtime_flock(channel: paramiko.Channel | None) -> None:
    if channel is None:
        return
    try:
        channel.sendall(b"release\n")
        channel.shutdown_write()
        deadline = time.monotonic() + 2.0
        while (
            not channel.exit_status_ready()
            and time.monotonic() < deadline
        ):
            time.sleep(0.02)
        print("MOTION_LOCK_RELEASED host=103", flush=True)
    finally:
        channel.close()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--stage",
        choices=(
            "read-only",
            "zero-hold",
            "topic-probe",
            "cart-probe",
            "cargo-entry-probe",
            "cargo-probe",
            "move",
        ),
        default="read-only",
    )
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--wheel-speed", type=float, default=0.10)
    args = parser.parse_args()
    if args.stage == "zero-hold" and not LIVE_ZERO_HOLD_ENABLED:
        print(
            "MOTION_LAYER_ZERO_HOLD_REFUSED "
            "reason=official_global_sdk_unsafe_on_s10_pro029",
            flush=True,
        )
        return 2
    if args.stage == "move" and not LIVE_MOVE_ENABLED:
        print(
            "MOTION_LAYER_MOVE_REFUSED "
            "reason=no_verified_motion_route",
            flush=True,
        )
        return 2
    if args.stage == "topic-probe" and not LIVE_TOPIC_PROBE_ENABLED:
        print(
            "MOTION_LAYER_TOPIC_PROBE_REFUSED "
            "reason=shared_motion_lock_not_released",
            flush=True,
        )
        return 2
    if args.stage == "cart-probe" and not LIVE_CART_PROBE_ENABLED:
        print(
            "MOTION_LAYER_CART_PROBE_REFUSED "
            "reason=state16_proven_not_a_controller_on_s10_pro029",
            flush=True,
        )
        return 2
    if (
        args.stage == "cargo-entry-probe"
        and not LIVE_CARGO_ENTRY_PROBE_ENABLED
    ):
        print(
            "MOTION_LAYER_CARGO_ENTRY_PROBE_REFUSED "
            "reason=requires_per_round_shared_motion_authorization",
            flush=True,
        )
        return 2
    if args.stage == "cargo-probe" and not LIVE_CARGO_PROBE_ENABLED:
        print(
            "MOTION_LAYER_CARGO_PROBE_REFUSED "
            "reason=cargo_zero_entry_exit_not_yet_live_validated",
            flush=True,
        )
        return 2
    source = SOURCE.read_text(encoding="utf-8")
    compile(source, str(SOURCE), "exec")
    settings = load_cd1_connection_defaults()
    mutex = acquire_mutex()
    sdk_client = connect(settings, "host")
    identity_client = connect(settings, "identity_host")
    runtime_lock_channel: paramiko.Channel | None = None
    try:
        runtime_lock_channel = acquire_runtime_flock(identity_client)
        identity_check = (
            "echo MOTION_MASTER=$(systemctl is-active "
            "motion_master.service); "
            "echo ROBOT_SERVER=$(systemctl is-active "
            "robot_server.service); "
            "echo ETH1=$(ip -brief link show eth1 | tr -s ' '); "
            "load1=$(cut -d' ' -f1 /proc/loadavg); "
            "cores=$(nproc); "
            "cpu_idle=$(vmstat 1 2 | tail -1 | awk '{print $15}'); "
            "available=$(awk '/MemAvailable:/{print int($2/1024)}' "
            "/proc/meminfo); "
            "echo IDENTITY_RESOURCE load1=$load1 cores=$cores "
            "cpu_idle=$cpu_idle available_mb=$available; "
            "echo POSSIBLE_SENDERS; "
            "pgrep -a -x swing_leg_run 2>/dev/null || true; "
            "pgrep -a -f '[A]utoSetHome2|[r]os2 topic pub|"
            "[c]d1_.*controller|[p]ython3 -u -' 2>/dev/null || true"
        )
        sdk_check = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "load1=$(cut -d' ' -f1 /proc/loadavg); "
            "cores=$(nproc); "
            "cpu_idle=$(vmstat 1 2 | tail -1 | awk '{print $15}'); "
            "available=$(awk '/MemAvailable:/{print int($2/1024)}' "
            "/proc/meminfo); "
            "echo SDK_RESOURCE load1=$load1 cores=$cores "
            "cpu_idle=$cpu_idle available_mb=$available; "
            "echo SDK_POSSIBLE_SENDERS; "
            "pgrep -a -f '[r]os2 topic pub|[c]d1_.*controller|"
            "[p]ython3 -u -' 2>/dev/null || true; "
            "echo JOINT_GRAPH; timeout 5 ros2 topic info /JOINTS_CMD; "
            "echo MOTION_STATE_GRAPH; "
            "timeout 5 ros2 topic info /MOTION_STATE || true; "
            "echo STEER_GRAPH; timeout 5 ros2 topic info /STEER || true; "
            "echo GAIT_GRAPH; timeout 5 ros2 topic info /GAIT"
        )
        identity_code, identity_output = run_command(
            identity_client,
            identity_check,
            timeout=15,
        )
        sdk_code, sdk_output = run_command(
            sdk_client,
            "bash -lc " + shlex.quote(sdk_check),
            timeout=20,
        )
        output = identity_output + "\n" + sdk_output
        print(output, flush=True)
        resources = re.findall(
            r"(?:IDENTITY|SDK)_RESOURCE load1=([0-9.]+) "
            r"cores=(\d+) cpu_idle=(\d+) available_mb=(\d+)",
            output,
        )
        resources_safe = (
            len(resources) == 2
            and all(
                float(load) <= 2 * int(cores)
                and int(idle) >= 25
                and int(available) >= 2048
                for load, cores, idle, available in resources
            )
        )
        occupied = bool(
            re.search(
                r"(?m)^\d+ .*(?:swing_leg_run|AutoSetHome2|"
                r"ros2 topic pub|cd1_.*controller|python3 -u -)",
                output,
            )
        )
        joint_publishers = re.search(
            r"JOINT_GRAPH.*?Publisher count:\s*(\d+)",
            output,
            re.S,
        )
        gait_publishers = re.search(
            r"GAIT_GRAPH.*?Publisher count:\s*(\d+)",
            output,
            re.S,
        )
        gait_graph_safe = (
            args.stage
            not in (
                "topic-probe",
                "cargo-entry-probe",
                "cargo-probe",
                "move",
            )
            or (
                gait_publishers is not None
                and int(gait_publishers.group(1)) == 1
            )
        )
        healthy = (
            identity_code == 0
            and sdk_code == 0
            and "MOTION_MASTER=active" in output
            and "ROBOT_SERVER=active" in output
            and "LOWER_UP" in output
            and resources_safe
            and not occupied
            and joint_publishers is not None
            and int(joint_publishers.group(1)) == 1
            and gait_graph_safe
        )
        if not healthy:
            print("MOTION_LAYER_PREFLIGHT_REFUSED", flush=True)
            return 3
        if args.stage == "topic-probe":
            max_x_velocity = 0.002
        elif args.stage in (
            "cart-probe",
            "cargo-entry-probe",
            "cargo-probe",
        ):
            max_x_velocity = 0.001
        else:
            max_x_velocity = 0.015
        controller_args = (
            f"--stage {args.stage} "
            f"--duration {args.duration:.3f} "
            f"--wheel-speed {args.wheel_speed:.3f} "
            f"--rate 20 --gait "
            f"{'0x5004' if args.stage in ('cargo-entry-probe', 'cargo-probe', 'move') else '0x1001'} "
            "--feedback-timeout 0.20 "
            "--initial-feedback-timeout 15 "
            "--read-only-window 10 "
            "--active-preflight-window 2 "
            "--motion-info-timeout 2.0 "
            "--required-initial-state 0 --cart-state 0x10 "
            "--cart-entry-timeout 1.50 --cart-settle-seconds 0.50 "
            "--cart-exit-timeout 1.50 "
            "--stand-state 1 --rl-state 17 --cargo-gait 0x5004 "
            "--cargo-exit-state 4 --cargo-entry-timeout 6.0 "
            "--cargo-settle-seconds 0.50 --cargo-exit-timeout 8.0 "
            "--body-deviation 0.010 --body-torque 8 "
            "--entry-body-deviation 1.80 --entry-body-overspeed 2.0 "
            "--wheel-torque 5 --entry-wheel-overspeed 0.10 "
            "--cart-entry-stop-speed 0.05 "
            "--wheel-overspeed 0.30 --speed-gain 0.05 "
            f"--max-x-velocity {max_x_velocity:.3f} "
            "--desync-min 0.02 --desync-max 0.08 "
            "--probe-minimum-travel 0.002 "
            "--move-minimum-travel 0.02 "
            "--validation-window 1.0 --target-tolerance 0.03 "
            "--sync-spread 0.03 --stability-mad 0.03 "
            "--stop-validation-seconds 0.60 --stop-speed 0.05"
        )
        command = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "echo MOTION_LAYER_STREAM_BEGIN source=stdin "
            "robot_files_changed=0; "
            "exec timeout --signal=INT --kill-after=3s 35s "
            f"python3 -u - {controller_args}"
        )
        code, streamed_output = run_command(
            sdk_client,
            "bash -lc " + shlex.quote(command),
            timeout=40,
            stdin_text=source,
        )
        print(streamed_output, flush=True)
        print(f"MOTION_LAYER_STREAM_EXIT={code}", flush=True)
        return code
    finally:
        release_runtime_flock(runtime_lock_channel)
        sdk_client.close()
        identity_client.close()
        KERNEL32.ReleaseMutex(mutex)
        KERNEL32.CloseHandle(mutex)


if __name__ == "__main__":
    raise SystemExit(main())
