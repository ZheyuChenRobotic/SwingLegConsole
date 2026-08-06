from __future__ import annotations

"""Read feedback or stream the PC wheel controller without robot-side files."""

import argparse
import ctypes
import re
import shlex
import sys
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from tools.remote_cd1_motion_probe import run_command


SOURCE = ROOT / "payload" / "cd1_four_wheel_memory_controller.py"
MUTEX_NAME = "Global\\Codex_CD1_Official_SDK_Motion"
WAIT_OBJECT_0 = 0
LIVE_MOVE_ENABLED = False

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


def acquire_motion_mutex() -> int:
    handle = KERNEL32.CreateMutexW(None, False, MUTEX_NAME)
    if not handle:
        raise OSError("failed to create the PC motion mutex")
    result = KERNEL32.WaitForSingleObject(handle, 0)
    if result != WAIT_OBJECT_0:
        KERNEL32.CloseHandle(handle)
        raise RuntimeError("another PC joint-control task owns the motion mutex")
    return int(handle)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--stage", choices=("dry-run", "move"), default="dry-run"
    )
    parser.add_argument("--speed", type=float, default=0.10)
    parser.add_argument("--duration", type=float, default=4.0)
    args = parser.parse_args()
    if args.stage == "move" and not LIVE_MOVE_ENABLED:
        print(
            "MEMORY_WHEEL_MOVE_REFUSED "
            "reason=official_sdk_takeover_not_revalidated",
            flush=True,
        )
        return 2
    if not 0.05 <= args.speed <= 0.50:
        parser.error("--speed must be within 0.05..0.50 rad/s")
    if not 2.0 <= args.duration <= 10.0:
        parser.error("--duration must be within 2..10 seconds")

    source = SOURCE.read_text(encoding="utf-8")
    compile(source, str(SOURCE), "exec")
    settings = load_cd1_connection_defaults()
    mutex = acquire_motion_mutex()
    client = paramiko.SSHClient()
    identity_client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    identity_client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(
            str(settings["host"]),
            username=str(settings["username"]),
            password=str(settings["ssh_password"]),
            timeout=8,
            auth_timeout=8,
            banner_timeout=8,
            allow_agent=False,
            look_for_keys=False,
        )
        identity_client.connect(
            str(settings["identity_host"]),
            username=str(settings["username"]),
            password=str(settings["ssh_password"]),
            timeout=8,
            auth_timeout=8,
            banner_timeout=8,
            allow_agent=False,
            look_for_keys=False,
        )
        print(
            f"MEMORY_WHEEL_CONNECTED sdk={settings['host']} "
            f"identity={settings['identity_host']}",
            flush=True,
        )
        identity_preflight = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "echo MOTION_MASTER=$(systemctl is-active "
            "motion_master.service); "
            "echo ROBOT_SERVER=$(systemctl is-active "
            "robot_server.service); "
            "echo ETH1=$(ip -brief link show eth1 | tr -s ' '); "
            "echo IDENTITY_LOAD=$(cut -d' ' -f1 /proc/loadavg) "
            "CORES=$(nproc); "
            "echo IDENTITY_CONTROL_PROCESSES; "
            "pgrep -a -x swing_leg_run 2>/dev/null || true; "
            "echo IDENTITY_COMPILERS; "
            "pgrep -a -f '[g][+][+]|[c]c1plus' 2>/dev/null || true"
        )
        sdk_preflight = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "echo SDK_LOAD=$(cut -d' ' -f1 /proc/loadavg) CORES=$(nproc); "
            "echo SDK_CONTROL_PROCESSES; "
            "pgrep -a -f '[c]d1_joint_motion_test|"
            "[c]d1_four_wheel_memory_controller' 2>/dev/null || true; "
            "echo SDK_COMPILERS; "
            "pgrep -a -f '[g][+][+]|[c]c1plus' 2>/dev/null || true; "
            "echo TOPIC_INFO; timeout 6 ros2 topic info /JOINTS_CMD"
        )
        identity_code, identity_output = run_command(
            identity_client,
            "bash -lc " + shlex.quote(identity_preflight),
            timeout=15,
        )
        sdk_code, sdk_output = run_command(
            client,
            "bash -lc " + shlex.quote(sdk_preflight),
            timeout=15,
        )
        output = identity_output + "\n" + sdk_output
        print(output, flush=True)
        publisher = re.search(r"Publisher count:\s*(\d+)", output)
        load_matches = re.findall(
            r"(?:IDENTITY|SDK)_LOAD=([0-9.]+) CORES=(\d+)",
            output,
        )
        load_safe = (
            len(load_matches) == 2
            and all(float(load) <= int(cores) for load, cores in load_matches)
        )
        services_safe = (
            "MOTION_MASTER=active" in output
            and "ROBOT_SERVER=active" in output
            and "LOWER_UP" in output
        )
        occupied = bool(
            re.search(
                r"(?m)^\d+ .*(?:swing_leg_run|"
                r"cd1_joint_motion_test|"
                r"cd1_four_wheel_memory_controller|g\+\+|cc1plus)",
                output,
            )
        )
        publisher_safe = (
            publisher is not None and int(publisher.group(1)) == 1
        )
        if (
            identity_code != 0
            or sdk_code != 0
            or not services_safe
            or not load_safe
            or occupied
            or not publisher_safe
        ):
            print(
                "MEMORY_WHEEL_PREFLIGHT_FAILED "
                f"identity_exit={identity_code} sdk_exit={sdk_code}",
                flush=True,
            )
            return 2

        controller_args = (
            f"--speed {args.speed:.3f} "
            f"--duration {args.duration:.3f} "
            "--rate 50 --max-lead 0.003 --overspeed 0.30 "
            "--feedback-timeout 0.30 "
            "--kp-leg1 20 --kp-leg2 20 --kp-leg3 5 --kp-leg4 5 --kd 2 "
            "--hold-kp 400 --hold-kd 20 "
            "--wheel-hold-kp 8 --wheel-hold-kd 0.8 "
            "--body-deviation 0.03"
        )
        if args.stage == "dry-run":
            remote = (
                "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
                "echo STREAMED_WHEEL_READ_ONLY_BEGIN "
                "command_topics_published=0 sdk_calls=0; "
                "exec timeout --signal=INT --kill-after=2s 12s "
                f"python3 -u - --read-only {controller_args}"
            )
        else:
            remote = (
                "echo SDK_PC_MUTEX_ACQUIRED; "
                "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
                "existing=$(pgrep -f "
                "'[c]d1_joint_motion_test|"
                "[c]d1_four_wheel_memory_controller' "
                "2>/dev/null || true); "
                "test -z \"$existing\" || "
                "{ echo SDK_PROCESS_CONFLICT pids=$existing; exit 32; }; "
                "graph=$(timeout 6 ros2 topic info /JOINTS_CMD 2>&1); "
                "publishers=$(printf '%s\\n' \"$graph\" | "
                "awk '/Publisher count:/{print $3; exit}'); "
                "test \"$publishers\" = 1 || "
                "{ echo SDK_PUBLISHER_CONFLICT count=$publishers; "
                "exit 33; }; "
                "echo STREAMED_WHEEL_MOVE_BEGIN source=stdin "
                "robot_files_changed=0; "
                "exec timeout --signal=INT --kill-after=3s 20s "
                f"python3 -u - {controller_args}"
            )
        result, streamed_output = run_command(
            client,
            "bash -lc " + shlex.quote(remote),
            timeout=25,
            stdin_text=source,
        )
        print(streamed_output, flush=True)
        print(f"MEMORY_WHEEL_EXIT={result}", flush=True)
        if args.stage == "dry-run":
            return (
                0
                if result == 0
                and "READ_ONLY_OK" in streamed_output
                and streamed_output.count("WHEEL_MAPPING") == 4
                else 2
            )
        return result
    finally:
        client.close()
        identity_client.close()
        KERNEL32.ReleaseMutex(mutex)
        KERNEL32.CloseHandle(mutex)


if __name__ == "__main__":
    raise SystemExit(main())
