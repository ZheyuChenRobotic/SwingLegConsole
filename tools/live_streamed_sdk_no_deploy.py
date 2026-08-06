from __future__ import annotations

"""Stream the PC SDK controller over stdin; never create a robot-side file."""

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


SOURCE = ROOT / "payload" / "cd1_joint_motion_test.txt"
MUTEX_NAME = "Global\\Codex_CD1_Official_SDK_Motion"
WAIT_OBJECT_0 = 0
LIVE_MOVE_ENABLED = False

KERNEL32 = ctypes.WinDLL("kernel32", use_last_error=True)
KERNEL32.CreateMutexW.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_wchar_p]
KERNEL32.CreateMutexW.restype = ctypes.c_void_p
KERNEL32.WaitForSingleObject.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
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
    parser.add_argument("--stage", choices=("dry-run", "move"), default="dry-run")
    args = parser.parse_args()
    if args.stage == "move" and not LIVE_MOVE_ENABLED:
        print(
            "STREAMED_SDK_REFUSED "
            "reason=four_j4_moved_during_global_sdk_takeover",
            flush=True,
        )
        return 2
    source = SOURCE.read_text(encoding="utf-8")
    compile(source, str(SOURCE), "exec")
    settings = load_cd1_connection_defaults()
    mutex = acquire_motion_mutex()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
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
        motion_args = (
            "--legs 1 --joints 1 --duration 8 "
            "--amplitude 0.150 --wheel-amplitude 0.004 "
            "--frequency 0.10 --kp 400 --kd 20 "
            "--hold-kp 400 --hold-kd 20 --wheel-kp 8 --wheel-kd 0.8 "
            "--sdk-rate 200 --torque-limit 20 --wheel-torque-limit 5 "
            "--velocity-limit 1.0 --temperature-limit 75 "
            "--position-margin 0.05 --feedback-timeout 0.75"
        )
        if args.stage == "dry-run":
            motion_args += " --duration 2 --dry-run"
        command = (
            "echo SDK_PREFLIGHT_BEGIN; "
            "echo SDK_PC_MUTEX_ACQUIRED; "
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "existing=$(pgrep -f '[c]d1_joint_motion_test' "
            "2>/dev/null || true); "
            "test -z \"$existing\" || "
            "{ echo SDK_PROCESS_CONFLICT pids=$existing; exit 32; }; "
            "echo SDK_PROCESS_CLEAR; "
            "graph=$(timeout 6 ros2 topic info /JOINTS_CMD 2>&1); "
            "graph_rc=$?; "
            "printf '%s\\n' \"$graph\"; "
            "test \"$graph_rc\" -eq 0 || "
            "{ echo SDK_GRAPH_FAILED rc=$graph_rc; exit 34; }; "
            "publishers=$(printf '%s\\n' \"$graph\" | "
            "awk '/Publisher count:/{print $3; exit}'); "
            "test \"$publishers\" = 1 || "
            "{ echo SDK_PUBLISHER_CONFLICT count=$publishers; exit 33; }; "
            "echo STREAMED_SDK_BEGIN source=stdin robot_files_changed=0; "
            "exec timeout --signal=INT --kill-after=3s 25s "
            f"python3 -u - {motion_args}"
        )
        code, output = run_command(
            client,
            "bash -lc " + shlex.quote(command),
            timeout=35,
            stdin_text=source,
        )
        print(f"STREAMED_SDK_EXIT={code}")
        print(output)
        if args.stage == "dry-run":
            return 0 if code == 0 and "DRY_RUN_OK" in output else 2
        movement = re.search(
            r"MOVEMENT leg=1 joint=1 peak_to_peak=([0-9.]+)rad",
            output,
        )
        unselected = re.search(
            r"UNSELECTED_MOVEMENT_MAX .* peak_to_peak=([0-9.]+)rad",
            output,
        )
        if (
            code != 0
            or "MOTION_CONFIRMED_BY_FEEDBACK" not in output
            or movement is None
            or float(movement.group(1)) < 0.10
            or unselected is None
            or float(unselected.group(1)) > 0.02
        ):
            return 3
        print(
            "STREAMED_SDK_ACCEPTED target_min=0.10rad "
            "unselected_max=0.02rad",
            flush=True,
        )
        return 0
    finally:
        client.close()
        KERNEL32.ReleaseMutex(mutex)
        KERNEL32.CloseHandle(mutex)


if __name__ == "__main__":
    raise SystemExit(main())
