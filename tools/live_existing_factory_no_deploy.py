from __future__ import annotations

"""Run the factory controller without changing persistent robot files.

The robot's program directory is treated as read-only.  This tool never uploads,
edits, renames, or deletes anything there.  The explicit temporary-isolator path
compiles the PC-owned source to an anonymous memfd and disappears when the
factory process exits. Motion uses the existing global lock and one /dev/shm
feedback snapshot; the snapshot is removed at exit.
"""

import argparse
import ctypes
import shlex
import sys
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from tools.memfd_preload import build_memfd_isolator_factory_stream
from tools.remote_cd1_motion_probe import connect, run_command


REMOTE_DIR = "/home/user/swing-leg-test"
REMOTE_FACTORY = REMOTE_DIR + "/swing_leg_run"
REMOTE_CONFIG = REMOTE_DIR + "/swing_leg_run.ini"
REMOTE_ISOLATOR = REMOTE_DIR + "/libcd1_factory_joint_isolator.so"
REMOTE_SNIFFER = REMOTE_DIR + "/cd1_feedback_sniffer"
RUNTIME_LOCK = "/run/lock/cd1-motion.lock"
RUNTIME_FEEDBACK = "/dev/shm/cd1_joint_feedback_v1"
EXCLUSIVE_READY = "/tmp/cd1_factory_isolator.ready"
EXCLUSIVE_GO = "/tmp/cd1_factory_isolator.go"
EXCLUSIVE_PAUSED_PID = "/tmp/cd1_factory_motion_master.paused.pid"
BRIDGE_HANDOFF = "/tmp/cd1_ros_feedback_bridge.handoff"
BRIDGE_RELEASED = "/tmp/cd1_ros_feedback_bridge.released"
BRIDGE_SNIFFER_PID = "/tmp/cd1_ros_feedback_sniffer.pid"
HOLD_REFERENCE = "/dev/shm/cd1_motion_master_command_v1"
COMMAND_SNAPSHOT_SOURCE = ROOT / "payload" / "cd1_raw_command_snapshot.py"

# Freeze the already-installed version inspected on 2026-07-31.  A mismatch
# means "stop and review on the PC", never "repair it on the robot".
EXPECTED_HASHES = {
    "swing_leg_run": "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d",
    "swing_leg_run.ini": "3f57d156813574c15f7792fc49a60ec88e139902d51111ccdc7bc838442fe3a6",
    "libcd1_factory_joint_isolator.so": "751098a3f370fbc74788ca705ad0b1d44727b3371a250fe258c4550c4c322bed",
    "cd1_feedback_sniffer": "149a99fa0ea1c7560aebc65ae821f6d7d99e1c9cbacb0d0b5bd6db12a12366b2",
}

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


def acquire_motion_mutex() -> int:
    """Acquire the same PC-wide mutex used by the wheel and bridge pages."""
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

# This is deliberately *not* a motion approval.  The 2026-07-29 S10-26
# factory bundle is present on the currently connected dog, but its isolator
# predates the feedback/torque capability markers required by
# ``EXPECTED_HASHES`` above.  We retain its exact fingerprint solely for a
# diagnostic execution with ``CD1_DRY_RUN=1``: the preload returns success to
# the vendor process while suppressing every outbound frame, including
# non-joint frames.  A dry run therefore proves process/gate/feedback wiring
# without authorising a physical command or weakening the normal move gate.
S10_26_DRY_RUN_ONLY_HASHES = {
    "swing_leg_run": "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d",
    "swing_leg_run.ini": "369432a67e02e13663b3ac20f66d1bc5deda5fcbb2709c8e2fb2655319166c86",
    "libcd1_factory_joint_isolator.so": (
        "8514f1bad818a10fe4c07b512a03f8577cccabe3d0d2ac66137814726a7e4b17"
    ),
    "cd1_feedback_sniffer": (
        "7aef46f8575b4892bd4cb2a4527e2478ca94f4a1e754143fc31f4a3e9060cb5b"
    ),
}

# The first exact-hash output-blocked diagnostic (2026-08-03) did suppress
# ECAN successfully, but merely starting this legacy vendor process caused a
# transient 103 Critical state and left the 106 10 Hz feedback at 0/16.
# Keep the implementation for forensic review only; do not allow a second
# live attempt until a new explicitly reviewed recovery/feedback design exists.
LIVE_LEGACY_DRY_RUN_ENABLED = False
LEGACY_DRY_RUN_REFUSAL_REASON = (
    "legacy_vendor_process_disrupted_106_feedback_despite_outbound_ecan_block"
)
# This command-line probe is a forensic/debug helper, not the product motion
# entry point.  The UI's route-owned ReferenceRuntime applies a fresh profile,
# fixture acknowledgement, temperature guard and operation contract.  Keep the
# standalone physical path disabled until a single reviewed experiment enables
# it in source together with its exact device fingerprint.
LIVE_FACTORY_MOVE_ENABLED = False
FACTORY_MOVE_REFUSAL_REASON = "direct_probe_requires_explicit_reviewed_live_enable"


def connect_identity_host(
    host: str | None,
) -> tuple[paramiko.SSHClient, dict[str, object]]:
    if not host:
        client, profile = connect()
        return client, profile
    settings = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        host,
        username=str(settings["username"]),
        password=str(settings["ssh_password"]),
        timeout=8,
        auth_timeout=8,
        banner_timeout=8,
        allow_agent=False,
        look_for_keys=False,
    )
    return client, dict(settings)


def identity_diagnostics(client: paramiko.SSHClient) -> str:
    """Explain a rejected read-only preflight without changing the robot."""
    script = (
        "printf 'DIAG_SERVICES\\n'; "
        "systemctl is-active motion_master.service robot_server.service || true; "
        "printf 'DIAG_LINK\\n'; ip -brief link show eth1 || true; "
        "printf 'DIAG_RUNTIME\\n'; "
        "pgrep -ax swing_leg_run 2>/dev/null || true; "
        "ps -eo pid,comm,args | "
        "grep -E '[c]d1_feedback_sniffer[[:space:]]+--sniff' || true; "
        f"if test -e {shlex.quote(RUNTIME_FEEDBACK)}; then "
        f"ls -l {shlex.quote(RUNTIME_FEEDBACK)}; "
        "else echo SHM_CLEAN; fi; "
        "printf 'DIAG_RESOURCES\\n'; "
        "cat /proc/loadavg; "
        "awk '/MemAvailable:/{print \"MemAvailable_kB=\" $2}' /proc/meminfo; "
        "printf 'DIAG_HASHES\\n'; "
        f"cd -- {shlex.quote(REMOTE_DIR)} 2>/dev/null && "
        "sha256sum swing_leg_run swing_leg_run.ini "
        "libcd1_factory_joint_isolator.so cd1_feedback_sniffer 2>/dev/null || true; "
        "printf 'DIAG_RECENT_ERRORS\\n'; "
        "journalctl -b -u motion_master.service -u robot_server.service "
        "--since '-5 min' --no-pager 2>/dev/null | "
        "grep -Eai '0x8006|0x8017|0x8007|joint.*not update|critical errors' "
        "|| true"
    )
    _code, output = run_command(client, script, timeout=20)
    return output


def identity_preflight(client: paramiko.SSHClient) -> str:
    expected_checks = " && ".join(
        "test \"$(sha256sum "
        + shlex.quote(REMOTE_DIR + "/" + name)
        + " | awk '{print $1}')\" = "
        + shlex.quote(digest)
        for name, digest in EXPECTED_HASHES.items()
    )
    script = (
        "set -e; "
        f"cd -- {shlex.quote(REMOTE_DIR)}; "
        f"test -x {shlex.quote(REMOTE_FACTORY)}; "
        f"test -r {shlex.quote(REMOTE_CONFIG)}; "
        f"test -r {shlex.quote(REMOTE_ISOLATOR)}; "
        f"test -x {shlex.quote(REMOTE_SNIFFER)}; "
        f"{expected_checks}; "
        f"if test -e {shlex.quote(RUNTIME_LOCK)}; then "
        f"test -f {shlex.quote(RUNTIME_LOCK)}; fi; "
        f"test ! -e {shlex.quote(RUNTIME_FEEDBACK)}; "
        "grep -Eq '^enable_legs_mask=0x1$' swing_leg_run.ini; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "ip -brief link show eth1 | grep -q LOWER_UP; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        "test -z \"$(pgrep -f '[c]d1_feedback_sniffer --sniff' 2>/dev/null)\"; "
        "load1=$(cut -d' ' -f1 /proc/loadavg); cpus=$(nproc); "
        # CD1 images carry many runnable real-time control threads, so load
        # average is not comparable across models.  Gate on sampled CPU
        # headroom instead; keep load in the diagnostic record.
        "cpu_idle=$(vmstat 1 2 | tail -1 | awk '{print $15}'); "
        "awk -v idle=\"$cpu_idle\" 'BEGIN { exit !(idle >= 25.0) }'; "
        "available=$(awk '/MemAvailable:/{print int($2/1024)}' /proc/meminfo); "
        "test \"$available\" -ge 2048; "
        "last_critical=$(journalctl -b -u motion_master.service "
        "-u robot_server.service --since '-5 min' --no-pager 2>/dev/null | "
        "grep -Ea 'Critical errors detected|All critical errors resolved' "
        "| tail -1 || true); "
        "case \"$last_critical\" in "
        "*'Critical errors detected'*) exit 27;; esac; "
        "strings libcd1_factory_joint_isolator.so | "
        "grep -q 'ISOLATOR_FEEDBACK_STREAM_ACTIVE'; "
        "strings libcd1_factory_joint_isolator.so | "
        "grep -q 'TORQUE_LIMIT_CONTACT'; "
        "strings libcd1_factory_joint_isolator.so | grep -q 'LIMIT_CONTACT'; "
        "strings libcd1_factory_joint_isolator.so | "
        "grep -q 'CD1_BYPASS_VENDOR_GAIN_GATE'; "
        "printf 'IDENTITY_PREFLIGHT_OK load1=%s cpus=%s cpu_idle=%s%% "
        "available_mb=%s\\n' "
        "\"$load1\" \"$cpus\" \"$cpu_idle\" \"$available\"; "
        "sha256sum swing_leg_run swing_leg_run.ini "
        "libcd1_factory_joint_isolator.so cd1_feedback_sniffer"
    )
    code, output = run_command(client, script, timeout=20)
    if code != 0 or "IDENTITY_PREFLIGHT_OK" not in output:
        raise RuntimeError(
            "robot read-only preflight failed; persistent files were not changed\n"
            + output
            + "\n"
            + identity_diagnostics(client)
        )
    return output


def dry_run_identity_preflight(client: paramiko.SSHClient) -> str:
    """Validate one exact legacy bundle for an output-suppressed run only.

    This must never be reused by the physical ``move`` stage.  It checks the
    same operating health and runtime cleanliness as the normal route, then
    requires the isolator's dry-run and selected-slot diagnostic markers.
    """
    expected_checks = " && ".join(
        "test \"$(sha256sum "
        + shlex.quote(REMOTE_DIR + "/" + name)
        + " | awk '{print $1}')\" = "
        + shlex.quote(digest)
        for name, digest in S10_26_DRY_RUN_ONLY_HASHES.items()
    )
    script = (
        "set -e; "
        f"cd -- {shlex.quote(REMOTE_DIR)}; "
        f"test -x {shlex.quote(REMOTE_FACTORY)}; "
        f"test -r {shlex.quote(REMOTE_CONFIG)}; "
        f"test -r {shlex.quote(REMOTE_ISOLATOR)}; "
        f"test -x {shlex.quote(REMOTE_SNIFFER)}; "
        f"{expected_checks}; "
        f"if test -e {shlex.quote(RUNTIME_LOCK)}; then "
        f"test -f {shlex.quote(RUNTIME_LOCK)} && "
        f"test ! -L {shlex.quote(RUNTIME_LOCK)} && "
        f"test \"$(stat -c %u {shlex.quote(RUNTIME_LOCK)})\" = 1000; fi; "
        f"test ! -e {shlex.quote(RUNTIME_FEEDBACK)}; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "ip -brief link show eth1 | grep -q LOWER_UP; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        "test -z \"$(pgrep -f '[c]d1_feedback_sniffer --sniff' 2>/dev/null)\"; "
        "cpu_idle=$(vmstat 1 2 | tail -1 | awk '{print $15}'); "
        "awk -v idle=\"$cpu_idle\" 'BEGIN { exit !(idle >= 25.0) }'; "
        "available=$(awk '/MemAvailable:/{print int($2/1024)}' /proc/meminfo); "
        "test \"$available\" -ge 2048; "
        "last_critical=$(journalctl -b -u motion_master.service "
        "-u robot_server.service --since '-5 min' --no-pager 2>/dev/null | "
        "grep -Ea 'Critical errors detected|All critical errors resolved' "
        "| tail -1 || true); "
        "case \"$last_critical\" in *'Critical errors detected'*) exit 27;; esac; "
        "strings libcd1_factory_joint_isolator.so | grep -q 'CD1_DRY_RUN'; "
        "strings libcd1_factory_joint_isolator.so | "
        "grep -q 'CD1_REQUIRE_EXCLUSIVE_GATE'; "
        "strings libcd1_factory_joint_isolator.so | grep -q 'ISOLATOR_ARMED'; "
        "strings libcd1_factory_joint_isolator.so | "
        "grep -q 'ISOLATOR_WAITING_FEEDBACK'; "
        "printf 'DRY_RUN_IDENTITY_PREFLIGHT_OK cpu_idle=%s%% available_mb=%s\\n' "
        "\"$cpu_idle\" \"$available\"; "
        "sha256sum swing_leg_run swing_leg_run.ini "
        "libcd1_factory_joint_isolator.so cd1_feedback_sniffer"
    )
    code, output = run_command(client, script, timeout=20)
    if code != 0 or "DRY_RUN_IDENTITY_PREFLIGHT_OK" not in output:
        raise RuntimeError(
            "dry-run-only identity preflight failed; persistent files were not changed\\n"
            + output
            + "\\n"
            + identity_diagnostics(client)
        )
    return output


def dry_run_postflight(client: paramiko.SSHClient) -> str:
    """Read-only proof that the output-suppressed runtime cleaned itself."""
    script = (
        "set -e; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        "test -z \"$(pgrep -f '[c]d1_feedback_sniffer --sniff' 2>/dev/null)\"; "
        f"test ! -e {shlex.quote(RUNTIME_FEEDBACK)}; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "ip -brief link show eth1 | grep -q LOWER_UP; "
        "echo DRY_RUN_POSTFLIGHT_OK runtime=clean services=active"
    )
    code, output = run_command(client, script, timeout=12)
    if code != 0 or "DRY_RUN_POSTFLIGHT_OK" not in output:
        raise RuntimeError("dry-run postflight failed\n" + output)
    return output


def feedback_preflight() -> str:
    settings = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        settings["host"],
        username=settings["username"],
        password=settings["ssh_password"],
        timeout=8,
        auth_timeout=8,
        banner_timeout=8,
    )
    try:
        ros = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "sample=$(timeout 6 ros2 topic echo /JOINTS_DATA_10HZ --once "
            "2>/dev/null); "
            "count=$(printf '%s\\n' \"$sample\" | grep -c 'status_word: 1'); "
            "joints=$(printf '%s\\n' \"$sample\" | grep -c '^  - name:'); "
            "test \"$count\" -eq 16; test \"$joints\" -eq 16; "
            "printf 'FEEDBACK_PREFLIGHT_OK status=%s joints=%s\\n' "
            "\"$count\" \"$joints\"; "
            "printf '%s\\n' \"$sample\" | "
            "awk '/^  - name:/{joint++; if(joint>1) exit} "
            "joint==1 && /status_word:|position:|torque:|velocity:|"
            "motion_temp:|driver_temp:/{print}'"
        )
        code, output = run_command(
            client,
            "bash -lc " + shlex.quote(ros),
            timeout=15,
        )
        if code != 0 or "FEEDBACK_PREFLIGHT_OK status=16 joints=16" not in output:
            raise RuntimeError("16-joint feedback is not ready\n" + output)
        return output
    finally:
        client.close()


def raw_feedback_preflight(
    client: paramiko.SSHClient,
    profile: dict[str, object],
) -> str:
    """Use the installed passive ECAN reader when the companion ROS path is absent."""
    script = (
        "set -u; "
        f"if test ! -e {shlex.quote(RUNTIME_LOCK)}; then "
        f"install -m 0664 -o user -g user /dev/null "
        f"{shlex.quote(RUNTIME_LOCK)}; fi; "
        f"test -f {shlex.quote(RUNTIME_LOCK)} "
        f"&& test ! -L {shlex.quote(RUNTIME_LOCK)} "
        f"&& test \"$(stat -c %u {shlex.quote(RUNTIME_LOCK)})\" = 1000 || "
        "{ echo RAW_FEEDBACK_LOCK_INVALID; exit 30; }; "
        f"exec 9< {shlex.quote(RUNTIME_LOCK)}; "
        "flock -n 9 || { echo RAW_FEEDBACK_LOCK_REFUSED; exit 31; }; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" || exit 32; "
        f"test ! -e {shlex.quote(RUNTIME_FEEDBACK)} || exit 33; "
        "cleanup() { "
        f"rm -f {shlex.quote(RUNTIME_FEEDBACK)}; "
        "echo RAW_FEEDBACK_RUNTIME_CLEAN; }; "
        "trap cleanup EXIT INT TERM; "
        "set +e; "
        f"sample=$({shlex.quote(REMOTE_SNIFFER)} --sniff 3 2>&1); "
        "sample_rc=$?; set -e; "
        "printf '%s\\n' \"$sample\"; "
        "test \"$sample_rc\" -eq 0; "
        "printf '%s\\n' \"$sample\" | "
        "grep -Eq '^SNIFF frames=[1-9][0-9]* '; "
        "count=$(printf '%s\\n' \"$sample\" | "
        "grep -c '^SNIFF_RESULT leg=[1-4] joint=[1-4] '); "
        "test \"$count\" -eq 16; "
        "echo FEEDBACK_PREFLIGHT_OK source=raw_bus joints=$count"
    )
    code, output = run_command(
        client,
        "sudo -S -p '' sh -c " + shlex.quote(script),
        timeout=12,
        stdin_text=str(profile["sudo_password"]) + "\n",
    )
    if code != 0 or "FEEDBACK_PREFLIGHT_OK source=raw_bus joints=16" not in output:
        raise RuntimeError("raw 16-joint feedback is not ready\n" + output)
    return output


def validate_body_profile_selection(
    profile: str,
    *,
    target_joint: int,
    joints_mask: int,
    hold_coupled_companion: bool,
) -> None:
    if profile not in ("smoke", "limit"):
        raise ValueError("profile must be smoke or limit")
    if profile != "limit":
        return
    target_bit = 1 << (target_joint - 1)
    single_target = joints_mask == target_bit and not hold_coupled_companion
    held_j23_target = (
        target_joint in (2, 3)
        and joints_mask == 0x6
        and hold_coupled_companion
    )
    if not (single_target or held_j23_target):
        raise ValueError(
            "limit profile permits one moving target only; use the target bit "
            "alone, or mask 0x6 with --hold-coupled-companion for J2/J3"
        )


def build_motion_script(args: argparse.Namespace) -> str:
    leg = int(getattr(args, "leg", 1))
    target_joint = int(getattr(args, "target_joint", 1))
    allow_wheel = bool(getattr(args, "allow_wheel", False))
    raw_joints_mask = getattr(args, "joints_mask", None)
    joints_mask = (
        1 << (target_joint - 1)
        if raw_joints_mask is None
        else int(raw_joints_mask)
    )
    raw_legs_mask = getattr(args, "legs_mask", None)
    legs_mask = (
        1 << (leg - 1)
        if raw_legs_mask is None
        else int(raw_legs_mask)
    )
    position_amplitude = float(getattr(args, "position_amplitude", 0.350))
    position_frequency = float(getattr(args, "position_frequency", 0.100))
    trajectory_blend_seconds = float(
        getattr(args, "trajectory_blend_seconds", 2.0)
    )
    active_command_burst = int(
        getattr(args, "active_command_burst", 1)
    )
    bypass_vendor_gain_gate = bool(
        getattr(args, "bypass_vendor_gain_gate", False)
    )
    use_vendor_command_center = bool(
        getattr(args, "use_vendor_command_center", False)
    )
    use_factory_trajectory = bool(
        getattr(args, "use_factory_trajectory", False)
    )
    hold_coupled_companion = bool(
        getattr(args, "hold_coupled_companion", False)
    )
    hold_unselected_joints = bool(
        getattr(args, "hold_unselected_joints", False)
    )
    temporary_isolator = bool(getattr(args, "temporary_isolator", False))
    dry_run = bool(getattr(args, "dry_run", False))
    start_reverse = bool(getattr(args, "start_reverse", False))
    wheel_speed = float(getattr(args, "wheel_speed", 0.05))
    wheel_position_kp = tuple(
        int(getattr(args, f"wheel_position_kp_leg{leg_number}", 10))
        for leg_number in range(1, 5)
    )
    wheel_position_kd = int(getattr(args, "wheel_position_kd", 1))
    wheel_position_max_error = float(
        getattr(args, "wheel_position_max_error", 0.005)
    )
    wheel_position_overspeed = float(
        getattr(args, "wheel_position_overspeed", 0.15)
    )
    wheel_position_feedback_timeout = float(
        getattr(args, "wheel_position_feedback_timeout", 0.20)
    )
    if leg not in (1, 2, 3, 4):
        raise ValueError("leg must be between 1 and 4")
    if allow_wheel:
        if target_joint != 4 or joints_mask != 0x8:
            raise ValueError("wheel route may select only J4")
        if not 1 <= legs_mask <= 0xF:
            raise ValueError("wheel legs_mask must be between 0x1 and 0xF")
        if not legs_mask & (1 << (leg - 1)):
            raise ValueError("wheel legs_mask must include the primary leg")
        if getattr(args, "profile", "smoke") != "smoke":
            raise ValueError("wheel route supports only the bounded smoke profile")
        if getattr(args, "feedback_mode", "raw") != "raw":
            raise ValueError("wheel route requires the installed raw feedback path")
        if hold_coupled_companion or bypass_vendor_gain_gate:
            raise ValueError("wheel route forbids body companion and gain-gate bypass")
        if not 0.05 <= wheel_speed <= 0.30:
            raise ValueError("wheel_speed must be between 0.05 and 0.30 rad/s")
        if any(value < 1 or value > 80 for value in wheel_position_kp):
            raise ValueError("wheel position Kp values must be between 1 and 80")
        if not 0 <= wheel_position_kd <= 20:
            raise ValueError("wheel position Kd must be between 0 and 20")
        if not 0.002 <= wheel_position_max_error <= 0.020:
            raise ValueError("wheel position max error must be between 0.002 and 0.020 rad")
        if not 0.10 <= wheel_position_overspeed <= 0.30:
            raise ValueError("wheel position overspeed must be between 0.10 and 0.30 rad/s")
        if not 0.05 <= wheel_position_feedback_timeout <= 0.25:
            raise ValueError(
                "wheel position feedback timeout must be between 0.05 and 0.25 seconds"
            )
    else:
        if target_joint not in (1, 2, 3):
            raise ValueError("target_joint must be J1, J2, or J3; J4 is forbidden")
        if joints_mask < 1 or joints_mask > 0x7:
            raise ValueError("joints_mask may select only J1/J2/J3")
        if legs_mask != 1 << (leg - 1):
            raise ValueError("body-joint route may select only one leg")
    if not joints_mask & (1 << (target_joint - 1)):
        raise ValueError("joints_mask must include target_joint")
    if not 0.02 <= position_amplitude <= 1.000:
        raise ValueError("position_amplitude must be between 0.02 and 1.00 rad")
    if not 0.02 <= position_frequency <= 0.100:
        raise ValueError("position_frequency must be between 0.02 and 0.10 Hz")
    if not 0.0 <= trajectory_blend_seconds <= 5.0:
        raise ValueError("trajectory_blend_seconds must be between 0 and 5 seconds")
    if not 1 <= active_command_burst <= 2:
        raise ValueError("active_command_burst must be between 1 and 2")
    if hold_coupled_companion and (
        target_joint not in (2, 3) or (joints_mask & 0x6) != 0x6
    ):
        raise ValueError(
            "coupled companion hold requires target J2/J3 and joints_mask 0x6"
        )
    validate_body_profile_selection(
        str(getattr(args, "profile", "smoke")),
        target_joint=target_joint,
        joints_mask=joints_mask,
        hold_coupled_companion=hold_coupled_companion,
    )
    # The vendor binary has a fixed five-second countdown and does not exit
    # after the isolator makes every slot passive.  Keep only a small bounded
    # cleanup margin so a feedback incompatibility cannot waste ~40 seconds.
    command_timeout = int(args.seconds) + (35 if temporary_isolator else 12)
    gate_wait_seconds = 35 if temporary_isolator else 15
    sniffer_timeout = command_timeout + 2
    feedback_mode = getattr(args, "feedback_mode", "raw")
    bridge_enabled = feedback_mode in ("ros_bridge", "ros_bridge_direct")
    bridge_handoff_enabled = feedback_mode == "ros_bridge"
    if bypass_vendor_gain_gate and (
        feedback_mode != "ros_bridge_direct"
        or args.profile != "smoke"
        or target_joint != 1
        or joints_mask != 0x1
    ):
        raise ValueError(
            "vendor gain-gate bypass is restricted to direct-writer smoke J1"
        )
    if use_vendor_command_center and (
        feedback_mode != "ros_bridge_direct"
        or args.profile != "smoke"
        or target_joint != 1
        or joints_mask != 0x1
        or not bypass_vendor_gain_gate
        or getattr(args, "exclusive_mode", "shared") != "pause"
    ):
        raise ValueError(
            "vendor command center requires pause direct-writer smoke J1 "
            "with gain-gate bypass"
        )
    if use_factory_trajectory and (
        feedback_mode != "ros_bridge_direct"
        or args.profile != "smoke"
        or target_joint != 1
        or joints_mask != 0x1
        or getattr(args, "exclusive_mode", "shared") != "pause"
        or bypass_vendor_gain_gate
        or use_vendor_command_center
    ):
        raise ValueError(
            "factory trajectory requires pause direct-writer smoke J1-only "
            "without synthetic-center options"
        )
    if hold_unselected_joints and (
        feedback_mode != "ros_bridge_direct"
        or getattr(args, "exclusive_mode", "shared") != "pause"
        or not temporary_isolator
    ):
        raise ValueError(
            "strict unselected hold requires pause, direct-writer, and the "
            "temporary in-memory isolator"
        )
    if temporary_isolator and not hold_unselected_joints:
        raise ValueError(
            "temporary isolator is restricted to the strict 15-axis hold route"
        )
    command_snapshot = (
        f"rm -f {shlex.quote(HOLD_REFERENCE)}; "
        "python3 -u - --interface eth1 --seconds 2 "
        f"--output {shlex.quote(HOLD_REFERENCE)} "
        "<<'CD1_COMMAND_SNAPSHOT_PY'\n"
        + COMMAND_SNAPSHOT_SOURCE.read_text(encoding="utf-8")
        + "\nCD1_COMMAND_SNAPSHOT_PY\n"
        + f"test -s {shlex.quote(HOLD_REFERENCE)} || "
        "{ echo MOTION_COMMAND_SNAPSHOT_MISSING; exit 47; }; "
        if hold_unselected_joints
        else ""
    )
    factory_preload = (
        ""
        if temporary_isolator
        else f"LD_PRELOAD={shlex.quote(REMOTE_ISOLATOR)} "
    )
    factory_command = (
        build_memfd_isolator_factory_stream(REMOTE_FACTORY)
        if temporary_isolator
        else shlex.quote(REMOTE_FACTORY)
    )
    factory_invocation = (
        factory_command + "\n"
        if temporary_isolator
        else factory_command + "; "
    )
    feedback_prepare = (
        f"test -s {shlex.quote(RUNTIME_FEEDBACK)}; "
        "echo ROS_FEEDBACK_BRIDGE_PRESENT; "
        if bridge_enabled
        else f"rm -f {shlex.quote(RUNTIME_FEEDBACK)}; "
    )
    if bridge_handoff_enabled:
        feedback_cleanup = (
            f"rm -f {shlex.quote(RUNTIME_FEEDBACK)}; "
            "echo ROS_FEEDBACK_BRIDGE_RUNTIME_CLEAN owner=root; "
        )
    elif bridge_enabled:
        feedback_cleanup = (
            f"rm -f {shlex.quote(RUNTIME_FEEDBACK)}; "
            "echo ROS_FEEDBACK_BRIDGE_RUNTIME_CLEAN owner=root; "
        )
    else:
        feedback_cleanup = f"rm -f {shlex.quote(RUNTIME_FEEDBACK)}; "
    sniffer_start = (
        "sniff_pid=; echo RAW_SNIFFER_DEFERRED source=ros_bridge; "
        if bridge_enabled
        else (
            f"timeout --signal=INT --kill-after=3s {sniffer_timeout}s "
            f"{shlex.quote(REMOTE_SNIFFER)} --sniff {sniffer_timeout - 1} "
            "& sniff_pid=$!; "
        )
    )
    # Raw mode keeps the isolator listener.  Bridge mode hands the already
    # mapped SHM inode to the installed sniffer, whose MSG_DONTWAIT receive
    # path works on the 029 kernel; the older in-process vendor flag does not.
    raw_feedback_fallback = 0 if bridge_enabled else 1
    existing_sniffer_handoff = (
        f"touch {shlex.quote(BRIDGE_HANDOFF)}; "
        "handoff_deadline=$(( $(date +%s) + 3 )); "
        f"while test ! -e {shlex.quote(BRIDGE_RELEASED)} "
        "&& test \"$(date +%s)\" -lt \"$handoff_deadline\"; do sleep 0.02; done; "
        f"test -e {shlex.quote(BRIDGE_RELEASED)} || "
        "{ echo ROS_FEEDBACK_HANDOFF_FAILED stage=writer_release; exit 45; }; "
        f"test -f {shlex.quote(RUNTIME_FEEDBACK)}; "
        # The installed sniffer runs as root and opens with O_CREAT.  On the
        # PRO-029 kernel fs.protected_regular=2 rejects that reopen when the
        # streamed writer owns the inode, even at mode 0666.  The writer has
        # released its flock at this point, so transfer only this runtime inode
        # to the sniffer identity; the root cleanup trap removes it at exit.
        f"chown 0:0 {shlex.quote(RUNTIME_FEEDBACK)}; "
        f"chmod 0600 {shlex.quote(RUNTIME_FEEDBACK)}; "
        f"test \"$(stat -c '%u:%g' {shlex.quote(RUNTIME_FEEDBACK)})\" = 0:0; "
        "echo ROS_FEEDBACK_HANDOFF_OWNER owner=root protected_regular=compatible; "
        f"ls -l {shlex.quote(RUNTIME_FEEDBACK)}; "
        f"old_sequence=$(od -An -tu8 -N8 {shlex.quote(RUNTIME_FEEDBACK)} "
        "2>/dev/null | tr -d ' ' || true); "
        f"timeout --signal=INT --kill-after=3s {sniffer_timeout}s "
        f"{shlex.quote(REMOTE_SNIFFER)} --sniff {sniffer_timeout - 1} "
        f"& echo $! > {shlex.quote(BRIDGE_SNIFFER_PID)}; "
        "handoff_deadline=$(( $(date +%s) + 3 )); "
        "while test \"$(od -An -tu8 -N8 "
        f"{shlex.quote(RUNTIME_FEEDBACK)} 2>/dev/null | tr -d ' ')\" "
        "= \"$old_sequence\" "
        "&& test \"$(date +%s)\" -lt \"$handoff_deadline\"; do sleep 0.02; done; "
        "new_sequence=$(od -An -tu8 -N8 "
        f"{shlex.quote(RUNTIME_FEEDBACK)} 2>/dev/null | tr -d ' ' || true); "
        "test -n \"$new_sequence\" && test \"$new_sequence\" != \"$old_sequence\" || "
        "{ echo ROS_FEEDBACK_HANDOFF_FAILED stage=sniffer_publish "
        "old=$old_sequence new=$new_sequence; exit 46; }; "
        "echo ROS_FEEDBACK_HANDOFF_ACTIVE source=existing_sniffer "
        "old=$old_sequence new=$new_sequence; "
        if bridge_handoff_enabled
        else ""
    )
    bridge_handoff = (
        existing_sniffer_handoff
        if bridge_handoff_enabled
        else (
            "echo ROS_FEEDBACK_STREAM_DIRECT_ACTIVE source=streamed_writer; "
            if bridge_enabled
            else ""
        )
    )
    if allow_wheel:
        motion_profile = (
            "CD1_LIMIT_BOUNCE=0 "
            "CD1_WHEEL_POSITION_SERVO=1 "
            "CD1_WHEEL_ALTERNATE=0 "
            "CD1_WHEEL_SPEED_RAMP=0 "
            f"CD1_WHEEL_SPEED={wheel_speed:.3f} "
            f"CD1_WHEEL_POSITION_KP_LEG1={wheel_position_kp[0]} "
            f"CD1_WHEEL_POSITION_KP_LEG2={wheel_position_kp[1]} "
            f"CD1_WHEEL_POSITION_KP_LEG3={wheel_position_kp[2]} "
            f"CD1_WHEEL_POSITION_KP_LEG4={wheel_position_kp[3]} "
            f"CD1_WHEEL_POSITION_KD={wheel_position_kd} "
            f"CD1_WHEEL_POSITION_MAX_ERROR={wheel_position_max_error:.4f} "
            f"CD1_WHEEL_POSITION_OVERSPEED={wheel_position_overspeed:.3f} "
            "CD1_WHEEL_POSITION_FEEDBACK_TIMEOUT="
            f"{wheel_position_feedback_timeout:.3f} "
        )
    elif args.profile == "smoke":
        motion_profile = (
            "CD1_LIMIT_BOUNCE=0 "
            "CD1_J1_ONE_SIDED=1 "
            f"CD1_START_REVERSE={int(start_reverse)} "
            f"CD1_POSITION_AMPLITUDE={position_amplitude:.3f} "
            f"CD1_POSITION_FREQUENCY={position_frequency:.3f} "
            f"CD1_TRAJECTORY_BLEND_SECONDS={trajectory_blend_seconds:.3f} "
        )
    else:
        motion_profile = (
            "CD1_LIMIT_BOUNCE=1 "
            "CD1_J1_ONE_SIDED=0 "
            f"CD1_LIMIT_SPEED={args.limit_speed:.3f} "
            f"CD1_J1_LIMIT_SPEED={args.limit_speed:.3f} "
            f"CD1_J1_LIMIT_MAX_TRAVEL={args.max_travel:.3f} "
            f"CD1_LIMIT_APPROACH_SECONDS={args.approach_seconds:.3f} "
            "CD1_LIMIT_ARM_DELAY=1.0 "
            "CD1_LIMIT_CONTACT_FRAMES=3 "
            "CD1_LIMIT_STALL_VELOCITY=0.06 "
            "CD1_LIMIT_BACKOFF_SECONDS=0.80 "
        )
    if args.exclusive_mode == "shared":
        # The older, field-verified CD1 route keeps motion_master alive while
        # the vendor process establishes its ECAN session.  The preload
        # isolator makes every unselected slot passive, so this is the only
        # mode that can reproduce a true one-slot command on revisions whose
        # feedback stream depends on motion_master.
        exclusive_takeover = (
            "test \"$(systemctl is-active motion_master.service)\" = active || "
            "{ echo SHARED_CONTROL_FAILED stage=motion_master; exit 43; }; "
            f"touch {shlex.quote(EXCLUSIVE_GO)}; "
            "echo SHARED_CONTROL_READY motion_master=active "
            "robot_server=active "
        )
        exclusive_restore = ""
        replay_handshake = 0
    elif args.exclusive_mode == "stop":
        exclusive_takeover = (
            "systemctl stop motion_master.service; "
            "test \"$(systemctl is-active motion_master.service 2>/dev/null)\" "
            "!= active || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
            "stage=motion_master_stop; exit 43; }; "
            "test \"$(systemctl is-active robot_server.service)\" = active || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED stage=robot_server; exit 44; }; "
            f"touch {shlex.quote(EXCLUSIVE_GO)}; "
            "echo EXCLUSIVE_CONTROL_READY motion_master=stopped "
            "robot_server=active "
        )
        exclusive_restore = (
            "systemctl start motion_master.service 2>/dev/null || true; "
            "echo EXCLUSIVE_CONTROL_RESTORED motion_master=started; "
        )
        replay_handshake = 1
    else:
        exclusive_takeover = (
            f"{command_snapshot}"
            "motion_pid=$(pgrep -x motion_master | head -1); "
            "test -n \"$motion_pid\" || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
            "stage=motion_master_pid; exit 42; }; "
            f"printf '%s\\n' \"$motion_pid\" > "
            f"{shlex.quote(EXCLUSIVE_PAUSED_PID)}; "
            "kill -STOP \"$motion_pid\"; "
            "motion_state=$(awk '/^State:/{print $2}' "
            "\"/proc/$motion_pid/status\" 2>/dev/null || true); "
            "test \"$motion_state\" = T || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED "
            "stage=motion_master_pause state=$motion_state; exit 43; }; "
            "test \"$(systemctl is-active robot_server.service)\" = active || "
            "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED stage=robot_server; exit 44; }; "
            f"touch {shlex.quote(EXCLUSIVE_GO)}; "
            "echo EXCLUSIVE_CONTROL_READY motion_master=paused "
            "robot_server=active "
        )
        exclusive_restore = (
            f"if test -r {shlex.quote(EXCLUSIVE_PAUSED_PID)}; then "
            f"motion_pid=$(cat {shlex.quote(EXCLUSIVE_PAUSED_PID)}); "
            "kill -CONT \"$motion_pid\" 2>/dev/null || true; "
            "echo EXCLUSIVE_CONTROL_RESTORED motion_master=continued; fi; "
        )
        replay_handshake = 1
        if hold_unselected_joints:
            replay_handshake = 0
    return (
        "set -u; "
        f"cd -- {shlex.quote(REMOTE_DIR)}; "
        # /run/lock is sticky and S10 PRO-029 enables fs.protected_regular.
        # A root O_CREAT open (9<>) is rejected when another page created the
        # shared lock as the normal `user` account. Create this volatile lock
        # only when absent, keep it user-owned, and open the existing inode
        # without O_CREAT before taking the exclusive flock.
        f"if test ! -e {shlex.quote(RUNTIME_LOCK)}; then "
        f"install -m 0664 -o user -g user /dev/null "
        f"{shlex.quote(RUNTIME_LOCK)}; fi; "
        f"test -f {shlex.quote(RUNTIME_LOCK)} "
        f"&& test ! -L {shlex.quote(RUNTIME_LOCK)} "
        f"&& test \"$(stat -c %u {shlex.quote(RUNTIME_LOCK)})\" = 1000 || "
        "{ echo MOTION_LOCK_INVALID; exit 21; }; "
        f"exec 9< {shlex.quote(RUNTIME_LOCK)}; "
        "if ! flock -n 9; then echo MOTION_LOCK_REFUSED; exit 22; fi; "
        "test \"$(systemctl is-active motion_master.service)\" = active || exit 23; "
        "test \"$(systemctl is-active robot_server.service)\" = active || exit 24; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" || exit 25; "
        "sniffer_busy=0; "
        "for candidate in $(pgrep -f '[c]d1_feedback_sniffer --sniff' "
        "2>/dev/null || true); do "
        f"test \"$(readlink -f /proc/$candidate/exe 2>/dev/null)\" = "
        f"{shlex.quote(REMOTE_SNIFFER)} && sniffer_busy=1; done; "
        "test \"$sniffer_busy\" -eq 0 || exit 26; "
        "cleanup() { "
        "rc=$?; "
        f"{exclusive_restore}"
        "if test -n \"${sniff_pid:-}\"; then "
        "kill -INT \"$sniff_pid\" 2>/dev/null || true; "
        "wait \"$sniff_pid\" 2>/dev/null || true; fi; "
        f"if test -r {shlex.quote(BRIDGE_SNIFFER_PID)}; then "
        f"bridge_sniff_pid=$(cat {shlex.quote(BRIDGE_SNIFFER_PID)}); "
        "kill -INT \"$bridge_sniff_pid\" 2>/dev/null || true; "
        "wait \"$bridge_sniff_pid\" 2>/dev/null || true; sleep 1; fi; "
        f"{feedback_cleanup}"
        f"rm -f {shlex.quote(HOLD_REFERENCE)}; "
        f"rm -f {shlex.quote(EXCLUSIVE_READY)} "
        f"{shlex.quote(EXCLUSIVE_GO)} "
        f"{shlex.quote(EXCLUSIVE_PAUSED_PID)} "
        f"{shlex.quote(BRIDGE_HANDOFF)} "
        f"{shlex.quote(BRIDGE_RELEASED)} "
        f"{shlex.quote(BRIDGE_SNIFFER_PID)}; "
        "echo NO_DEPLOY_RUNTIME_CLEAN rc=$rc; }; "
        "trap cleanup EXIT INT TERM; "
        f"{feedback_prepare}"
        f"rm -f {shlex.quote(HOLD_REFERENCE)}; "
        f"rm -f {shlex.quote(EXCLUSIVE_READY)} "
        f"{shlex.quote(EXCLUSIVE_GO)} "
        f"{shlex.quote(EXCLUSIVE_PAUSED_PID)} "
        f"{shlex.quote(BRIDGE_HANDOFF)} "
        f"{shlex.quote(BRIDGE_RELEASED)} "
        f"{shlex.quote(BRIDGE_SNIFFER_PID)}; "
        f"{sniffer_start}"
        "sleep 0.5; "
        f"( gate_deadline=$(( $(date +%s) + {gate_wait_seconds} )); "
        f"while test ! -e {shlex.quote(EXCLUSIVE_READY)} "
        "&& test \"$(date +%s)\" -lt \"$gate_deadline\"; do sleep 0.02; done; "
        f"test -e {shlex.quote(EXCLUSIVE_READY)} || "
        "{ echo EXCLUSIVE_GATE_SUPERVISOR_FAILED stage=ready_timeout; exit 41; }; "
        f"{bridge_handoff}"
        f"{exclusive_takeover}"
        ") & gate_pid=$!; "
        "set +e; "
        f"timeout --signal=INT --kill-after=4s {command_timeout}s "
        "env "
        f"{factory_preload}"
        f"CD1_DRY_RUN={int(dry_run)} "
        "CD1_REQUIRE_EXCLUSIVE_GATE=1 "
        f"CD1_REPLAY_HANDSHAKE_AFTER_GATE={replay_handshake} "
        # Different CD1 images expose the same ECAN feedback through slightly
        # different receive paths once the vendor process takes ownership.
        # Keep the shared publisher as primary and allow the isolator's
        # read-only raw listener to refresh the same guarded feedback state.
        f"CD1_RAW_FEEDBACK_FALLBACK={raw_feedback_fallback} "
        "CD1_FEEDBACK_READY_TIMEOUT=8 "
        f"CD1_ISOLATE_LEG={leg} CD1_LEGS_MASK={legs_mask} "
        f"CD1_ISOLATE_JOINT={target_joint} "
        f"CD1_TARGET_JOINT={target_joint} CD1_JOINTS_MASK={joints_mask} "
        f"CD1_TEST_SECONDS={args.seconds:.3f} "
        f"CD1_USE_FEEDBACK_CENTER={0 if use_vendor_command_center else 1} "
        f"CD1_USE_FACTORY_TRAJECTORY={int(use_factory_trajectory)} "
        "CD1_USE_FACTORY_J23=0 "
        f"CD1_HOLD_SELECTED_LEG_COMPANIONS="
        f"{int(hold_coupled_companion)} "
        f"CD1_HOLD_UNSELECTED_JOINTS={int(hold_unselected_joints)} "
        "CD1_UNSELECTED_HOLD_MAX_EXCURSION=0.010 "
        "CD1_UNSELECTED_HOLD_BODY_SOFT_NM=18 "
        "CD1_UNSELECTED_HOLD_BODY_HARD_NM=25 "
        "CD1_UNSELECTED_HOLD_WHEEL_SOFT_NM=5 "
        "CD1_UNSELECTED_HOLD_WHEEL_HARD_NM=8 "
        "CD1_UNSELECTED_HOLD_WHEEL_OVERSPEED=0.15 "
        "CD1_PRESERVE_UNSELECTED_CONTROL_CODES=0 "
        f"CD1_BYPASS_VENDOR_GAIN_GATE={int(bypass_vendor_gain_gate)} "
        f"CD1_ACTIVE_COMMAND_BURST={active_command_burst} "
        "CD1_BODY_KP=1000 CD1_BODY_KD=50 CD1_BODY_TORQUE_FF=0 "
        "CD1_J23_KP=1000 CD1_J23_KD=50 "
        f"{motion_profile}"
        "CD1_TORQUE_GUARD=1 CD1_TORQUE_GUARD_ARM_SECONDS=0.10 "
        f"CD1_TORQUE_GUARD_SOFT_NM={args.torque_soft:.3f} "
        f"CD1_TORQUE_GUARD_HARD_NM={args.torque_hard:.3f} "
        "CD1_TORQUE_GUARD_SOFT_SAMPLES=2 "
        "CD1_TORQUE_GUARD_RELEASE_NM=5.0 "
        "CD1_TORQUE_GUARD_BACKOFF_SPEED=0.10 "
        "CD1_TORQUE_GUARD_BACKOFF_DISTANCE=0.10 "
        "CD1_TORQUE_GUARD_BACKOFF_TIMEOUT=1.50 "
        "CD1_TORQUE_GUARD_FEEDBACK_TIMEOUT=0.75 "
        f"{factory_invocation}"
        "factory_rc=$?; set -e; "
        "gate_rc=0; wait \"$gate_pid\" || gate_rc=$?; "
        "echo EXCLUSIVE_GATE_SUPERVISOR_EXIT=$gate_rc; "
        "echo EXISTING_FACTORY_EXIT=$factory_rc; "
        "exit \"$factory_rc\""
    )


def motion(client: paramiko.SSHClient, profile: dict[str, object], args: argparse.Namespace) -> str:
    script = build_motion_script(args)
    streamed_script = bool(getattr(args, "temporary_isolator", False))
    code, output = run_command(
        client,
        (
            "sudo -S -p '' sh -s"
            if streamed_script
            else "sudo -S -p '' sh -c " + shlex.quote(script)
        ),
        timeout=int(args.seconds) + 55,
        stdin_text=(
            str(profile["sudo_password"]) + "\n" + script + "\n"
            if streamed_script
            else str(profile["sudo_password"]) + "\n"
        ),
    )
    print(f"NO_DEPLOY_MOTION_EXIT={code}", flush=True)
    print(output, flush=True)
    return output


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Use the existing factory controller for one selected leg without "
            "robot-side deployment; J4 is always forbidden."
        )
    )
    parser.add_argument(
        "--stage",
        choices=("preflight", "dry-run", "move"),
        default="preflight",
    )
    parser.add_argument(
        "--profile",
        choices=("smoke", "limit"),
        default="smoke",
    )
    parser.add_argument(
        "--identity-host",
        help="discovered PC-side SSH entry, for example the active CD1 Wi-Fi gateway",
    )
    parser.add_argument(
        "--exclusive-mode",
        choices=("shared", "pause", "stop"),
        default="stop",
        help=(
            "shared keeps motion_master active for CD1 revisions whose feedback "
            "and drive enable depend on it; pause/stop are diagnostic fallbacks"
        ),
    )
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), default=1)
    parser.add_argument(
        "--target-joint",
        type=int,
        choices=(1, 2, 3),
        default=1,
        help="primary target joint; J4 is intentionally unavailable",
    )
    parser.add_argument(
        "--joints-mask",
        type=lambda text: int(text, 0),
        help=(
            "selected joints within the one leg, bit0=J1 bit1=J2 bit2=J3; "
            "J4 bit is rejected"
        ),
    )
    parser.add_argument("--position-amplitude", type=float, default=0.350)
    parser.add_argument("--position-frequency", type=float, default=0.100)
    parser.add_argument("--trajectory-blend-seconds", type=float, default=2.0)
    parser.add_argument(
        "--hold-coupled-companion",
        action="store_true",
        help=(
            "for J2/J3 only, select mask 0x6 and hold the other coupled "
            "joint at its fresh startup position"
        ),
    )
    parser.add_argument(
        "--start-reverse",
        action="store_true",
        help="start the smoke trajectory in the opposite direction",
    )
    parser.add_argument(
        "--active-command-burst",
        type=int,
        choices=(1, 2),
        default=1,
        help=(
            "repeat each already-isolated active frame; 1 is normal and "
            "2 is a bounded diagnostic for competing control traffic"
        ),
    )
    parser.add_argument("--limit-speed", type=float, default=0.10)
    parser.add_argument("--max-travel", type=float, default=0.80)
    parser.add_argument("--approach-seconds", type=float, default=8.0)
    parser.add_argument("--torque-soft", type=float, default=18.0)
    parser.add_argument("--torque-hard", type=float, default=25.0)
    args = parser.parse_args()
    if args.stage == "dry-run" and not LIVE_LEGACY_DRY_RUN_ENABLED:
        print(
            "NO_DEPLOY_DRY_RUN_REFUSED "
            f"reason={LEGACY_DRY_RUN_REFUSAL_REASON}",
            flush=True,
        )
        return 2
    if args.stage == "move" and not LIVE_FACTORY_MOVE_ENABLED:
        print(
            "NO_DEPLOY_MOVE_REFUSED "
            f"reason={FACTORY_MOVE_REFUSAL_REASON}",
            flush=True,
        )
        return 2
    if not 4.0 <= args.seconds <= 30.0:
        parser.error("--seconds must be between 4 and 30")
    if not 0.02 <= args.position_amplitude <= 1.000:
        parser.error("--position-amplitude must be between 0.02 and 1.00 rad")
    if not 0.02 <= args.position_frequency <= 0.100:
        parser.error("--position-frequency must be between 0.02 and 0.10 Hz")
    if not 0.0 <= args.trajectory_blend_seconds <= 5.0:
        parser.error("--trajectory-blend-seconds must be between 0 and 5 seconds")
    joints_mask = (
        1 << (args.target_joint - 1)
        if args.joints_mask is None
        else args.joints_mask
    )
    if joints_mask < 1 or joints_mask > 0x7:
        parser.error("--joints-mask may select only J1/J2/J3")
    if not joints_mask & (1 << (args.target_joint - 1)):
        parser.error("--joints-mask must include --target-joint")
    try:
        validate_body_profile_selection(
            args.profile,
            target_joint=args.target_joint,
            joints_mask=joints_mask,
            hold_coupled_companion=args.hold_coupled_companion,
        )
    except ValueError as exc:
        parser.error(str(exc))
    if not 0.10 <= args.limit_speed <= 0.20:
        parser.error("--limit-speed must be between 0.10 and 0.20")
    if not 0.20 <= args.max_travel <= 1.00:
        parser.error("--max-travel must be between 0.20 and 1.00")
    if not 4.0 <= args.approach_seconds <= 12.0:
        parser.error("--approach-seconds must be between 4 and 12")
    if not 14.0 <= args.torque_soft <= 25.0:
        parser.error("--torque-soft must be between 14 and 25 Nm")
    if not args.torque_soft <= args.torque_hard <= 30.0:
        parser.error("--torque-hard must be between soft threshold and 30 Nm")

    motion_mutex: int | None = None
    client: paramiko.SSHClient | None = None
    try:
        if args.stage != "preflight":
            motion_mutex = acquire_motion_mutex()
            print(f"PC_MOTION_MUTEX_ACQUIRED name={MUTEX_NAME}", flush=True)
        client, profile = connect_identity_host(args.identity_host)
        if args.stage == "dry-run":
            print(dry_run_identity_preflight(client), flush=True)
        else:
            print(identity_preflight(client), flush=True)
        feedback_source = "ros"
        try:
            print(feedback_preflight(), flush=True)
        except RuntimeError as ros_error:
            print(
                "ROS_FEEDBACK_PREFLIGHT_UNAVAILABLE; trying passive raw bus "
                f"fallback: {ros_error}",
                flush=True,
            )
            feedback_source = "raw_bus"
            try:
                print(raw_feedback_preflight(client, profile), flush=True)
            except RuntimeError as raw_error:
                # Some CD1 revisions do not emit ECAN feedback until the
                # vendor's passive initialization handshake is sent.  The
                # isolator permits those setup frames but keeps every active
                # joint slot passive until its guarded listener is fresh.
                feedback_source = "guarded_vendor_init"
                print(
                    "FEEDBACK_PREFLIGHT_DEFERRED "
                    "source=guarded_vendor_init active_frames=blocked "
                    f"reason={raw_error}",
                    flush=True,
                )
        if args.stage == "preflight":
            print(
                f"NO_DEPLOY_READY leg={args.leg} joint={args.target_joint} "
                f"joints_mask=0x{joints_mask:x} "
                f"feedback_source={feedback_source} "
                f"profile={args.profile} "
                f"seconds={args.seconds:.1f} speed={args.limit_speed:.2f} "
                f"max_travel={args.max_travel:.2f} "
                f"torque_guard={args.torque_soft:.1f}/{args.torque_hard:.1f}Nm",
                flush=True,
            )
            return 0
        args.dry_run = args.stage == "dry-run"
        output = motion(client, profile, args)
        if args.stage == "dry-run":
            if "ISOLATOR_DRY_RUN active: suppressing outbound frames" not in output:
                raise RuntimeError(
                    "dry-run did not prove outbound ECAN suppression"
                )
            if "NO_DEPLOY_RUNTIME_CLEAN" not in output:
                raise RuntimeError("dry-run finished without runtime cleanup marker")
            print(dry_run_postflight(client), flush=True)
            print(feedback_preflight(), flush=True)
            print(
                "NO_DEPLOY_DRY_RUN_OK outbound_ecan=blocked "
                "postflight=clean feedback=16of16",
                flush=True,
            )
            return 0
        if "ISOLATED_MOTION_BEGIN" not in output:
            raise RuntimeError("existing controller did not enter isolated motion")
        return 0
    finally:
        if client is not None:
            client.close()
        if motion_mutex is not None:
            release_motion_mutex(motion_mutex)
            print(f"PC_MOTION_MUTEX_RELEASED name={MUTEX_NAME}", flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
