from __future__ import annotations

"""Bounded feasibility check for the vendor runner's no-argument branch.

This is intentionally *not* a general motion sender and it cannot establish
single-joint isolation.  Static AArch64 review of the frozen vendor binary
shows two host-service ``systemctl stop`` calls only on the branch that has a
first command-line argument.  The normal ``./swing_leg_run`` invocation reads
``./swing_leg_run.ini`` and bypasses that branch.

The one purpose of this tool is to verify whether that no-argument vendor
branch can still make the selected *leg* operational without disturbing the
103/106 feedback chain.  It never uploads, edits, moves, deletes, or creates
robot files; it uses the existing lock only by read-open/flock.  The accepted
configuration is deliberately narrow and low-gain relative to historic test
profiles, but it has no independent torque guard.  Therefore this tool is
never evidence for an isolated joint, limit, wheel, or fatigue operation.
"""

import argparse
import ctypes
import shlex
import sys
from dataclasses import dataclass
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from tools.remote_cd1_motion_probe import run_command


REMOTE_DIR = "/home/user/swing-leg-test"
REMOTE_LOCK = "/run/lock/cd1-motion.lock"
COMPANION_HOST = "10.21.33.106"
MUTEX_NAME = "Global\\Codex_CD1_Official_SDK_Motion"

# The only observed, reviewed no-argument config on 2026-08-03.  A changed
# configuration is evidence to stop and audit, never a reason to substitute
# the new hash automatically.
REVIEWED_HASHES = {
    "swing_leg_run": "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d",
    "swing_leg_run.ini": "369432a67e02e13663b3ac20f66d1bc5deda5fcbb2709c8e2fb2655319166c86",
}

# Live evidence supersedes the earlier static branch hypothesis.  The single
# 2026-08-03 no-argument run reached the vendor countdown/test-start output,
# then emitted an rl_deploy stop failure and coincided with a transient 103
# Critical state.  Postflight recovered, but recovery is not motion-route
# acceptance.  Preserve the tool for the record while making any repeat an
# explicit source-review decision rather than a CLI switch.
LIVE_NOARG_VENDOR_DEFAULT_CONFIG_ENABLED = False
NOARG_VENDOR_DEFAULT_CONFIG_REFUSAL_REASON = (
    "noarg_vendor_runner_triggered_103_critical_and_service_side_effect"
)

WAIT_OBJECT_0 = 0
WAIT_ABANDONED = 0x80
KERNEL32 = ctypes.WinDLL("kernel32", use_last_error=True) if sys.platform == "win32" else None
if KERNEL32 is not None:
    KERNEL32.CreateMutexW.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_wchar_p]
    KERNEL32.CreateMutexW.restype = ctypes.c_void_p
    KERNEL32.WaitForSingleObject.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    KERNEL32.WaitForSingleObject.restype = ctypes.c_uint32
    KERNEL32.ReleaseMutex.argtypes = [ctypes.c_void_p]
    KERNEL32.ReleaseMutex.restype = ctypes.c_int
    KERNEL32.CloseHandle.argtypes = [ctypes.c_void_p]
    KERNEL32.CloseHandle.restype = ctypes.c_int


@dataclass(frozen=True)
class FeasibilityPlan:
    seconds: int = 12
    runner: str = "./swing_leg_run"
    argv_count: int = 0
    expected_leg_mask: str = "0x1"
    kp_ceiling: float = 80.0
    kd_ceiling: float = 4.0
    frequency_ceiling: float = 0.20


def acquire_pc_mutex() -> int:
    if KERNEL32 is None:
        raise RuntimeError("PC shared motion mutex requires Windows")
    handle = KERNEL32.CreateMutexW(None, False, MUTEX_NAME)
    if not handle:
        raise OSError("failed to create PC shared motion mutex")
    result = KERNEL32.WaitForSingleObject(handle, 0)
    if result not in (WAIT_OBJECT_0, WAIT_ABANDONED):
        KERNEL32.CloseHandle(handle)
        raise RuntimeError("another PC task owns the shared motion mutex")
    return int(handle)


def release_pc_mutex(handle: int) -> None:
    if KERNEL32 is None:
        raise RuntimeError("PC shared motion mutex requires Windows")
    KERNEL32.ReleaseMutex(handle)
    KERNEL32.CloseHandle(handle)


def connect(host: str) -> tuple[paramiko.SSHClient, dict[str, object]]:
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


def identity_preflight_script(plan: FeasibilityPlan) -> str:
    hash_checks = " && ".join(
        "test \"$(sha256sum "
        + shlex.quote(f"{REMOTE_DIR}/{name}")
        + " | awk '{print $1}')\" = "
        + shlex.quote(digest)
        for name, digest in REVIEWED_HASHES.items()
    )
    return (
        "set -eu; "
        f"cd -- {shlex.quote(REMOTE_DIR)}; "
        "test -x swing_leg_run; test -r swing_leg_run.ini; "
        f"{hash_checks}; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "ip -brief link show eth1 | grep -q LOWER_UP; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        f"test -f {shlex.quote(REMOTE_LOCK)}; "
        f"test ! -L {shlex.quote(REMOTE_LOCK)}; "
        f"exec 9< {shlex.quote(REMOTE_LOCK)}; flock -n 9; "
        "kp=$(awk -F= '$1==\"kp\"{print $2; exit}' swing_leg_run.ini); "
        "kd=$(awk -F= '$1==\"kd\"{print $2; exit}' swing_leg_run.ini); "
        "freq=$(awk -F= '$1==\"swing_freq\"{print $2; exit}' swing_leg_run.ini); "
        "mask=$(awk -F= '$1==\"enable_legs_mask\"{print $2; exit}' swing_leg_run.ini); "
        "test \"$mask\" = " + shlex.quote(plan.expected_leg_mask) + "; "
        "awk -v v=\"$kp\" 'BEGIN {exit !(v > 0 && v <= " + str(plan.kp_ceiling) + ")}'; "
        "awk -v v=\"$kd\" 'BEGIN {exit !(v >= 0 && v <= " + str(plan.kd_ceiling) + ")}'; "
        "awk -v v=\"$freq\" 'BEGIN {exit !(v > 0 && v <= " + str(plan.frequency_ceiling) + ")}'; "
        "last=$(journalctl -b -u motion_master.service -u robot_server.service "
        "--since '-5 min' --no-pager 2>/dev/null | "
        "grep -Ea 'Critical errors detected|All critical errors resolved' | tail -1 || true); "
        "case \"$last\" in *'Critical errors detected'*) exit 27;; esac; "
        "printf 'NOARG_VENDOR_PREFLIGHT_OK kp=%s kd=%s swing_freq=%s mask=%s argv_count=0\\n' "
        "\"$kp\" \"$kd\" \"$freq\" \"$mask\""
    )


def ensure_runtime_lock_script() -> str:
    """Create only the reboot-volatile shared lock when it is absent.

    The lock is deliberately outside the manufacturer directory.  It is
    checked before and after creation so an existing special file or symlink
    is never followed.  It is retained for other pages until the next reboot,
    like the previously used shared runtime lock.
    """
    return (
        "set -eu; "
        f"if test -e {shlex.quote(REMOTE_LOCK)} || test -L {shlex.quote(REMOTE_LOCK)}; then "
        f"test -f {shlex.quote(REMOTE_LOCK)}; test ! -L {shlex.quote(REMOTE_LOCK)}; "
        "else "
        f"install -m 0664 -o user -g user /dev/null {shlex.quote(REMOTE_LOCK)}; "
        "fi; "
        f"test -f {shlex.quote(REMOTE_LOCK)}; test ! -L {shlex.quote(REMOTE_LOCK)}; "
        f"test \"$(stat -c %u:%g {shlex.quote(REMOTE_LOCK)})\" = 1000:1000; "
        f"printf 'NOARG_VENDOR_RUNTIME_LOCK_READY path=%s owner=%s mode=%s\\n' {shlex.quote(REMOTE_LOCK)} "
        f"\"$(stat -c %u:%g {shlex.quote(REMOTE_LOCK)})\" \"$(stat -c %a {shlex.quote(REMOTE_LOCK)})\""
    )


def companion_feedback_script() -> str:
    inner = (
        # The vendor Jazzy setup script references optional variables and is
        # not nounset-clean on this image.  Keep ``-e`` for every subsequent
        # gate but do not enable ``-u`` before sourcing it.
        "set -e; "
        "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true; "
        "sample=$(timeout 6 ros2 topic echo /JOINTS_DATA_10HZ --once 2>/dev/null); "
        "count=$(printf '%s\\n' \"$sample\" | grep -c '^  - name:' || true); "
        "ok=$(printf '%s\\n' \"$sample\" | grep -Ec 'status_word:[[:space:]]*1([[:space:]]|$)' || true); "
        "test \"$count\" -eq 16; test \"$ok\" -eq 16; "
        "printf 'COMPANION_FEEDBACK_OK count=%s status_ok=%s\\n' \"$count\" \"$ok\""
    )
    return "bash -lc " + shlex.quote(inner)


def invocation_script(plan: FeasibilityPlan) -> str:
    """Return a command with exactly zero arguments passed to the runner."""
    return (
        "set -eu; "
        f"cd -- {shlex.quote(REMOTE_DIR)}; "
        f"exec 9< {shlex.quote(REMOTE_LOCK)}; flock -n 9; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        "printf 'NOARG_VENDOR_START argv_count=0 service_control_branch=skipped\\n'; "
        f"timeout --signal=INT --kill-after=3s {plan.seconds}s "
        "sudo -S -p '' ./swing_leg_run"
    )


def postflight_script() -> str:
    return (
        "set -eu; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "ip -brief link show eth1 | grep -q LOWER_UP; "
        "printf 'NOARG_VENDOR_POSTFLIGHT_OK runtime=clean services=active\\n'"
    )


def run_checked(client: paramiko.SSHClient, script: str, *, timeout: int, stdin_text: str = "") -> str:
    code, output = run_command(client, script, timeout=timeout, stdin_text=stdin_text)
    if code != 0:
        raise RuntimeError(output or f"remote command failed exit={code}")
    return output


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Current reviewed vendor default-config whole-leg feasibility test."
    )
    parser.add_argument("--identity-host", default="10.21.33.103")
    parser.add_argument("--seconds", type=int, default=12)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--acknowledge-whole-leg", action="store_true")
    args = parser.parse_args(argv)
    plan = FeasibilityPlan(seconds=args.seconds)
    if not 8 <= plan.seconds <= 15:
        parser.error("--seconds must be between 8 and 15")
    print(
        "NOARG_VENDOR_PLAN "
        f"seconds={plan.seconds} argv_count=0 mask={plan.expected_leg_mask} "
        f"kp_max={plan.kp_ceiling:g} kd_max={plan.kd_ceiling:g} "
        f"freq_max={plan.frequency_ceiling:g} single_joint=0 torque_guard=none",
        flush=True,
    )
    if not args.execute:
        print("MOTION_REFUSED reason=explicit_execute_required", flush=True)
        return 2
    if not args.acknowledge_whole_leg:
        print("MOTION_REFUSED reason=whole_leg_acknowledgement_required", flush=True)
        return 2
    if not LIVE_NOARG_VENDOR_DEFAULT_CONFIG_ENABLED:
        print(
            "MOTION_REFUSED reason="
            + NOARG_VENDOR_DEFAULT_CONFIG_REFUSAL_REASON,
            flush=True,
        )
        return 2

    mutex = acquire_pc_mutex()
    identity: paramiko.SSHClient | None = None
    companion: paramiko.SSHClient | None = None
    try:
        identity, settings = connect(args.identity_host)
        companion, _ = connect(COMPANION_HOST)
        print(
            run_checked(
                identity,
                "sudo -S -p '' sh -c "
                + shlex.quote(ensure_runtime_lock_script()),
                timeout=15,
                stdin_text=str(settings["sudo_password"]) + "\n",
            ),
            flush=True,
        )
        print(run_checked(identity, identity_preflight_script(plan), timeout=20), flush=True)
        print(run_checked(companion, companion_feedback_script(), timeout=15), flush=True)
        code, output = run_command(
            identity,
            invocation_script(plan),
            timeout=plan.seconds + 12,
            stdin_text=str(settings["sudo_password"]) + "\n",
        )
        print(f"NOARG_VENDOR_EXIT={code}", flush=True)
        print(output, flush=True)
        # GNU timeout normally returns 124 after the bounded runner window.
        # A clean vendor self-exit is also acceptable, but any signal/error
        # exit remains a failure and still proceeds through ``finally``.
        if code not in (0, 124):
            raise RuntimeError("vendor runner did not end cleanly or by reviewed timeout")
        print(run_checked(identity, postflight_script(), timeout=15), flush=True)
        print(run_checked(companion, companion_feedback_script(), timeout=15), flush=True)
        print(
            "NOARG_VENDOR_FEASIBILITY_COMPLETED "
            "whole_leg_only=1 single_joint_verified=0 torque_guard_verified=0",
            flush=True,
        )
        return 0
    finally:
        if companion is not None:
            companion.close()
        if identity is not None:
            identity.close()
        release_pc_mutex(mutex)
        print("NOARG_VENDOR_LOCK_RELEASED", flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
