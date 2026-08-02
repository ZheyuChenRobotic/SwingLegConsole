from __future__ import annotations

"""Verify the runtime ROS-to-raw feedback handoff without sending motion.

The PC streams the existing ROS feedback from the companion host to a runtime
SHM snapshot on the identity host.  The writer then releases the mapped inode
to the already-installed passive sniffer.  No vendor controller, SDK mode, or
command topic is started by this probe.
"""

import argparse
import shlex
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from tools.live_existing_factory_no_deploy import (
    BRIDGE_HANDOFF,
    BRIDGE_RELEASED,
    BRIDGE_SNIFFER_PID,
    REMOTE_SNIFFER,
    RUNTIME_FEEDBACK,
    RUNTIME_LOCK,
    feedback_preflight,
    identity_preflight,
)
from tools.live_ros_feedback_bridge_no_deploy import (
    SOURCE,
    WRITER,
    StreamedProcess,
    connect,
    read_command,
)
from tools.remote_cd1_motion_probe import run_command


def build_handoff_probe_script(sniff_seconds: float) -> str:
    command_timeout = int(sniff_seconds) + 3
    return (
        "set -eu; "
        f"exec 9<> {shlex.quote(RUNTIME_LOCK)}; "
        "if ! flock -n 9; then echo HANDOFF_PROBE_LOCK_REFUSED; exit 31; fi; "
        "echo HANDOFF_PROBE_LOCK_ACQUIRED; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
        "sniffer_busy=0; "
        "for candidate in $(pgrep -f '[c]d1_feedback_sniffer --sniff' "
        "2>/dev/null || true); do "
        f"test \"$(readlink -f /proc/$candidate/exe 2>/dev/null)\" = "
        f"{shlex.quote(REMOTE_SNIFFER)} && sniffer_busy=1; done; "
        "test \"$sniffer_busy\" -eq 0 || "
        "{ echo HANDOFF_PROBE_FAIL stage=sniffer_busy; exit 30; }; "
        f"test -s {shlex.quote(RUNTIME_FEEDBACK)}; "
        "cleanup() { "
        "rc=$?; "
        f"rm -f {shlex.quote(BRIDGE_HANDOFF)} "
        f"{shlex.quote(BRIDGE_RELEASED)} "
        f"{shlex.quote(BRIDGE_SNIFFER_PID)}; "
        "echo HANDOFF_PROBE_RUNTIME_CLEAN rc=$rc lock=released; "
        "exit \"$rc\"; }; "
        "trap cleanup EXIT INT TERM; "
        f"touch {shlex.quote(BRIDGE_HANDOFF)}; "
        "release_deadline=$(( $(date +%s) + 4 )); "
        f"while test ! -e {shlex.quote(BRIDGE_RELEASED)} "
        "&& test \"$(date +%s)\" -lt \"$release_deadline\"; "
        "do sleep 0.02; done; "
        f"test -e {shlex.quote(BRIDGE_RELEASED)} || "
        "{ echo HANDOFF_PROBE_FAIL stage=writer_release; exit 32; }; "
        f"test -f {shlex.quote(RUNTIME_FEEDBACK)}; "
        "protected_regular=$(cat /proc/sys/fs/protected_regular "
        "2>/dev/null || echo unknown); "
        f"before_owner=$(stat -c '%u:%g:%a:%s' "
        f"{shlex.quote(RUNTIME_FEEDBACK)}); "
        # The streamed writer runs as the identity user.  The installed
        # sniffer runs under sudo and reopens with O_CREAT.  protected_regular
        # rejects that cross-owner reopen in sticky /dev/shm even at mode 0666.
        # Transfer only this runtime inode to the sniffer identity; final
        # cleanup still removes it and no persistent robot file is touched.
        f"chown 0:0 {shlex.quote(RUNTIME_FEEDBACK)}; "
        f"chmod 0600 {shlex.quote(RUNTIME_FEEDBACK)}; "
        f"after_owner=$(stat -c '%u:%g:%a:%s' "
        f"{shlex.quote(RUNTIME_FEEDBACK)}); "
        "printf 'HANDOFF_PROBE_SHM protected_regular=%s before=%s after=%s\\n' "
        "\"$protected_regular\" \"$before_owner\" \"$after_owner\"; "
        f"old_sequence=$(od -An -tu8 -N8 {shlex.quote(RUNTIME_FEEDBACK)} "
        "2>/dev/null | tr -d ' '); "
        "test -n \"$old_sequence\"; "
        "set +e; "
        f"sniff_output=$(timeout --signal=INT --kill-after=2s "
        f"{command_timeout}s {shlex.quote(REMOTE_SNIFFER)} "
        f"--sniff {sniff_seconds:.3f} 2>&1); "
        "sniff_rc=$?; set -e; "
        "printf '%s\n' \"$sniff_output\"; "
        f"new_sequence=$(od -An -tu8 -N8 {shlex.quote(RUNTIME_FEEDBACK)} "
        "2>/dev/null | tr -d ' '); "
        "result_count=$(printf '%s\n' \"$sniff_output\" | "
        "grep -c '^SNIFF_RESULT leg=[1-4] joint=[1-4] ' || true); "
        "printf 'HANDOFF_PROBE_COUNTS old=%s new=%s results=%s "
        "sniffer_rc=%s\\n' \"$old_sequence\" \"$new_sequence\" "
        "\"$result_count\" \"$sniff_rc\"; "
        "test \"$sniff_rc\" -eq 0 || "
        "{ echo HANDOFF_PROBE_FAIL stage=sniffer_exit; exit 33; }; "
        "test -n \"$new_sequence\" && "
        "test \"$new_sequence\" != \"$old_sequence\" || "
        "{ echo HANDOFF_PROBE_FAIL stage=sequence_stalled; exit 34; }; "
        "test \"$result_count\" -eq 16 || "
        "{ echo HANDOFF_PROBE_FAIL stage=incomplete_16_axis_results; exit 35; }; "
        "printf '%s\n' \"$sniff_output\" | "
        "grep -Eq '^SNIFF frames=[1-9][0-9]* ' || "
        "{ echo HANDOFF_PROBE_FAIL stage=no_raw_frames; exit 36; }; "
        "echo FEEDBACK_HANDOFF_PROBE=PASS command_publish=0 "
        "sdk_call=0 vendor_motion=0 persistent_robot_write=0"
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="No-motion ROS bridge to installed raw-sniffer handoff probe."
    )
    parser.add_argument("--identity-host", default="10.21.41.1")
    parser.add_argument("--identity-address", default="10.21.33.103")
    parser.add_argument("--port", type=int, default=38192)
    parser.add_argument("--sniff-seconds", type=float, default=4.0)
    args = parser.parse_args()
    if not 3.0 <= args.sniff_seconds <= 8.0:
        parser.error("--sniff-seconds must be between 3 and 8")

    settings = load_cd1_connection_defaults()
    identity = connect(args.identity_host, settings)
    control = connect(str(settings["host"]), settings)
    writer: StreamedProcess | None = None
    source: StreamedProcess | None = None
    try:
        print(identity_preflight(identity), end="", flush=True)
        print(feedback_preflight(), end="", flush=True)
        code, output = read_command(
            identity,
            f"rm -f {shlex.quote(RUNTIME_FEEDBACK)} "
            f"{shlex.quote(BRIDGE_HANDOFF)} "
            f"{shlex.quote(BRIDGE_RELEASED)} "
            f"{shlex.quote(BRIDGE_SNIFFER_PID)}; "
            "echo HANDOFF_PROBE_RUNTIME_READY",
        )
        if code != 0 or "HANDOFF_PROBE_RUNTIME_READY" not in output:
            raise RuntimeError("handoff runtime cleanup failed\n" + output)

        runtime_seconds = args.sniff_seconds + 12.0
        writer_command = (
            "exec python3 -u - "
            f"--bind {shlex.quote(args.identity_address)} "
            f"--port {args.port} --seconds {runtime_seconds:.3f} "
            f"--handoff-marker {shlex.quote(BRIDGE_HANDOFF)} "
            f"--released-marker {shlex.quote(BRIDGE_RELEASED)}"
        )
        writer = StreamedProcess(
            identity,
            writer_command,
            WRITER.read_text(encoding="utf-8"),
        )
        writer.wait_for("ROS_FEEDBACK_WRITER_READY", 4.0)

        source_script = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "exec python3 -u - "
            f"--destination {shlex.quote(args.identity_address)} "
            f"--port {args.port} --seconds {runtime_seconds:.3f}"
        )
        source = StreamedProcess(
            control,
            "bash -lc " + shlex.quote(source_script),
            SOURCE.read_text(encoding="utf-8"),
        )
        source.wait_for("ROS_FEEDBACK_SOURCE_ACTIVE", 6.0)
        writer.wait_for("ROS_FEEDBACK_WRITER_ACTIVE", 3.0)

        probe_script = build_handoff_probe_script(args.sniff_seconds)
        probe_code, probe_output = run_command(
            identity,
            "sudo -S -p '' sh -c " + shlex.quote(probe_script),
            timeout=int(args.sniff_seconds) + 15,
            stdin_text=str(settings["sudo_password"]) + "\n",
        )
        writer_text = writer.pump()
        source_text = source.pump()
        print(probe_output, end="", flush=True)
        print(source_text, end="", flush=True)
        print(writer_text, end="", flush=True)
        passed = (
            probe_code == 0
            and "FEEDBACK_HANDOFF_PROBE=PASS" in probe_output
            and "HANDOFF_PROBE_RUNTIME_CLEAN rc=0 lock=released" in probe_output
            and "ROS_FEEDBACK_WRITER_RELEASED preserve_shm=1" in writer_text
        )
        print(
            "NO_MOTION_HANDOFF_RESULT="
            + ("PASS" if passed else f"FAIL exit={probe_code}"),
            flush=True,
        )
        return 0 if passed else 4
    finally:
        if source is not None:
            source.stop()
        if writer is not None:
            writer.stop()
        time.sleep(0.2)
        try:
            read_command(
                control,
                "pkill -TERM -f "
                + shlex.quote(
                    f"[p]ython3 -u - --destination {args.identity_address} "
                    f"--port {args.port}"
                )
                + " 2>/dev/null || true",
            )
            cleanup_script = (
                "set -eu; "
                "pkill -TERM -f "
                + shlex.quote(
                    f"[p]ython3 -u - --bind {args.identity_address} "
                    f"--port {args.port}"
                )
                + " 2>/dev/null || true; "
                f"rm -f -- {shlex.quote(RUNTIME_FEEDBACK)} "
                f"{shlex.quote(BRIDGE_HANDOFF)} "
                f"{shlex.quote(BRIDGE_RELEASED)} "
                f"{shlex.quote(BRIDGE_SNIFFER_PID)}; "
                f"test ! -e {shlex.quote(RUNTIME_FEEDBACK)}; "
                "echo HANDOFF_PROBE_ROOT_FINAL_CLEAN"
            )
            code, cleanup = run_command(
                identity,
                "sudo -S -p '' sh -c " + shlex.quote(cleanup_script),
                timeout=12,
                stdin_text=str(settings["sudo_password"]) + "\n",
            )
            print(cleanup, end="", flush=True)
            if code != 0 or "HANDOFF_PROBE_ROOT_FINAL_CLEAN" not in cleanup:
                print("HANDOFF_PROBE_FINAL_CLEAN_FAILED", flush=True)
        finally:
            control.close()
            identity.close()


if __name__ == "__main__":
    raise SystemExit(main())
