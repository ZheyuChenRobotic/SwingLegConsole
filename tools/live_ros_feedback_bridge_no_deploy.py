from __future__ import annotations

"""Bridge 106 ROS feedback to 103 runtime SHM without robot-side deployment."""

import argparse
import ctypes
import re
import shlex
import sys
import time
from pathlib import Path
from typing import Callable

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.motion_verdict import evaluate_leg3_isolation
from tools.live_existing_factory_no_deploy import (
    BRIDGE_HANDOFF,
    BRIDGE_RELEASED,
    BRIDGE_SNIFFER_PID,
    build_motion_script,
    feedback_preflight,
    identity_preflight,
    validate_body_profile_selection,
)
from tools.remote_cd1_motion_probe import run_command


SOURCE = ROOT / "payload" / "cd1_ros_feedback_udp_source.py"
WRITER = ROOT / "payload" / "cd1_ros_feedback_shm_writer.py"
SHM_PATH = "/dev/shm/cd1_joint_feedback_v1"
MUTEX_NAME = "Global\\Codex_CD1_Official_SDK_Motion"
WAIT_OBJECT_0 = 0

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
    if KERNEL32 is None:
        raise RuntimeError("the shared PC motion mutex requires Windows")
    handle = KERNEL32.CreateMutexW(None, False, MUTEX_NAME)
    if not handle:
        raise OSError("failed to create the PC motion mutex")
    result = KERNEL32.WaitForSingleObject(handle, 0)
    if result != WAIT_OBJECT_0:
        KERNEL32.CloseHandle(handle)
        raise RuntimeError("another PC motion task owns the motion mutex")
    return int(handle)


def release_motion_mutex(handle: int) -> None:
    if KERNEL32 is None:
        raise RuntimeError("the shared PC motion mutex requires Windows")
    KERNEL32.ReleaseMutex(handle)
    KERNEL32.CloseHandle(handle)


def connect(host: str, settings: dict[str, object]) -> paramiko.SSHClient:
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        hostname=host,
        port=int(settings["port"]),
        username=str(settings["username"]),
        password=str(settings["ssh_password"]),
        timeout=10,
        auth_timeout=10,
        banner_timeout=10,
        allow_agent=False,
        look_for_keys=False,
    )
    return client


class StreamedProcess:
    def __init__(
        self,
        client: paramiko.SSHClient,
        command: str,
        source: str,
    ) -> None:
        transport = client.get_transport()
        if transport is None:
            raise RuntimeError("SSH transport is unavailable")
        self.channel = transport.open_session(timeout=10)
        self.channel.settimeout(1.0)
        self.channel.exec_command(command)
        self.channel.sendall(source.encode("utf-8"))
        self.channel.shutdown_write()
        self.output = bytearray()

    def pump(self) -> str:
        while self.channel.recv_ready():
            self.output.extend(self.channel.recv(65536))
        while self.channel.recv_stderr_ready():
            self.output.extend(self.channel.recv_stderr(65536))
        return self.output.decode("utf-8", errors="replace")

    def wait_for(self, marker: str, seconds: float) -> str:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            text = self.pump()
            if marker in text:
                return text
            if self.channel.exit_status_ready():
                break
            time.sleep(0.02)
        raise RuntimeError(f"runtime stream did not reach {marker}\n{self.pump()}")

    def stop(self) -> None:
        if not self.channel.exit_status_ready():
            self.channel.close()

    def finish(self, seconds: float) -> tuple[int | None, str]:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.pump()
            if self.channel.exit_status_ready():
                code = self.channel.recv_exit_status()
                return code, self.pump()
            time.sleep(0.05)
        return None, self.pump()


def read_command(
    client: paramiko.SSHClient,
    script: str,
    timeout: float = 12.0,
) -> tuple[int, str]:
    _stdin, stdout, stderr = client.exec_command(
        "bash -lc " + shlex.quote(script),
        timeout=timeout,
    )
    output = stdout.read() + stderr.read()
    return stdout.channel.recv_exit_status(), output.decode("utf-8", errors="replace")


def main(
    argv: list[str] | None = None,
    emit: Callable[[str], None] | None = None,
) -> int:
    def output(value: object = "", *, end: str = "\n") -> None:
        text = str(value)
        if emit is None:
            print(text, end=end, flush=True)
            return
        for line in (text + end).splitlines():
            emit(line)

    parser = argparse.ArgumentParser(
        description="Runtime-only 106 ROS to 103 isolator feedback bridge."
    )
    parser.add_argument("--stage", choices=("probe", "move"), default="probe")
    parser.add_argument(
        "--profile",
        choices=("smoke", "limit"),
        default="smoke",
        help="smoke is bounded motion; limit is one-target guarded calibration",
    )
    parser.add_argument("--identity-host", default="10.21.41.1")
    parser.add_argument("--identity-address", default="10.21.33.103")
    parser.add_argument("--port", type=int, default=38192)
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), default=1)
    parser.add_argument(
        "--target-joint",
        type=int,
        choices=(1, 2, 3),
        default=1,
    )
    parser.add_argument(
        "--joints-mask",
        type=lambda text: int(text, 0),
        help="bit0=J1 bit1=J2 bit2=J3; J4 is forbidden",
    )
    parser.add_argument("--position-amplitude", type=float, default=0.350)
    parser.add_argument("--position-frequency", type=float, default=0.100)
    parser.add_argument("--trajectory-blend-seconds", type=float, default=2.0)
    parser.add_argument("--limit-speed", type=float, default=0.10)
    parser.add_argument("--max-travel", type=float, default=0.80)
    parser.add_argument("--approach-seconds", type=float, default=8.0)
    parser.add_argument(
        "--hold-coupled-companion",
        action="store_true",
        help=(
            "for J2/J3 only, select mask 0x6 while the non-target coupled "
            "joint holds its fresh startup position"
        ),
    )
    parser.add_argument(
        "--hold-unselected-joints",
        action="store_true",
        help="actively hold the other 15 joints at their startup positions",
    )
    parser.add_argument(
        "--temporary-isolator",
        action="store_true",
        help=(
            "compile the PC-owned isolator into anonymous robot RAM; "
            "the image disappears when the process exits"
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
            "repeat each isolated active frame; bounded to two for "
            "diagnosing competing control traffic"
        ),
    )
    parser.add_argument("--minimum-target-range", type=float, default=0.300)
    parser.add_argument(
        "--feedback-owner",
        choices=("existing-sniffer", "streamed-writer"),
        default="existing-sniffer",
        help=(
            "existing-sniffer performs the raw handoff; streamed-writer keeps "
            "the continuously updating ROS bridge for the whole guarded run"
        ),
    )
    parser.add_argument(
        "--exclusive-mode",
        choices=("shared", "pause"),
        default="shared",
        help=(
            "shared leaves motion_master running; pause temporarily suspends it "
            "under the existing supervisor and always resumes it during cleanup"
        ),
    )
    parser.add_argument(
        "--bypass-vendor-gain-gate",
        action="store_true",
        help=(
            "direct-writer J1 smoke only: begin from the fresh feedback center "
            "without waiting for the vendor's low-Kp ramp"
        ),
    )
    parser.add_argument(
        "--use-vendor-command-center",
        action="store_true",
        help=(
            "pause/direct-writer J1 only: retain the original factory command "
            "coordinate center instead of substituting the feedback angle"
        ),
    )
    parser.add_argument(
        "--use-factory-trajectory",
        action="store_true",
        help="pause/direct-writer J1 only: preserve the vendor J1 slot byte-for-byte",
    )
    parser.add_argument("--torque-soft", type=float, default=18.0)
    parser.add_argument("--torque-hard", type=float, default=25.0)
    args = parser.parse_args(argv)
    if not 4.0 <= args.seconds <= 30.0:
        parser.error("--seconds must be between 4 and 30")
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
    if not 0.02 <= args.position_amplitude <= 1.000:
        parser.error("--position-amplitude must be between 0.02 and 1.00 rad")
    if not 0.02 <= args.position_frequency <= 0.100:
        parser.error("--position-frequency must be between 0.02 and 0.10 Hz")
    if not 0.0 <= args.trajectory_blend_seconds <= 5.0:
        parser.error("--trajectory-blend-seconds must be between 0 and 5 seconds")
    if not 0.10 <= args.limit_speed <= 0.20:
        parser.error("--limit-speed must be between 0.10 and 0.20")
    if not 0.20 <= args.max_travel <= 1.00:
        parser.error("--max-travel must be between 0.20 and 1.00")
    if not 4.0 <= args.approach_seconds <= 12.0:
        parser.error("--approach-seconds must be between 4 and 12")
    if not 0.005 <= args.minimum_target_range <= args.position_amplitude:
        parser.error(
            "--minimum-target-range must be between 0.005 and the amplitude"
        )
    if not 14.0 <= args.torque_soft <= args.torque_hard <= 30.0:
        parser.error("torque thresholds must satisfy 14 <= soft <= hard <= 30")
    if args.bypass_vendor_gain_gate and (
        args.feedback_owner != "streamed-writer"
        or args.target_joint != 1
        or joints_mask != 0x1
    ):
        parser.error(
            "--bypass-vendor-gain-gate requires streamed-writer and J1-only"
        )
    if args.use_vendor_command_center and (
        args.feedback_owner != "streamed-writer"
        or args.exclusive_mode != "pause"
        or args.profile != "smoke"
        or args.target_joint != 1
        or joints_mask != 0x1
        or not args.bypass_vendor_gain_gate
    ):
        parser.error(
            "--use-vendor-command-center requires pause, streamed-writer, "
            "smoke, J1-only, and --bypass-vendor-gain-gate"
        )
    if args.use_factory_trajectory and (
        args.feedback_owner != "streamed-writer"
        or args.exclusive_mode != "pause"
        or args.profile != "smoke"
        or args.target_joint != 1
        or joints_mask != 0x1
        or args.bypass_vendor_gain_gate
        or args.use_vendor_command_center
    ):
        parser.error(
            "--use-factory-trajectory requires pause, streamed-writer, "
            "smoke, J1-only, without synthetic-center options"
        )
    if args.hold_unselected_joints and (
        args.feedback_owner != "streamed-writer"
        or args.exclusive_mode != "pause"
        or not args.temporary_isolator
    ):
        parser.error(
            "--hold-unselected-joints requires pause, streamed-writer, "
            "and --temporary-isolator"
        )
    if args.temporary_isolator and not args.hold_unselected_joints:
        parser.error(
            "--temporary-isolator is restricted to --hold-unselected-joints"
        )
    settings = load_cd1_connection_defaults()
    identity = connect(args.identity_host, settings)
    control = connect(str(settings["host"]), settings)
    motion_mutex: int | None = None
    if args.stage == "move":
        try:
            motion_mutex = acquire_motion_mutex()
            output(f"PC_MOTION_MUTEX_ACQUIRED name={MUTEX_NAME}")
        except BaseException:
            control.close()
            identity.close()
            raise
    writer: StreamedProcess | None = None
    source: StreamedProcess | None = None
    try:
        if args.stage == "move":
            output(identity_preflight(identity))
            output(feedback_preflight())
        preflight = (
            "test \"$(systemctl is-active motion_master.service)\" = active; "
            "test \"$(systemctl is-active robot_server.service)\" = active; "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\"; "
            f"rm -f {shlex.quote(SHM_PATH)} "
            f"{shlex.quote(BRIDGE_HANDOFF)} "
            f"{shlex.quote(BRIDGE_RELEASED)} "
            f"{shlex.quote(BRIDGE_SNIFFER_PID)}; "
            "echo BRIDGE_IDENTITY_PREFLIGHT_OK"
        )
        code, output = read_command(identity, preflight)
        if code != 0 or "BRIDGE_IDENTITY_PREFLIGHT_OK" not in output:
            raise RuntimeError("identity bridge preflight failed\n" + output)
        runtime_seconds = args.seconds + (12.0 if args.stage == "move" else 3.0)
        source_seconds = args.seconds + (8.0 if args.stage == "move" else 3.0)
        writer_command = (
            "exec python3 -u - "
            f"--bind {shlex.quote(args.identity_address)} "
            f"--port {args.port} --seconds {runtime_seconds:.3f} "
            f"--handoff-marker {shlex.quote(BRIDGE_HANDOFF)} "
            f"--released-marker {shlex.quote(BRIDGE_RELEASED)}"
        )
        writer = StreamedProcess(identity, writer_command, WRITER.read_text(encoding="utf-8"))
        writer.wait_for("ROS_FEEDBACK_WRITER_READY", 4.0)
        source_script = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "exec python3 -u - "
            f"--destination {shlex.quote(args.identity_address)} "
            f"--port {args.port} --seconds {source_seconds:.3f} "
            f"--watch-leg {args.leg} --watch-joint {args.target_joint}"
        )
        source = StreamedProcess(
            control,
            "bash -lc " + shlex.quote(source_script),
            SOURCE.read_text(encoding="utf-8"),
        )
        source.wait_for("ROS_FEEDBACK_SOURCE_ACTIVE", 6.0)
        writer.wait_for("ROS_FEEDBACK_WRITER_ACTIVE", 3.0)
        if args.stage == "move":
            factory_args = argparse.Namespace(
                seconds=args.seconds,
                leg=args.leg,
                target_joint=args.target_joint,
                joints_mask=joints_mask,
                position_amplitude=args.position_amplitude,
                position_frequency=args.position_frequency,
                trajectory_blend_seconds=args.trajectory_blend_seconds,
                hold_coupled_companion=args.hold_coupled_companion,
                hold_unselected_joints=args.hold_unselected_joints,
                temporary_isolator=args.temporary_isolator,
                start_reverse=args.start_reverse,
                active_command_burst=args.active_command_burst,
                bypass_vendor_gain_gate=args.bypass_vendor_gain_gate,
                use_vendor_command_center=args.use_vendor_command_center,
                use_factory_trajectory=args.use_factory_trajectory,
                profile=args.profile,
                exclusive_mode=args.exclusive_mode,
                limit_speed=args.limit_speed,
                max_travel=args.max_travel,
                approach_seconds=args.approach_seconds,
                torque_soft=args.torque_soft,
                torque_hard=args.torque_hard,
                feedback_mode=(
                    "ros_bridge_direct"
                    if args.feedback_owner == "streamed-writer"
                    else "ros_bridge"
                ),
            )
            motion_script = build_motion_script(factory_args)
            streamed_script = bool(args.temporary_isolator)
            motion_code, motion_output = run_command(
                identity,
                (
                    "sudo -S -p '' sh -s"
                    if streamed_script
                    else "sudo -S -p '' sh -c " + shlex.quote(motion_script)
                ),
                timeout=int(args.seconds) + 55,
                stdin_text=(
                    str(settings["sudo_password"]) + "\n" + motion_script + "\n"
                    if streamed_script
                    else str(settings["sudo_password"]) + "\n"
                ),
            )
            output(f"ROS_BRIDGE_FACTORY_EXIT={motion_code}")
            output(motion_output)
            source_code, source_text = source.finish(args.seconds + 15.0)
            _writer_code, writer_text = writer.finish(5.0)
            output(f"ROS_FEEDBACK_SOURCE_EXIT={source_code}")
        else:
            time.sleep(min(3.0, args.seconds - 2.0))
            source_text = source.pump()
            writer_text = writer.pump()
            motion_code = 0
            motion_output = ""
        output(source_text, end="")
        output(writer_text, end="")
        if args.stage == "probe":
            code, snapshot = read_command(
                identity,
                "python3 -c "
                + shlex.quote(
                    "import os,struct,time;"
                    f"p={SHM_PATH!r};"
                    "b=open(p,'rb').read(24);"
                    "q,t,n,_=struct.unpack('<QQII',b);"
                    "print(f'BRIDGE_SHM_SNAPSHOT sequence={q} size={n} "
                    "age_ms={(time.monotonic_ns()-t)/1e6:.3f}')"
                ),
            )
        else:
            code = 0
            snapshot = (
                "BRIDGE_SHM_SNAPSHOT skipped=move "
                "reason=root_runtime_cleanup_completed\n"
            )
        output(snapshot, end="")
        bridge_ok = (
            code == 0
            and "ROS_FEEDBACK_SOURCE_ACTIVE" in source_text
            and "ROS_FEEDBACK_WRITER_ACTIVE" in writer_text
            and "BRIDGE_SHM_SNAPSHOT" in snapshot
            and (
                args.stage == "probe"
                or (
                    (
                        args.feedback_owner == "existing-sniffer"
                        and "ROS_FEEDBACK_HANDOFF_ACTIVE" in motion_output
                    )
                    or (
                        args.feedback_owner == "streamed-writer"
                        and "ROS_FEEDBACK_STREAM_DIRECT_ACTIVE "
                        "source=streamed_writer" in motion_output
                    )
                )
                and (
                    "ROS_FEEDBACK_BRIDGE_RUNTIME_CLEAN owner=root"
                    in motion_output
                    and "NO_DEPLOY_RUNTIME_CLEAN" in motion_output
                )
            )
        )
        if args.stage == "probe":
            output(
                "ROS_FEEDBACK_BRIDGE_PROBE="
                + (
                    "PASS persistent_robot_write=0 motion_command=0"
                    if bridge_ok
                    else "FAIL"
                ),
            )
            return 0 if bridge_ok else 3
        sniff_results = [
            (int(leg), int(joint), float(travel), float(torque))
            for leg, joint, travel, torque in re.findall(
                r"SNIFF_RESULT leg=(\d+) joint=(\d+) .*?"
                r"range=([0-9.]+).*?torque_abs_max=([0-9.]+)",
                motion_output,
            )
        ]
        source_results = [
            (int(leg), int(joint), float(travel), float(torque))
            for leg, joint, travel, torque in re.findall(
                r"ROS_FEEDBACK_RESULT leg=(\d+) joint=(\d+) .*?"
                r"range=([0-9.]+) torque_abs_max=([0-9.]+)",
                source_text,
            )
        ]
        results = sniff_results if len(sniff_results) == 16 else source_results
        target = next(
            (
                item
                for item in results
                if item[0:2] == (args.leg, args.target_joint)
            ),
            None,
        )
        target_range = target[2] if target else 0.0
        target_torque = target[3] if target else 0.0
        selected_joints = tuple(
            joint
            for joint in (1, 2, 3)
            if joints_mask & (1 << (joint - 1))
        )
        selected_slots = {(args.leg, joint) for joint in selected_joints}
        other_ranges = [
            travel
            for leg, joint, travel, _torque in results
            if (leg, joint) not in selected_slots
        ]
        other_max = max(other_ranges, default=0.0)
        unselected_body_max = max(
            (
                travel
                for leg, joint, travel, _torque in results
                if (leg, joint) not in selected_slots and joint != 4
            ),
            default=0.0,
        )
        wheel_max = max(
            (travel for _leg, joint, travel, _torque in results if joint == 4),
            default=0.0,
        )
        feedback_route_marker = (
            "ROS_FEEDBACK_HANDOFF_ACTIVE"
            if args.feedback_owner == "existing-sniffer"
            else "ROS_FEEDBACK_STREAM_DIRECT_ACTIVE source=streamed_writer"
        )
        common_motion_passed = (
            bridge_ok
            and motion_code in (0, 124, 130)
            and feedback_route_marker in motion_output
            and "ISOLATOR_FEEDBACK_SHARED_ACTIVE valid=0xffff" in motion_output
            and "ISOLATOR_ARMED " in motion_output
            and "feedback_mask=0xffff" in motion_output
            and "ISOLATED_MOTION_BEGIN" in motion_output
            and "ISOLATED_MOTION_END" in motion_output
            and "TORQUE_GUARD_FEEDBACK_LOST" not in motion_output
            and len(results) == 16
            and target_range >= args.minimum_target_range
            and unselected_body_max <= 0.010
            and wheel_max <= 0.006
        )
        verdict_reason = "generic_single_leg_checks"
        if args.leg == 3:
            verdict_log = motion_output
            if len(sniff_results) != 16:
                verdict_log += "\n" + re.sub(
                    r"^ROS_FEEDBACK_RESULT ",
                    "SNIFF_RESULT ",
                    source_text,
                    flags=re.MULTILINE,
                )
            verdict = evaluate_leg3_isolation(
                verdict_log,
                targets=selected_joints,
                minimum_target_range=args.minimum_target_range,
                maximum_target_torque=args.torque_hard,
            )
            moved = common_motion_passed and verdict.passed
            verdict_reason = verdict.reason
        else:
            moved = common_motion_passed
        output(
            f"NEW_DOG_LEG{args.leg}_J{args.target_joint}_RESULT="
            f"{'PASS' if moved else 'FAIL'} "
            f"joints_mask=0x{joints_mask:x} verdict={verdict_reason} "
            f"range={target_range:.6f}rad torque_abs_max={target_torque:.6f}Nm "
            f"other15_range_max={other_max:.6f}rad "
            f"unselected_body_max={unselected_body_max:.6f}rad "
            f"wheel_max={wheel_max:.6f}rad samples={len(results)}/16 "
            f"feedback_owner={args.feedback_owner} "
            "persistent_robot_write=0",
        )
        return 0 if moved else 4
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
                f"rm -f -- {shlex.quote(SHM_PATH)} "
                f"{shlex.quote(BRIDGE_HANDOFF)} "
                f"{shlex.quote(BRIDGE_RELEASED)} "
                f"{shlex.quote(BRIDGE_SNIFFER_PID)}; "
                f"test ! -e {shlex.quote(SHM_PATH)}; "
                "echo ROS_FEEDBACK_BRIDGE_ROOT_CLEAN"
            )
            code, cleanup = run_command(
                identity,
                "sudo -S -p '' sh -c " + shlex.quote(cleanup_script),
                timeout=12,
                stdin_text=str(settings["sudo_password"]) + "\n",
            )
            output(cleanup, end="")
            if code != 0 or "ROS_FEEDBACK_BRIDGE_ROOT_CLEAN" not in cleanup:
                output("ROS_FEEDBACK_BRIDGE_CLEAN_FAILED")
        finally:
            control.close()
            identity.close()
            if motion_mutex is not None:
                release_motion_mutex(motion_mutex)
                output(f"PC_MOTION_MUTEX_RELEASED name={MUTEX_NAME}")


if __name__ == "__main__":
    raise SystemExit(main())
