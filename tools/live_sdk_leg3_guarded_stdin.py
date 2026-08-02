from __future__ import annotations

import ctypes
import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


MUTEX_NAME = "Global\\Codex_CD1_Official_SDK_Motion"
WAIT_OBJECT_0 = 0
# Field feedback from 2026-07-31 invalidated the assumed SDK-slot-to-physical-
# joint isolation: the supposed leg-1 J1 test moved four joints together.
# This launcher therefore performs only a 0.002-rad identity-preserving mapping
# pulse. It is not an automatic-zero or normal leg-motion entry point.
MAPPING_PULSE_ONLY = True
# Read-only disassembly of S10 PRO-029 motion_master on 2026-07-31 proved that
# SdkControlState::HandleCMD rejects every /JOINTS_CMD whose array length is
# not exactly 16. It then copies kp/position/kd/velocity/torque by array order;
# data_id, name and the caller's control_word are not used for slot isolation.
# Therefore the official SDK cannot publish only leg-3 J1/J2/J3, and entering
# it necessarily takes control of all four J4 slots. Two field attempts moved
# all four wheels before the requested leg-3 displacement began. Keep this
# path locked; a genuinely per-slot manufacturer interface is required.
LIVE_OPERATION_ENABLED = False

KERNEL32 = ctypes.WinDLL("kernel32", use_last_error=True)
KERNEL32.CreateMutexW.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_wchar_p]
KERNEL32.CreateMutexW.restype = ctypes.c_void_p
KERNEL32.WaitForSingleObject.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
KERNEL32.WaitForSingleObject.restype = ctypes.c_uint32
KERNEL32.ReleaseMutex.argtypes = [ctypes.c_void_p]
KERNEL32.ReleaseMutex.restype = ctypes.c_int
KERNEL32.CloseHandle.argtypes = [ctypes.c_void_p]
KERNEL32.CloseHandle.restype = ctypes.c_int

REMOTE_SOURCE = r'''from __future__ import annotations

import math
import statistics
import sys
import time

import rclpy
from drdds.msg import JointsData, JointsDataCmd
from drdds.srv import StdSrvInt32
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


JOINT_COUNT = 16
TARGET_INDEX = 8  # leg 3, joint 1
RATE_HZ = 100
AMPLITUDE = 0.002
RAMP_SECONDS = 1.0
HOLD_KP = 400.0
HOLD_KD = 20.0
TARGET_KP = 1000.0
TARGET_KD = 50.0
SOFT_TORQUE_NM = 8.0
HARD_TORQUE_NM = 14.0
POSITION_ENVELOPE = 0.006
NON_TARGET_ENVELOPE = 0.004
WHEEL_ENVELOPE = 0.050
FEEDBACK_TIMEOUT = 0.25
HOLD_ONLY_VALIDATION = True


class GuardedLeg3(Node):
    def __init__(self) -> None:
        super().__init__("pc_leg3_j1_guarded")
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.publisher = self.create_publisher(JointsDataCmd, "/JOINTS_CMD", qos)
        self.create_subscription(JointsData, "/JOINTS_DATA", self.feedback, qos)
        self.create_subscription(JointsData, "/JOINTS_DATA_10HZ", self.feedback, qos)
        self.sdk = self.create_client(StdSrvInt32, "/SDK_MODE")
        self.power = self.create_client(StdSrvInt32, "/JOINTS/POWER")
        self.timer = self.create_timer(1.0 / RATE_HZ, self.publish)
        self.latest_positions: list[float] | None = None
        self.latest_velocities: list[float] | None = None
        self.latest_torques: list[float] | None = None
        self.latest_status: list[int] | None = None
        self.latest_at = 0.0
        self.feedback_frames = 0
        self.base: list[float] | None = None
        self.max_displacements = [0.0] * JOINT_COUNT
        self.offset = 0.0
        self.offset_velocity = 0.0
        self.phase = "idle"
        self.published = 0

    def feedback(self, msg: JointsData) -> None:
        joints = msg.data.joints_data
        if len(joints) != JOINT_COUNT:
            return
        positions = [float(joint.position) for joint in joints]
        velocities = [float(joint.velocity) for joint in joints]
        torques = [float(joint.torque) for joint in joints]
        if not all(
            math.isfinite(value)
            for values in (positions, velocities, torques)
            for value in values
        ):
            return
        self.latest_positions = positions
        self.latest_velocities = velocities
        self.latest_torques = torques
        self.latest_status = [int(joint.status_word) for joint in joints]
        self.latest_at = time.monotonic()
        self.feedback_frames += 1
        if self.base is not None:
            for index, position in enumerate(positions):
                self.max_displacements[index] = max(
                    self.max_displacements[index],
                    abs(position - self.base[index]),
                )

    def publish(self) -> None:
        if self.base is None or self.phase == "idle":
            return
        msg = JointsDataCmd()
        msg.header.frame_id = self.published
        msg.header.stamp = self.get_clock().now().to_msg()
        for index, joint in enumerate(msg.data.joints_data):
            # The official SDK sample and the previously working PC program
            # use the fixed array index. Feedback data_id is a changing frame
            # value and repeats across joints; it is not a command-slot id.
            joint.data_id = index
            joint.torque = 0.0
            joint.velocity = 0.0
            if self.phase == "release":
                joint.control_word = 0
                joint.position = 0.0
                joint.kp = 0.0
                joint.kd = 0.0
                continue
            joint.control_word = 1
            joint.position = self.base[index]
            if index % 4 == 3:
                # Keep every J4 at the just-sampled position during the global
                # SDK handover. Zero gain was proven to free-roll all wheels.
                joint.kp = 8.0
                joint.kd = 0.8
            else:
                joint.kp = HOLD_KP
                joint.kd = HOLD_KD
            if index == TARGET_INDEX:
                joint.position += self.offset
                joint.velocity = self.offset_velocity
                joint.kp = TARGET_KP
                joint.kd = TARGET_KD
        self.publisher.publish(msg)
        self.published += 1

    def spin_for(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.005)

    def wait_feedback(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if (
                self.latest_positions is not None
                and self.feedback_frames >= 3
                and time.monotonic() - self.latest_at <= FEEDBACK_TIMEOUT
            ):
                return
        raise RuntimeError("no fresh 16-joint feedback")

    def call(self, client: object, command: int, seconds: float = 5.0) -> int:
        if not client.wait_for_service(timeout_sec=seconds):
            raise RuntimeError(f"service unavailable command={command}")
        request = StdSrvInt32.Request()
        request.command = command
        future = client.call_async(request)
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self, timeout_sec=0.01)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"service timeout command={command}")
        return int(future.result().result)

    def guard_reason(self, baseline_torque: float) -> str | None:
        if (
            self.latest_positions is None
            or self.latest_velocities is None
            or self.latest_torques is None
            or self.latest_status is None
        ):
            return "feedback_missing"
        age = time.monotonic() - self.latest_at
        if age > FEEDBACK_TIMEOUT:
            return f"feedback_stale age={age:.3f}s"
        if any(status != 1 for status in self.latest_status):
            return "joint_status_not_ready"
        position = self.latest_positions[TARGET_INDEX]
        torque = abs(self.latest_torques[TARGET_INDEX])
        if abs(position - self.base[TARGET_INDEX]) > POSITION_ENVELOPE:
            return f"position_envelope position={position:.6f}"
        for index, actual in enumerate(self.latest_positions):
            if index == TARGET_INDEX:
                continue
            envelope = (
                WHEEL_ENVELOPE if index % 4 == 3 else NON_TARGET_ENVELOPE
            )
            displacement = abs(actual - self.base[index])
            if displacement > envelope:
                return (
                    f"non_target_motion index={index} "
                    f"displacement={displacement:.6f}"
                )
        if torque >= HARD_TORQUE_NM:
            return f"hard_torque torque={torque:.6f}"
        if torque >= SOFT_TORQUE_NM:
            return f"soft_torque torque={torque:.6f}"
        if (
            torque - baseline_torque >= 4.0
            and abs(self.latest_velocities[TARGET_INDEX]) <= 0.02
        ):
            return f"resistance_rise torque={torque:.6f}"
        return None


def smooth(progress: float) -> tuple[float, float]:
    progress = min(1.0, max(0.0, progress))
    value = 0.5 * (1.0 - math.cos(math.pi * progress))
    derivative = 0.5 * math.pi * math.sin(math.pi * progress)
    return value, derivative


def main() -> int:
    rclpy.init()
    node = GuardedLeg3()
    sdk_owned = False
    result = 1
    try:
        node.wait_feedback(5.0)
        assert node.latest_positions is not None
        assert node.latest_torques is not None
        print(
            "FEEDBACK_READY "
            f"frames={node.feedback_frames} "
            f"position={node.latest_positions[TARGET_INDEX]:.6f} "
            f"torque={node.latest_torques[TARGET_INDEX]:.6f}",
            flush=True,
        )
        power_result = node.call(node.power, 1)
        print(f"POWER_RESULT={power_result}", flush=True)
        if power_result != 0:
            raise RuntimeError(f"joint power rejected result={power_result}")

        node.base = list(node.latest_positions)
        entry_torque = abs(node.latest_torques[TARGET_INDEX])
        node.phase = "hold"
        node.spin_for(0.35)
        sdk_result = node.call(node.sdk, RATE_HZ)
        print(f"SDK_ENTER result={sdk_result} expected={RATE_HZ}", flush=True)
        if sdk_result != RATE_HZ:
            raise RuntimeError(f"SDK entry rejected result={sdk_result}")
        sdk_owned = True
        entry_deadline = time.monotonic() + 0.45
        while time.monotonic() < entry_deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            entry_guard = node.guard_reason(entry_torque)
            if entry_guard is not None:
                raise RuntimeError(f"SDK_ENTRY_GUARD {entry_guard}")
        node.wait_feedback(1.0)
        assert node.latest_positions is not None
        assert node.latest_torques is not None
        node.base = list(node.latest_positions)

        samples: list[float] = []
        baseline_deadline = time.monotonic() + 0.35
        while time.monotonic() < baseline_deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            if node.latest_torques is not None:
                samples.append(abs(node.latest_torques[TARGET_INDEX]))
        baseline_torque = statistics.median(samples) if samples else 0.0
        if HOLD_ONLY_VALIDATION:
            print(
                "HOLD_ONLY_BEGIN selected_offset=0 "
                f"target_kp={TARGET_KP:.0f} target_kd={TARGET_KD:.0f} "
                "wheel_kp=8 wheel_kd=0.8",
                flush=True,
            )
            hold_guard: str | None = None
            hold_deadline = time.monotonic() + 0.60
            while time.monotonic() < hold_deadline:
                rclpy.spin_once(node, timeout_sec=0.005)
                hold_guard = node.guard_reason(baseline_torque)
                if hold_guard is not None:
                    print(
                        f"HOLD_ONLY_GUARD reason={hold_guard}",
                        flush=True,
                    )
                    break
            body_max = max(
                displacement
                for index, displacement in enumerate(node.max_displacements)
                if index % 4 != 3
            )
            wheel_max = max(
                displacement
                for index, displacement in enumerate(node.max_displacements)
                if index % 4 == 3
            )
            print(
                "HOLD_ONLY_RESULT "
                f"stable={int(hold_guard is None)} "
                f"body_max={body_max:.6f} wheel_max={wheel_max:.6f}",
                flush=True,
            )
            result = 0 if hold_guard is None else 2
            return result
        print(
            "MAPPING_PULSE_BEGIN candidate_slot=8 candidate=leg3-joint1 "
            f"base={node.base[TARGET_INDEX]:.6f} amplitude={AMPLITUDE:.6f} "
            f"rate={RATE_HZ} kp={TARGET_KP:.0f} kd={TARGET_KD:.0f} "
            f"baseline_torque={baseline_torque:.6f}",
            flush=True,
        )

        triggered: str | None = None
        motion_started = time.monotonic()
        next_log = motion_started
        while time.monotonic() - motion_started < 2.0 * RAMP_SECONDS:
            now = time.monotonic()
            elapsed = now - motion_started
            if elapsed <= RAMP_SECONDS:
                value, derivative = smooth(elapsed / RAMP_SECONDS)
                node.offset = AMPLITUDE * value
                node.offset_velocity = AMPLITUDE * derivative / RAMP_SECONDS
            else:
                value, derivative = smooth(
                    (elapsed - RAMP_SECONDS) / RAMP_SECONDS
                )
                node.offset = AMPLITUDE * (1.0 - value)
                node.offset_velocity = -AMPLITUDE * derivative / RAMP_SECONDS
            rclpy.spin_once(node, timeout_sec=0.005)
            triggered = node.guard_reason(baseline_torque)
            if triggered is not None:
                print(f"GUARD_TRIGGER reason={triggered}", flush=True)
                break
            if now >= next_log and node.latest_positions is not None:
                assert node.latest_torques is not None
                assert node.latest_velocities is not None
                print(
                    "LIVE "
                    f"target={node.base[TARGET_INDEX] + node.offset:.6f} "
                    f"actual={node.latest_positions[TARGET_INDEX]:.6f} "
                    f"torque={node.latest_torques[TARGET_INDEX]:.6f} "
                    f"velocity={node.latest_velocities[TARGET_INDEX]:.6f}",
                    flush=True,
                )
                next_log = now + 0.25

        return_offset = node.offset
        return_started = time.monotonic()
        while time.monotonic() - return_started < 0.60:
            elapsed = time.monotonic() - return_started
            value, derivative = smooth(elapsed / 0.60)
            node.offset = return_offset * (1.0 - value)
            node.offset_velocity = -return_offset * derivative / 0.60
            rclpy.spin_once(node, timeout_sec=0.005)
            if (
                node.latest_torques is not None
                and abs(node.latest_torques[TARGET_INDEX]) >= HARD_TORQUE_NM
            ):
                print(
                    "GUARD_RELEASE "
                    f"torque={node.latest_torques[TARGET_INDEX]:.6f}",
                    flush=True,
                )
                break
        node.offset = 0.0
        node.offset_velocity = 0.0
        node.spin_for(0.25)
        assert node.latest_positions is not None
        assert node.latest_torques is not None
        print(
            "MAPPING_PULSE_END "
            f"position={node.latest_positions[TARGET_INDEX]:.6f} "
            f"torque={node.latest_torques[TARGET_INDEX]:.6f} "
            f"guarded={int(triggered is not None)}",
            flush=True,
        )
        for index, displacement in enumerate(node.max_displacements):
            print(
                "MAPPING_DISPLACEMENT "
                f"slot={index} leg={index // 4 + 1} joint={index % 4 + 1} "
                f"range_from_base={displacement:.6f}",
                flush=True,
            )
        target_moved = node.max_displacements[TARGET_INDEX] >= 0.001
        other_body_max = max(
            displacement
            for index, displacement in enumerate(node.max_displacements)
            if index != TARGET_INDEX and index % 4 != 3
        )
        isolated = (
            triggered is None
            and target_moved
            and other_body_max <= 0.001
        )
        print(
            "MAPPING_RESULT "
            f"isolated={int(isolated)} target_moved={int(target_moved)} "
            f"other_body_max={other_body_max:.6f}",
            flush=True,
        )
        result = 0 if isolated else 2
    except Exception as exc:
        print(f"ERROR {type(exc).__name__}: {exc}", flush=True)
        result = 1
    finally:
        if node.base is not None:
            node.offset = 0.0
            node.offset_velocity = 0.0
            node.phase = "release"
            node.spin_for(0.20)
        if sdk_owned:
            try:
                print(f"SDK_EXIT result={node.call(node.sdk, 0)}", flush=True)
            except Exception as exc:
                print(f"SDK_EXIT_ERROR {type(exc).__name__}: {exc}", flush=True)
                result = 1
        node.destroy_node()
        rclpy.shutdown()
    return result


if __name__ == "__main__":
    sys.exit(main())
'''


def acquire_mutex() -> int:
    handle = KERNEL32.CreateMutexW(None, False, MUTEX_NAME)
    if not handle:
        raise OSError("failed to create the PC motion mutex")
    result = KERNEL32.WaitForSingleObject(handle, 0)
    if result != WAIT_OBJECT_0:
        KERNEL32.CloseHandle(handle)
        raise RuntimeError("another PC joint-control task owns the motion mutex")
    return int(handle)


def main() -> int:
    if not LIVE_OPERATION_ENABLED:
        print(
            "MOTION_REFUSED reason=official_sdk_requires_exactly_16_slots "
            "and_moved_all_four_j4 "
            "action=offline_analysis_only",
            flush=True,
        )
        return 2
    mutex = acquire_mutex()
    client = None
    cleanup_sdk = False
    try:
        client, profile = connect(False)
        preflight = (
            "test -z \"$(pgrep -f "
            "'[p]ython3 -u - --cd1-leg3-guarded|"
            "[r]os2 topic pub.*JOINTS_CMD|"
            "[s]wing_leg_run|[A]utoSetHome2' 2>/dev/null)\"; "
            "load1=$(cut -d' ' -f1 /proc/loadavg); cpus=$(nproc); "
            "awk -v load=\"$load1\" -v cpus=\"$cpus\" "
            "'BEGIN { exit !(load <= cpus * 2.0) }'; "
            "echo OFFICIAL_SDK_CHANNEL_IDLE load1=$load1 cpus=$cpus"
        )
        code, output = run_command(client, preflight, timeout=10)
        print(f"PREFLIGHT_EXIT={code}\n{output}", flush=True)
        if code != 0 or "OFFICIAL_SDK_CHANNEL_IDLE" not in output:
            raise RuntimeError("official SDK channel is busy or resource guard refused")

        ros = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "exec timeout --signal=INT --kill-after=2s 14s "
            "python3 -u - --cd1-leg3-guarded"
        )
        code, output = run_command(
            client,
            "bash -lc " + shlex.quote(ros),
            timeout=18,
            stdin_text=REMOTE_SOURCE,
        )
        print(f"LEG3_GUARDED_EXIT={code}\n{output}", flush=True)
        cleanup_sdk = "SDK_EXIT result=0" not in output
        return code
    finally:
        if client is not None and cleanup_sdk:
            ros_exit = (
                "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
                "timeout 5 ros2 service call /SDK_MODE "
                "drdds/srv/StdSrvInt32 '{command: 0}' 2>&1"
            )
            cleanup_code, cleanup_output = run_command(
                client,
                "bash -lc " + shlex.quote(ros_exit),
                timeout=8,
            )
            print(
                f"SDK_CLEANUP_EXIT={cleanup_code}\n{cleanup_output}",
                flush=True,
            )
        if client is not None:
            client.close()
        KERNEL32.ReleaseMutex(mutex)
        KERNEL32.CloseHandle(mutex)


if __name__ == "__main__":
    raise SystemExit(main())
