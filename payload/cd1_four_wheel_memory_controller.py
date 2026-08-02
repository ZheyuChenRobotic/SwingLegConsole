#!/usr/bin/env python3
"""Four-J4 feedback-clamped position ramp, streamed over stdin without files."""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from drdds.msg import JointsData, JointsDataCmd
from drdds.srv import StdSrvInt32
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


JOINT_COUNT = 16
WHEEL_INDICES = (3, 7, 11, 15)


class FourWheelController(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("cd1_four_wheel_memory_controller")
        self.args = args
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.publisher = None
        self.power_client = None
        self.sdk_client = None
        if not args.read_only:
            self.publisher = self.create_publisher(
                JointsDataCmd, "/JOINTS_CMD", qos
            )
            self.power_client = self.create_client(
                StdSrvInt32, "/JOINTS/POWER"
            )
            self.sdk_client = self.create_client(StdSrvInt32, "/SDK_MODE")
        self.create_subscription(
            JointsData, "/JOINTS_DATA", self.on_feedback, qos
        )
        self.create_subscription(
            JointsData, "/JOINTS_DATA_10HZ", self.on_feedback_10hz, qos
        )
        self.positions: list[float] | None = None
        self.velocities: list[float] | None = None
        self.torques: list[float] | None = None
        self.data_ids: list[int] | None = None
        self.status: list[int] | None = None
        self.feedback_at = 0.0
        self.primary_feedback_at = 0.0
        self.targets: list[float] | None = None
        self.hold_positions: list[float] | None = None
        self.minimum = [math.inf] * JOINT_COUNT
        self.maximum = [-math.inf] * JOINT_COUNT
        self.sdk_owned = False

    def ingest(self, message: JointsData, *, primary: bool) -> None:
        joints = message.data.joints_data
        if len(joints) != JOINT_COUNT:
            return
        positions = [float(joint.position) for joint in joints]
        velocities = [float(joint.velocity) for joint in joints]
        torques = [float(joint.torque) for joint in joints]
        if not all(
            math.isfinite(value)
            for value in positions + velocities + torques
        ):
            return
        now = time.monotonic()
        if not primary and now - self.primary_feedback_at < 0.20:
            return
        self.positions = positions
        self.velocities = velocities
        self.torques = torques
        self.data_ids = [int(joint.data_id) for joint in joints]
        self.status = [int(joint.status_word) for joint in joints]
        self.feedback_at = now
        if primary:
            self.primary_feedback_at = now
        for index in WHEEL_INDICES:
            self.minimum[index] = min(self.minimum[index], positions[index])
            self.maximum[index] = max(self.maximum[index], positions[index])

    def on_feedback(self, message: JointsData) -> None:
        self.ingest(message, primary=True)

    def on_feedback_10hz(self, message: JointsData) -> None:
        self.ingest(message, primary=False)

    def feedback_ready(self) -> bool:
        return (
            self.positions is not None
            and self.velocities is not None
            and self.status is not None
            and time.monotonic() - self.feedback_at
            <= self.args.feedback_timeout
            and all(self.status[index] == 1 for index in WHEEL_INDICES)
        )

    def wait_for_feedback(
        self, timeout: float, *, publish_passive: bool = False
    ) -> None:
        deadline = time.monotonic() + timeout
        next_publish = time.monotonic()
        period = 1.0 / self.args.rate
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.feedback_ready():
                return
            if publish_passive and time.monotonic() >= next_publish:
                if self.publisher is not None:
                    self.publisher.publish(self.frame(armed=False))
                next_publish += period
        raise RuntimeError("fresh 16-joint feedback unavailable")

    def call_service(
        self,
        client: object,
        command: int,
        label: str,
        timeout: float = 5.0,
        *,
        publish_hold: bool = False,
    ) -> int:
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"{label} unavailable")
        request = StdSrvInt32.Request()
        request.command = command
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        next_publish = time.monotonic()
        period = 1.0 / self.args.rate
        while rclpy.ok() and time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            if (
                publish_hold
                and self.publisher is not None
                and time.monotonic() >= next_publish
            ):
                self.publisher.publish(self.frame(armed=False))
                next_publish += period
        if not future.done() or future.result() is None:
            raise RuntimeError(f"{label} command {command} timed out")
        return int(future.result().result)

    def frame(self, *, armed: bool) -> JointsDataCmd:
        positions = self.positions or [0.0] * JOINT_COUNT
        holds = self.hold_positions or positions
        message = JointsDataCmd()
        message.header.stamp = self.get_clock().now().to_msg()
        gains = (
            self.args.kp_leg1,
            self.args.kp_leg2,
            self.args.kp_leg3,
            self.args.kp_leg4,
        )
        for index, joint in enumerate(message.data.joints_data):
            joint.data_id = index
            joint.position = holds[index]
            joint.velocity = 0.0
            joint.torque = 0.0
            if index % 4 != 3:
                joint.control_word = 1
                joint.kp = self.args.hold_kp
                joint.kd = self.args.hold_kd
            else:
                # A zero-gain J4 is not stationary after global SDK takeover:
                # it is free to roll.  Hold every wheel at the captured
                # position until its controlled ramp starts.
                joint.control_word = 1
                joint.kp = self.args.wheel_hold_kp
                joint.kd = self.args.wheel_hold_kd
        if armed:
            if self.targets is None:
                raise RuntimeError("wheel targets are not initialized")
            for leg, index in enumerate(WHEEL_INDICES):
                joint = message.data.joints_data[index]
                joint.control_word = 1
                joint.position = self.targets[index]
                joint.kp = gains[leg]
                joint.kd = self.args.kd
        return message

    def publish_for(self, seconds: float, *, armed: bool) -> None:
        if self.publisher is None:
            raise RuntimeError("publisher unavailable in read-only mode")
        period = 1.0 / self.args.rate
        deadline = time.monotonic() + seconds
        next_tick = time.monotonic()
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.0)
            self.publisher.publish(self.frame(armed=armed))
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))

    def run_read_only(self) -> None:
        self.wait_for_feedback(5.0)
        started = time.monotonic()
        while time.monotonic() - started < 1.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        if (
            self.positions is None
            or self.velocities is None
            or self.torques is None
            or self.data_ids is None
            or self.status is None
        ):
            raise RuntimeError("complete wheel feedback unavailable")
        print(
            "READ_ONLY_OK command_topics_published=0 sdk_calls=0 "
            "robot_files_changed=0",
            flush=True,
        )
        for index in WHEEL_INDICES:
            print(
                f"WHEEL_MAPPING leg={index // 4 + 1} slot={index} "
                f"reported_data_id={self.data_ids[index]} "
                f"status={self.status[index]} "
                f"position={self.positions[index]:+.6f}rad "
                f"velocity={self.velocities[index]:+.6f}rad/s "
                f"torque={self.torques[index]:+.6f}Nm",
                flush=True,
            )

    def run_motion(self) -> None:
        if self.publisher is None:
            raise RuntimeError("motion requested in read-only mode")
        self.wait_for_feedback(5.0)
        assert self.positions is not None
        self.hold_positions = list(self.positions)
        power_result = self.call_service(
            self.power_client, 1, "/JOINTS/POWER"
        )
        print(f"JOINT_POWER result={power_result}", flush=True)
        if power_result < 0:
            raise RuntimeError(f"joint power rejected with result {power_result}")
        self.publish_for(0.40, armed=False)
        sdk_result = self.call_service(
            self.sdk_client,
            int(self.args.rate),
            "/SDK_MODE",
            publish_hold=True,
        )
        print(
            f"SDK_ENTER result={sdk_result} expected={int(self.args.rate)}",
            flush=True,
        )
        if sdk_result != int(self.args.rate):
            raise RuntimeError(f"SDK entry rejected with result {sdk_result}")
        self.sdk_owned = True
        self.wait_for_feedback(2.0, publish_passive=True)
        print(
            "WHEEL_MEMORY_PROFILE "
            f"target_speed={self.args.speed:.3f} rate={self.args.rate:.1f} "
            f"max_lead={self.args.max_lead:.4f} "
            f"overspeed={self.args.overspeed:.3f}",
            flush=True,
        )
        self.publish_for(0.40, armed=False)
        self.wait_for_feedback(1.0)
        assert self.positions is not None
        self.targets = list(self.positions)
        started = time.monotonic()
        last_tick = started
        next_tick = started
        next_log = started
        period = 1.0 / self.args.rate
        print("WHEEL_MEMORY_BEGIN selected=0x8888", flush=True)
        while rclpy.ok() and time.monotonic() - started < self.args.duration:
            rclpy.spin_once(self, timeout_sec=0.0)
            now = time.monotonic()
            if not self.feedback_ready():
                raise RuntimeError(
                    "WHEEL_MEMORY_GUARD_TRIP reason=feedback_stale"
                )
            assert self.positions is not None
            assert self.velocities is not None
            assert self.hold_positions is not None
            body_deviation = max(
                abs(self.positions[index] - self.hold_positions[index])
                for index in range(JOINT_COUNT)
                if index not in WHEEL_INDICES
            )
            if body_deviation > self.args.body_deviation:
                raise RuntimeError(
                    "WHEEL_MEMORY_GUARD_TRIP reason=body_deviation "
                    f"value={body_deviation:.4f}"
                )
            overspeed = [
                index
                for index in WHEEL_INDICES
                if abs(self.velocities[index]) > self.args.overspeed
            ]
            if overspeed:
                raise RuntimeError(
                    "WHEEL_MEMORY_GUARD_TRIP reason=overspeed "
                    + ",".join(str(index) for index in overspeed)
                )
            dt = max(0.0, min(0.05, now - last_tick))
            last_tick = now
            for index in WHEEL_INDICES:
                proposed = self.targets[index] + self.args.speed * dt
                low = self.positions[index] - self.args.max_lead
                high = self.positions[index] + self.args.max_lead
                self.targets[index] = min(high, max(low, proposed))
            self.publisher.publish(self.frame(armed=True))
            if now >= next_log:
                velocities = ",".join(
                    f"{self.velocities[index]:+.3f}" for index in WHEEL_INDICES
                )
                print(
                    f"WHEEL_MEMORY_SAMPLE elapsed={now-started:.2f} "
                    f"velocity={velocities}",
                    flush=True,
                )
                next_log = now + 0.50
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
        print("WHEEL_MEMORY_END", flush=True)

    def release(self) -> None:
        try:
            self.publish_for(0.30, armed=False)
        except Exception as error:
            print(f"WHEEL_MEMORY_RELEASE_ERROR {error}", flush=True)
        if self.sdk_owned:
            try:
                result = self.call_service(self.sdk_client, 0, "/SDK_MODE")
                print(f"SDK_EXIT result={result}", flush=True)
            except Exception as error:
                print(f"SDK_EXIT_ERROR {error}", flush=True)
            self.sdk_owned = False

    def report(self) -> None:
        for index in WHEEL_INDICES:
            if math.isfinite(self.minimum[index]) and math.isfinite(
                self.maximum[index]
            ):
                print(
                    f"WHEEL_MEMORY_RESULT leg={index // 4 + 1} "
                    f"range={self.maximum[index]-self.minimum[index]:.6f}",
                    flush=True,
                )
            else:
                print(
                    f"WHEEL_MEMORY_RESULT leg={index // 4 + 1} "
                    "range=unavailable",
                    flush=True,
                )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--read-only", action="store_true")
    parser.add_argument("--speed", type=float, default=0.10)
    parser.add_argument("--duration", type=float, default=4.0)
    parser.add_argument("--rate", type=float, default=50.0)
    parser.add_argument("--max-lead", type=float, default=0.003)
    parser.add_argument("--overspeed", type=float, default=0.30)
    parser.add_argument("--feedback-timeout", type=float, default=0.30)
    parser.add_argument("--kp-leg1", type=float, default=20.0)
    parser.add_argument("--kp-leg2", type=float, default=20.0)
    parser.add_argument("--kp-leg3", type=float, default=5.0)
    parser.add_argument("--kp-leg4", type=float, default=5.0)
    parser.add_argument("--kd", type=float, default=2.0)
    parser.add_argument("--hold-kp", type=float, default=400.0)
    parser.add_argument("--hold-kd", type=float, default=20.0)
    parser.add_argument("--wheel-hold-kp", type=float, default=8.0)
    parser.add_argument("--wheel-hold-kd", type=float, default=0.8)
    parser.add_argument("--body-deviation", type=float, default=0.03)
    args = parser.parse_args()
    if not 0.05 <= args.speed <= 0.50:
        parser.error("--speed must be within 0.05..0.50 rad/s")
    if not 2.0 <= args.duration <= 10.0:
        parser.error("--duration must be within 2..10 seconds")
    if not 20.0 <= args.rate <= 100.0:
        parser.error("--rate must be within 20..100 Hz")
    if not 0.002 <= args.max_lead <= 0.020:
        parser.error("--max-lead must be within 0.002..0.020 rad")
    if not 0.10 <= args.overspeed <= 1.0:
        parser.error("--overspeed must be within 0.10..1.0 rad/s")
    return args


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = FourWheelController(args)
    result = 1
    try:
        if args.read_only:
            node.run_read_only()
        else:
            node.run_motion()
        result = 0
    except Exception as error:
        print(f"ERROR {type(error).__name__}: {error}", flush=True)
    finally:
        if not args.read_only:
            node.release()
        node.report()
        node.destroy_node()
        rclpy.shutdown()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
