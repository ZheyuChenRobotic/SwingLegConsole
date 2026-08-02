#!/usr/bin/env python3
"""Protected four-wheel test through the vendor motion layer.

The source is streamed over SSH stdin.  It never publishes /JOINTS_CMD and
never calls /SDK_MODE; body joint stabilization remains in motion_master.
"""

from __future__ import annotations

import argparse
import math
import statistics
import time

import rclpy
from drdds.msg import Gait, JointsData, MotionInfo, MotionState, Steer
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


JOINT_COUNT = 16
WHEEL_INDICES = (3, 7, 11, 15)
BODY_INDICES = tuple(
    index for index in range(JOINT_COUNT) if index not in WHEEL_INDICES
)
CARGO_STAGES = ("cargo-entry-probe", "cargo-probe", "move")


class MotionLayerWheelController(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("cd1_motion_layer_wheel_controller")
        self.args = args
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.positions: list[float] | None = None
        self.velocities: list[float] | None = None
        self.torques: list[float] | None = None
        self.status: list[int] | None = None
        self.feedback_at = 0.0
        self.motion_info_at = 0.0
        self.joint_messages = 0
        self.fast_messages = 0
        self.slow_messages = 0
        self.fast_last_at = 0.0
        self.slow_last_at = 0.0
        self.fast_max_gap = 0.0
        self.slow_max_gap = 0.0
        self.fast_drop_estimate = 0
        self.slow_drop_estimate = 0
        self.motion_messages = 0
        self.motion_velocity = (0.0, 0.0, 0.0)
        self.motion_state = 0
        self.gait_state = 0
        self.initial_motion_state: int | None = None
        self.baseline: list[float] | None = None
        self.minimum = [math.inf] * JOINT_COUNT
        self.maximum = [-math.inf] * JOINT_COUNT
        self.torque_abs_max = [0.0] * JOINT_COUNT
        self.velocity_abs_max = [0.0] * JOINT_COUNT
        self.gait_publish_count = 0
        self.steer_publish_count = 0
        self.motion_state_publish_count = 0
        self.speed_samples: list[tuple[float, list[float]]] = []
        self.create_subscription(
            JointsData,
            "/JOINTS_DATA",
            lambda message: self.on_joints(message, "fast"),
            qos,
        )
        self.create_subscription(
            JointsData,
            "/JOINTS_DATA_10HZ",
            lambda message: self.on_joints(message, "slow"),
            qos,
        )
        self.create_subscription(
            MotionInfo, "/MOTION_INFO", self.on_motion_info, qos
        )
        self.create_subscription(
            MotionInfo, "/dr/MotionInfo", self.on_motion_info, qos
        )
        self.gait_publisher = None
        self.steer_publisher = None
        self.motion_state_publisher = None
        if args.stage != "read-only":
            self.steer_publisher = self.create_publisher(
                Steer, "/STEER", qos
            )
            if args.stage == "topic-probe" or args.stage in CARGO_STAGES:
                self.gait_publisher = self.create_publisher(
                    Gait, "/GAIT", qos
                )
            if args.stage == "cart-probe" or args.stage in CARGO_STAGES:
                self.motion_state_publisher = self.create_publisher(
                    MotionState, "/MOTION_STATE", qos
                )

    def on_joints(self, message: JointsData, stream: str) -> None:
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
        self.positions = positions
        self.velocities = velocities
        self.torques = torques
        self.status = [int(joint.status_word) for joint in joints]
        received_at = time.monotonic()
        self.feedback_at = received_at
        self.joint_messages += 1
        if stream == "fast":
            if self.fast_last_at:
                gap = received_at - self.fast_last_at
                self.fast_max_gap = max(self.fast_max_gap, gap)
                self.fast_drop_estimate += max(
                    0, round(gap / 0.005) - 1
                )
            self.fast_last_at = received_at
            self.fast_messages += 1
        else:
            if self.slow_last_at:
                gap = received_at - self.slow_last_at
                self.slow_max_gap = max(self.slow_max_gap, gap)
                self.slow_drop_estimate += max(
                    0, round(gap / 0.100) - 1
                )
            self.slow_last_at = received_at
            self.slow_messages += 1
        for index, position in enumerate(positions):
            self.minimum[index] = min(self.minimum[index], position)
            self.maximum[index] = max(self.maximum[index], position)
            self.torque_abs_max[index] = max(
                self.torque_abs_max[index], abs(torques[index])
            )
            self.velocity_abs_max[index] = max(
                self.velocity_abs_max[index], abs(velocities[index])
            )

    def on_motion_info(self, message: MotionInfo) -> None:
        data = message.data
        self.motion_velocity = (
            float(data.vel_x),
            float(data.vel_y),
            float(data.vel_yaw),
        )
        self.motion_state = int(data.motion_state.state)
        self.gait_state = int(data.gait_state.gait)
        self.motion_info_at = time.monotonic()
        self.motion_messages += 1

    def feedback_ready(self) -> bool:
        return (
            self.positions is not None
            and self.velocities is not None
            and self.torques is not None
            and self.status is not None
            and time.monotonic() - self.feedback_at
            <= self.args.feedback_timeout
            and all(value == 1 for value in self.status)
        )

    def wait_feedback(self, timeout: float) -> None:
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if (
                self.feedback_ready()
                and time.monotonic() - self.motion_info_at
                <= self.args.motion_info_timeout
            ):
                return
        joint_age = (
            time.monotonic() - self.feedback_at
            if self.feedback_at
            else math.inf
        )
        motion_age = (
            time.monotonic() - self.motion_info_at
            if self.motion_info_at
            else math.inf
        )
        raise RuntimeError(
            "fresh 16-joint or motion feedback unavailable "
            f"joint_messages={self.joint_messages} joint_age={joint_age:.3f} "
            f"motion_messages={self.motion_messages} "
            f"motion_age={motion_age:.3f}"
        )

    def publish_command(self, x_velocity: float) -> None:
        if self.steer_publisher is None:
            raise RuntimeError("motion publisher unavailable")
        now = self.get_clock().now().to_msg()
        if self.gait_publisher is not None:
            gait = Gait()
            gait.header.stamp = now
            gait.data.gait = self.args.gait
            self.gait_publisher.publish(gait)
            self.gait_publish_count += 1
        steer = Steer()
        steer.header.stamp = now
        steer.data.x = float(x_velocity)
        steer.data.y = 0.0
        steer.data.z = 0.0
        steer.data.roll = 0.0
        steer.data.pitch = 0.0
        steer.data.yaw = 0.0
        self.steer_publisher.publish(steer)
        self.steer_publish_count += 1

    def publish_motion_state(self, state: int) -> None:
        if self.motion_state_publisher is None:
            raise RuntimeError("motion state publisher unavailable")
        message = MotionState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.data.state = int(state)
        self.motion_state_publisher.publish(message)
        self.motion_state_publish_count += 1

    def wait_motion_command_peers(self, timeout: float = 5.0) -> None:
        if self.steer_publisher is None:
            raise RuntimeError("motion publisher unavailable")
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            gait_peers = (
                self.gait_publisher.get_subscription_count()
                if self.gait_publisher is not None
                else 0
            )
            steer_peers = self.steer_publisher.get_subscription_count()
            state_peers = (
                self.motion_state_publisher.get_subscription_count()
                if self.motion_state_publisher is not None
                else 0
            )
            state_ready = (
                self.motion_state_publisher is None or state_peers >= 1
            )
            gait_ready = (
                self.gait_publisher is None or gait_peers >= 1
            )
            if gait_ready and steer_peers >= 1 and state_ready:
                print(
                    "MOTION_LAYER_COMMAND_PEERS_READY "
                    f"gait_subscribers={gait_peers} "
                    f"steer_subscribers={steer_peers} "
                    f"motion_state_subscribers={state_peers}",
                    flush=True,
                )
                return
        raise RuntimeError(
            "motion command peer unavailable "
            f"gait_subscribers="
            f"{self.gait_publisher.get_subscription_count() if self.gait_publisher is not None else 0} "
            f"steer_subscribers="
            f"{self.steer_publisher.get_subscription_count()} "
            f"motion_state_subscribers="
            f"{self.motion_state_publisher.get_subscription_count() if self.motion_state_publisher is not None else 0}"
        )

    def validate_active_feedback_window(self) -> None:
        self.fast_messages = 0
        self.slow_messages = 0
        self.fast_last_at = 0.0
        self.slow_last_at = 0.0
        self.fast_max_gap = 0.0
        self.slow_max_gap = 0.0
        self.fast_drop_estimate = 0
        self.slow_drop_estimate = 0
        started = time.monotonic()
        deadline = started + self.args.active_preflight_window
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
        elapsed = time.monotonic() - started
        fast_rate = self.fast_messages / elapsed
        slow_rate = self.slow_messages / elapsed
        status_ok = sum(value == 1 for value in (self.status or ()))
        print(
            "MOTION_LAYER_ACTIVE_FEEDBACK_PREFLIGHT "
            f"window={elapsed:.3f} fast_rate={fast_rate:.3f} "
            f"fast_messages={self.fast_messages} "
            f"fast_max_gap={self.fast_max_gap:.6f} "
            f"slow_rate={slow_rate:.3f} "
            f"slow_messages={self.slow_messages} "
            f"slow_max_gap={self.slow_max_gap:.6f} "
            f"status_ok={status_ok}/16 "
            f"gait_publish_count={self.gait_publish_count} "
            f"steer_publish_count={self.steer_publish_count}",
            flush=True,
        )
        if not (
            180.0 <= fast_rate <= 220.0
            and 8.0 <= slow_rate <= 12.0
            and self.fast_max_gap <= 0.050
            and self.slow_max_gap <= 0.200
            and status_ok == JOINT_COUNT
            and self.feedback_ready()
        ):
            raise RuntimeError("active feedback preflight rejected")

    def publish_for(self, seconds: float, x_velocity: float) -> None:
        period = 1.0 / self.args.rate
        deadline = time.monotonic() + seconds
        next_tick = time.monotonic()
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.0)
            self.publish_command(x_velocity)
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))

    def guard(
        self,
        *,
        entering_cart_mode: bool = False,
        allow_body_transition: bool = False,
    ) -> tuple[float, list[float]]:
        if not self.feedback_ready():
            raise RuntimeError("GUARD_TRIP reason=joint_feedback_stale")
        if (
            time.monotonic() - self.motion_info_at
            > self.args.motion_info_timeout
        ):
            raise RuntimeError("GUARD_TRIP reason=motion_info_stale")
        assert self.positions is not None
        assert self.velocities is not None
        assert self.torques is not None
        assert self.baseline is not None
        body_deviation = max(
            abs(self.positions[index] - self.baseline[index])
            for index in BODY_INDICES
        )
        body_torque = max(
            abs(self.torques[index]) for index in BODY_INDICES
        )
        body_speed = max(
            abs(self.velocities[index]) for index in BODY_INDICES
        )
        wheel_speeds = [
            abs(self.velocities[index]) for index in WHEEL_INDICES
        ]
        wheel_torque = max(
            abs(self.torques[index]) for index in WHEEL_INDICES
        )
        body_deviation_limit = (
            self.args.entry_body_deviation
            if allow_body_transition
            else self.args.body_deviation
        )
        if body_deviation > body_deviation_limit:
            raise RuntimeError(
                "GUARD_TRIP reason=body_deviation "
                f"value={body_deviation:.5f} "
                f"limit={body_deviation_limit:.5f}"
            )
        if (
            allow_body_transition
            and body_speed > self.args.entry_body_overspeed
        ):
            raise RuntimeError(
                "GUARD_TRIP reason=body_overspeed "
                f"value={body_speed:.4f} "
                f"limit={self.args.entry_body_overspeed:.4f}"
            )
        if body_torque > self.args.body_torque:
            raise RuntimeError(
                f"GUARD_TRIP reason=body_torque value={body_torque:.4f}"
            )
        if wheel_torque > self.args.wheel_torque:
            raise RuntimeError(
                f"GUARD_TRIP reason=wheel_torque value={wheel_torque:.4f}"
            )
        speed_limit = (
            self.args.entry_wheel_overspeed
            if entering_cart_mode
            else self.args.wheel_overspeed
        )
        if max(wheel_speeds) > speed_limit:
            raise RuntimeError(
                "GUARD_TRIP reason=wheel_overspeed "
                f"value={max(wheel_speeds):.4f} limit={speed_limit:.4f}"
            )
        return body_deviation, wheel_speeds

    def reset_tracking_from_current_feedback(self) -> None:
        assert self.positions is not None
        assert self.torques is not None
        assert self.velocities is not None
        self.baseline = list(self.positions)
        self.minimum = list(self.baseline)
        self.maximum = list(self.baseline)
        self.torque_abs_max = [abs(value) for value in self.torques]
        self.velocity_abs_max = [abs(value) for value in self.velocities]
        self.speed_samples = []

    def report_axis_phase(self, label: str) -> None:
        if self.baseline is None:
            return
        for index in range(JOINT_COUNT):
            print(
                f"{label} "
                f"leg={index // 4 + 1} joint={index % 4 + 1} "
                f"slot={index} "
                f"range={self.maximum[index]-self.minimum[index]:.6f} "
                f"torque_abs_max={self.torque_abs_max[index]:.6f} "
                f"velocity_abs_max={self.velocity_abs_max[index]:.6f}",
                flush=True,
            )

    def enter_cart_mode(self) -> None:
        if self.motion_state_publisher is None:
            raise RuntimeError("cart mode publisher unavailable")
        if self.initial_motion_state != self.args.required_initial_state:
            raise RuntimeError(
                "CART_MODE_ENTRY_REFUSED "
                f"initial_state={self.initial_motion_state} "
                f"required={self.args.required_initial_state}"
            )
        started = time.monotonic()
        deadline = started + self.args.cart_entry_timeout
        confirmed_at: float | None = None
        period = 1.0 / self.args.rate
        next_tick = started
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.0)
            _body_deviation, wheel_speeds = self.guard(
                entering_cart_mode=True
            )
            now = time.monotonic()
            self.publish_command(0.0)
            self.publish_motion_state(self.args.cart_state)
            if self.motion_state == self.args.cart_state:
                if confirmed_at is None:
                    confirmed_at = now
                if now - confirmed_at >= self.args.cart_settle_seconds:
                    if max(wheel_speeds) > self.args.cart_entry_stop_speed:
                        raise RuntimeError(
                            "CART_MODE_ENTRY_UNSTABLE "
                            f"wheel_speed={max(wheel_speeds):.4f} "
                            f"limit={self.args.cart_entry_stop_speed:.4f}"
                        )
                    print(
                        "CART_MODE_ENTRY_CONFIRMED "
                        f"state={self.motion_state} "
                        f"settle={now-confirmed_at:.3f} "
                        f"state_publish_count="
                        f"{self.motion_state_publish_count}",
                        flush=True,
                    )
                    return
            elif confirmed_at is not None:
                raise RuntimeError(
                    "CART_MODE_ENTRY_UNSTABLE "
                    f"state_changed_to={self.motion_state}"
                )
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
        raise RuntimeError(
            "CART_MODE_ENTRY_UNCONFIRMED "
            f"target={self.args.cart_state} actual={self.motion_state}"
        )

    def enter_cargo_mode(self) -> None:
        if (
            self.motion_state_publisher is None
            or self.gait_publisher is None
        ):
            raise RuntimeError("cargo mode publishers unavailable")
        if self.initial_motion_state != self.args.required_initial_state:
            raise RuntimeError(
                "CARGO_MODE_ENTRY_REFUSED "
                f"initial_state={self.initial_motion_state} "
                f"required={self.args.required_initial_state}"
            )
        started = time.monotonic()
        deadline = started + self.args.cargo_entry_timeout
        confirmed_at: float | None = None
        stand_seen = False
        period = 1.0 / self.args.rate
        next_tick = started
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.0)
            _body_deviation, wheel_speeds = self.guard(
                entering_cart_mode=True,
                allow_body_transition=True,
            )
            now = time.monotonic()
            self.publish_command(0.0)
            if self.motion_state == self.args.required_initial_state:
                self.publish_motion_state(self.args.stand_state)
            else:
                self.publish_motion_state(self.args.rl_state)
            if self.motion_state == self.args.stand_state:
                stand_seen = True
            elif self.motion_state not in (
                self.args.required_initial_state,
                self.args.rl_state,
            ):
                raise RuntimeError(
                    "CARGO_MODE_ENTRY_UNEXPECTED_STATE "
                    f"actual={self.motion_state}"
                )
            if (
                self.motion_state == self.args.rl_state
                and self.gait_state == self.args.cargo_gait
            ):
                if confirmed_at is None:
                    confirmed_at = now
                if now - confirmed_at >= self.args.cargo_settle_seconds:
                    if max(wheel_speeds) > self.args.cart_entry_stop_speed:
                        raise RuntimeError(
                            "CARGO_MODE_ENTRY_UNSTABLE "
                            f"wheel_speed={max(wheel_speeds):.4f} "
                            f"limit={self.args.cart_entry_stop_speed:.4f}"
                        )
                    print(
                        "CARGO_MODE_ENTRY_CONFIRMED "
                        f"state={self.motion_state} "
                        f"gait=0x{self.gait_state:04x} "
                        f"stand_seen={int(stand_seen)} "
                        f"settle={now-confirmed_at:.3f} "
                        f"state_publish_count="
                        f"{self.motion_state_publish_count} "
                        f"gait_publish_count={self.gait_publish_count}",
                        flush=True,
                    )
                    self.report_axis_phase("CARGO_ENTRY_AXIS_RESULT")
                    self.reset_tracking_from_current_feedback()
                    return
            elif confirmed_at is not None:
                raise RuntimeError(
                    "CARGO_MODE_ENTRY_UNSTABLE "
                    f"state={self.motion_state} "
                    f"gait=0x{self.gait_state:04x}"
                )
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
        raise RuntimeError(
            "CARGO_MODE_ENTRY_UNCONFIRMED "
            f"target_state={self.args.rl_state} "
            f"actual_state={self.motion_state} "
            f"target_gait=0x{self.args.cargo_gait:04x} "
            f"actual_gait=0x{self.gait_state:04x} "
            f"stand_seen={int(stand_seen)}"
        )

    def exit_cart_mode(self) -> bool:
        if (
            self.motion_state_publisher is None
            or self.motion_state_publish_count == 0
            or self.initial_motion_state is None
        ):
            return True
        started = time.monotonic()
        deadline = started + self.args.cart_exit_timeout
        period = 1.0 / self.args.rate
        next_tick = started
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.0)
            self.publish_command(0.0)
            self.publish_motion_state(self.initial_motion_state)
            if (
                self.motion_state == self.initial_motion_state
                and time.monotonic() - started
                >= self.args.stop_validation_seconds
            ):
                print(
                    "CART_MODE_EXIT_CONFIRMED "
                    f"state={self.motion_state} "
                    f"restored={self.initial_motion_state}",
                    flush=True,
                )
                return True
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
        print(
            "CART_MODE_EXIT_UNVERIFIED "
            f"target={self.initial_motion_state} "
            f"actual={self.motion_state}",
            flush=True,
        )
        return False

    def exit_cargo_mode(self) -> bool:
        if (
            self.motion_state_publisher is None
            or self.motion_state_publish_count == 0
            or self.initial_motion_state is None
        ):
            return True
        started = time.monotonic()
        deadline = started + self.args.cargo_exit_timeout
        period = 1.0 / self.args.rate
        next_tick = started
        guard_ok = True
        last_guard_error = ""
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.0)
            try:
                self.guard(
                    entering_cart_mode=True,
                    allow_body_transition=True,
                )
            except Exception as error:
                guard_ok = False
                last_guard_error = str(error)
            self.publish_command(0.0)
            self.publish_motion_state(self.args.cargo_exit_state)
            if (
                self.motion_state == self.initial_motion_state
                and time.monotonic() - started
                >= self.args.stop_validation_seconds
            ):
                print(
                    "CARGO_MODE_EXIT_CONFIRMED "
                    f"state={self.motion_state} "
                    f"restored={self.initial_motion_state} "
                    f"guard_ok={int(guard_ok)}",
                    flush=True,
                )
                self.report_axis_phase("CARGO_EXIT_AXIS_RESULT")
                return guard_ok
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
        print(
            "CARGO_MODE_EXIT_UNVERIFIED "
            f"target={self.initial_motion_state} "
            f"actual={self.motion_state} "
            f"guard_ok={int(guard_ok)} "
            f"last_guard_error={last_guard_error}",
            flush=True,
        )
        self.report_axis_phase("CARGO_EXIT_AXIS_RESULT")
        return False

    def exit_motion_mode(self) -> bool:
        if self.args.stage in CARGO_STAGES:
            return self.exit_cargo_mode()
        return self.exit_cart_mode()

    def run_read_only(self) -> None:
        self.wait_feedback(self.args.initial_feedback_timeout)
        assert self.positions is not None
        assert self.velocities is not None
        assert self.torques is not None
        print(
            "MOTION_LAYER_READ_ONLY_OK command_topics_published=0 "
            "sdk_calls=0 robot_files_changed=0 "
            f"motion_state={self.motion_state} gait={self.gait_state} "
            f"velocity={self.motion_velocity}",
            flush=True,
        )
        for leg, index in enumerate(WHEEL_INDICES, start=1):
            print(
                f"MOTION_LAYER_WHEEL_BASELINE leg={leg} slot={index} "
                f"position={self.positions[index]:+.6f} "
                f"velocity={self.velocities[index]:+.6f} "
                f"torque={self.torques[index]:+.6f}",
                flush=True,
            )
        self.fast_messages = 0
        self.slow_messages = 0
        self.fast_last_at = 0.0
        self.slow_last_at = 0.0
        self.fast_max_gap = 0.0
        self.slow_max_gap = 0.0
        self.fast_drop_estimate = 0
        self.slow_drop_estimate = 0
        started = time.monotonic()
        deadline = started + self.args.read_only_window
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
        elapsed = time.monotonic() - started
        status_ok = sum(value == 1 for value in (self.status or ()))
        print(
            "MOTION_LAYER_FEEDBACK_STABILITY "
            f"window={elapsed:.3f} "
            f"fast_rate={self.fast_messages/elapsed:.3f} "
            f"fast_messages={self.fast_messages} "
            f"fast_max_gap={self.fast_max_gap:.6f} "
            f"fast_drop_estimate={self.fast_drop_estimate} "
            f"slow_rate={self.slow_messages/elapsed:.3f} "
            f"slow_messages={self.slow_messages} "
            f"slow_max_gap={self.slow_max_gap:.6f} "
            f"slow_drop_estimate={self.slow_drop_estimate} "
            f"status_ok={status_ok}/16 "
            "power_state=inferred_on_from_status1",
            flush=True,
        )

    def run_active(self) -> None:
        self.wait_feedback(self.args.initial_feedback_timeout)
        self.wait_motion_command_peers()
        self.validate_active_feedback_window()
        assert self.positions is not None
        self.initial_motion_state = self.motion_state
        self.baseline = list(self.positions)
        self.minimum = list(self.baseline)
        self.maximum = list(self.baseline)
        assert self.torques is not None
        assert self.velocities is not None
        self.torque_abs_max = [abs(value) for value in self.torques]
        self.velocity_abs_max = [abs(value) for value in self.velocities]
        self.publish_for(0.40, 0.0)
        print(
            "MOTION_LAYER_HIGH_LEVEL_ONLY "
            "motion_sdk_calls=0 sdk_mode_publish_count=0 "
            "joints_cmd_publish_count=0 "
            f"gait_publish_enabled={int(self.gait_publisher is not None)} "
            f"gait_value=0x{self.args.gait:04x} "
            f"max_x_velocity={self.args.max_x_velocity:.5f}",
            flush=True,
        )
        if self.args.stage == "cart-probe":
            self.enter_cart_mode()
        elif self.args.stage in CARGO_STAGES:
            self.enter_cargo_mode()
            if self.args.stage == "cargo-entry-probe":
                print(
                    "CARGO_ZERO_ENTRY_PROBE_CONFIRMED "
                    "active_wheel_command_count=0",
                    flush=True,
                )
                return
        started = time.monotonic()
        next_tick = started
        next_log = started
        period = 1.0 / self.args.rate
        x_command = 0.0
        filtered_speed = 0.0
        while rclpy.ok() and time.monotonic() - started < self.args.duration:
            rclpy.spin_once(self, timeout_sec=0.0)
            now = time.monotonic()
            if self.args.stage == "cart-probe" and (
                self.motion_state != self.args.cart_state
            ):
                raise RuntimeError(
                    "GUARD_TRIP reason=cart_mode_lost "
                    f"expected={self.args.cart_state} "
                    f"actual={self.motion_state}"
                )
            if self.args.stage in ("cargo-probe", "move") and (
                self.motion_state != self.args.rl_state
                or self.gait_state != self.args.cargo_gait
            ):
                raise RuntimeError(
                    "GUARD_TRIP reason=cargo_mode_lost "
                    f"expected_state={self.args.rl_state} "
                    f"actual_state={self.motion_state} "
                    f"expected_gait=0x{self.args.cargo_gait:04x} "
                    f"actual_gait=0x{self.gait_state:04x}"
                )
            body_deviation, wheel_speeds = self.guard()
            measured = statistics.median(wheel_speeds)
            self.speed_samples.append(
                (now - started, list(wheel_speeds))
            )
            filtered_speed = 0.85 * filtered_speed + 0.15 * measured
            error = self.args.wheel_speed - filtered_speed
            x_command += self.args.speed_gain * error * period
            x_command = min(
                self.args.max_x_velocity, max(0.0, x_command)
            )
            if (
                now - started > 1.5
                and min(wheel_speeds) < self.args.desync_min
                and max(wheel_speeds) > self.args.desync_max
            ):
                raise RuntimeError(
                    "GUARD_TRIP reason=wheel_desync "
                    f"speeds={wheel_speeds}"
                )
            self.publish_command(x_command)
            if now >= next_log:
                print(
                    f"MOTION_LAYER_SAMPLE elapsed={now-started:.2f} "
                    f"x_command={x_command:.5f} "
                    f"wheel_speed="
                    + ",".join(f"{value:.4f}" for value in wheel_speeds)
                    + f" body_deviation={body_deviation:.5f} "
                    f"motion_state={self.motion_state} "
                    f"gait=0x{self.gait_state:04x}",
                    flush=True,
                )
                next_log = now + 0.25
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
        print(
            f"MOTION_LAYER_WINDOW_END stage={self.args.stage}",
            flush=True,
        )
        if self.args.stage in (
            "topic-probe",
            "cart-probe",
            "cargo-probe",
            "move",
        ):
            body_excursions = [
                max(
                    abs(self.maximum[index] - self.baseline[index]),
                    abs(self.minimum[index] - self.baseline[index]),
                )
                for index in BODY_INDICES
            ]
            if max(body_excursions) > self.args.body_deviation:
                raise RuntimeError(
                    "PSEUDO_MOTION reason=body_axis_excursion "
                    f"value={max(body_excursions):.6f} "
                    f"limit={self.args.body_deviation:.6f}"
                )
            body_torque_peak = max(
                self.torque_abs_max[index] for index in BODY_INDICES
            )
            wheel_torque_peak = max(
                self.torque_abs_max[index] for index in WHEEL_INDICES
            )
            wheel_speed_peak = max(
                self.velocity_abs_max[index] for index in WHEEL_INDICES
            )
            if body_torque_peak > self.args.body_torque:
                raise RuntimeError(
                    "GUARD_TRIP reason=body_torque_postcheck "
                    f"value={body_torque_peak:.4f}"
                )
            if wheel_torque_peak > self.args.wheel_torque:
                raise RuntimeError(
                    "GUARD_TRIP reason=wheel_torque_postcheck "
                    f"value={wheel_torque_peak:.4f}"
                )
            if wheel_speed_peak > self.args.wheel_overspeed:
                raise RuntimeError(
                    "GUARD_TRIP reason=wheel_overspeed_postcheck "
                    f"value={wheel_speed_peak:.4f}"
                )
            wheel_ranges = [
                self.maximum[index] - self.minimum[index]
                for index in WHEEL_INDICES
            ]
            required_travel = (
                self.args.probe_minimum_travel
                if self.args.stage in (
                    "topic-probe",
                    "cart-probe",
                    "cargo-probe",
                )
                else self.args.move_minimum_travel
            )
            if min(wheel_ranges) < required_travel:
                raise RuntimeError(
                    "PSEUDO_MOTION "
                    "reason=insufficient_four_wheel_travel "
                    f"required={required_travel:.6f} ranges="
                    + ",".join(f"{value:.6f}" for value in wheel_ranges)
                )
            print(
                "MOTION_LAYER_FOUR_WHEEL_FEEDBACK_CONFIRMED "
                f"required={required_travel:.6f} ranges="
                + ",".join(f"{value:.6f}" for value in wheel_ranges),
                flush=True,
            )
        if self.args.stage == "move":
            validation_start = max(
                0.0, self.args.duration - self.args.validation_window
            )
            final_samples = [
                speeds
                for elapsed, speeds in self.speed_samples
                if elapsed >= validation_start
            ]
            if len(final_samples) < int(
                self.args.rate * self.args.validation_window * 0.7
            ):
                raise RuntimeError(
                    "TARGET_SPEED_UNVERIFIED "
                    "reason=insufficient_validation_samples "
                    f"count={len(final_samples)}"
                )
            medians = [
                statistics.median(
                    sample[index] for sample in final_samples
                )
                for index in range(len(WHEEL_INDICES))
            ]
            mads = [
                statistics.median(
                    abs(sample[index] - medians[index])
                    for sample in final_samples
                )
                for index in range(len(WHEEL_INDICES))
            ]
            spread = max(medians) - min(medians)
            max_target_error = max(
                abs(value - self.args.wheel_speed) for value in medians
            )
            print(
                "MOTION_LAYER_SPEED_METRICS "
                f"target={self.args.wheel_speed:.4f} medians="
                + ",".join(f"{value:.4f}" for value in medians)
                + " mads="
                + ",".join(f"{value:.4f}" for value in mads)
                + f" spread={spread:.4f} "
                f"max_target_error={max_target_error:.4f}",
                flush=True,
            )
            if max_target_error > self.args.target_tolerance:
                raise RuntimeError(
                    "TARGET_SPEED_MISMATCH "
                    f"tolerance={self.args.target_tolerance:.4f}"
                )
            if spread > self.args.sync_spread:
                raise RuntimeError(
                    "TARGET_SPEED_DESYNC "
                    f"spread={spread:.4f} "
                    f"limit={self.args.sync_spread:.4f}"
                )
            if max(mads) > self.args.stability_mad:
                raise RuntimeError(
                    "TARGET_SPEED_UNSTABLE "
                    f"max_mad={max(mads):.4f} "
                    f"limit={self.args.stability_mad:.4f}"
                )
            print("MOTION_LAYER_STABLE_TARGET_SPEED_CONFIRMED", flush=True)
        if self.args.stage in (
            "topic-probe",
            "cart-probe",
            "cargo-probe",
            "move",
        ):
            self.publish_for(self.args.stop_validation_seconds, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)
            if not self.feedback_ready():
                raise RuntimeError(
                    "STOP_UNVERIFIED reason=joint_feedback_stale"
                )
            assert self.velocities is not None
            stopped_speeds = [
                abs(self.velocities[index]) for index in WHEEL_INDICES
            ]
            print(
                "MOTION_LAYER_STOP_METRICS speeds="
                + ",".join(f"{value:.4f}" for value in stopped_speeds),
                flush=True,
            )
            if max(stopped_speeds) > self.args.stop_speed:
                raise RuntimeError(
                    "STOP_UNVERIFIED reason=wheel_still_moving "
                    f"value={max(stopped_speeds):.4f} "
                    f"limit={self.args.stop_speed:.4f}"
                )
            print("MOTION_LAYER_ZERO_STOP_CONFIRMED", flush=True)

    def release(self) -> bool:
        release_ok = True
        if (
            self.steer_publisher is not None
            and self.steer_publish_count > 0
        ):
            try:
                self.publish_for(
                    max(0.60, self.args.stop_validation_seconds),
                    0.0,
                )
                if self.feedback_ready() and self.velocities is not None:
                    stopped_speeds = [
                        abs(self.velocities[index])
                        for index in WHEEL_INDICES
                    ]
                    print(
                        "MOTION_LAYER_RELEASE_ZERO_METRICS speeds="
                        + ",".join(
                            f"{value:.4f}" for value in stopped_speeds
                        ),
                        flush=True,
                    )
                    if max(stopped_speeds) > self.args.stop_speed:
                        print(
                            "MOTION_LAYER_RELEASE_ZERO_UNVERIFIED "
                            "reason=wheel_still_moving "
                            f"value={max(stopped_speeds):.4f} "
                            f"limit={self.args.stop_speed:.4f}",
                            flush=True,
                        )
                        release_ok = False
                else:
                    print(
                        "MOTION_LAYER_RELEASE_ZERO_UNVERIFIED "
                        "reason=feedback_stale",
                        flush=True,
                    )
                    release_ok = False
            except Exception as error:
                print(f"MOTION_LAYER_ZERO_ERROR {error}", flush=True)
                release_ok = False
        try:
            if not self.exit_motion_mode():
                release_ok = False
        except Exception as error:
            print(f"MOTION_MODE_EXIT_ERROR {error}", flush=True)
            release_ok = False
        print(
            f"MOTION_LAYER_RELEASE_RESULT ok={int(release_ok)}",
            flush=True,
        )
        return release_ok

    def report(self) -> None:
        if self.baseline is None:
            return
        body_range = max(
            self.maximum[index] - self.minimum[index]
            for index in BODY_INDICES
        )
        wheel_ranges = [
            self.maximum[index] - self.minimum[index]
            for index in WHEEL_INDICES
        ]
        print(
            f"MOTION_LAYER_RESULT stage={self.args.stage} "
            f"body_range_max={body_range:.6f} wheel_ranges="
            + ",".join(f"{value:.6f}" for value in wheel_ranges)
            + f" gait_publish_count={self.gait_publish_count}"
            + f" steer_publish_count={self.steer_publish_count}"
            + f" motion_state_publish_count={self.motion_state_publish_count}"
            + " motion_sdk_call_count=0"
            + " sdk_mode_publish_count=0"
            + " joints_cmd_publish_count=0"
            + " nav_cmd_publish_count=0",
            flush=True,
        )
        for index in range(JOINT_COUNT):
            print(
                "MOTION_LAYER_AXIS_RESULT "
                f"leg={index // 4 + 1} joint={index % 4 + 1} "
                f"slot={index} "
                f"range={self.maximum[index]-self.minimum[index]:.6f} "
                f"torque_abs_max={self.torque_abs_max[index]:.6f} "
                f"velocity_abs_max={self.velocity_abs_max[index]:.6f}",
                flush=True,
            )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--stage",
        choices=(
            "read-only",
            "topic-probe",
            "cart-probe",
            "cargo-entry-probe",
            "cargo-probe",
            "move",
        ),
        default="read-only",
    )
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--rate", type=float, default=20.0)
    parser.add_argument("--gait", type=lambda value: int(value, 0), default=0x1001)
    parser.add_argument("--wheel-speed", type=float, default=0.10)
    parser.add_argument("--speed-gain", type=float, default=0.05)
    parser.add_argument("--max-x-velocity", type=float, default=0.015)
    parser.add_argument("--feedback-timeout", type=float, default=0.20)
    parser.add_argument("--initial-feedback-timeout", type=float, default=15.0)
    parser.add_argument("--read-only-window", type=float, default=10.0)
    parser.add_argument("--active-preflight-window", type=float, default=2.0)
    parser.add_argument("--motion-info-timeout", type=float, default=2.0)
    parser.add_argument(
        "--required-initial-state",
        type=lambda value: int(value, 0),
        default=0,
    )
    parser.add_argument(
        "--cart-state",
        type=lambda value: int(value, 0),
        default=0x10,
    )
    parser.add_argument("--cart-entry-timeout", type=float, default=1.50)
    parser.add_argument("--cart-settle-seconds", type=float, default=0.50)
    parser.add_argument("--cart-exit-timeout", type=float, default=1.50)
    parser.add_argument(
        "--stand-state",
        type=lambda value: int(value, 0),
        default=1,
    )
    parser.add_argument(
        "--rl-state",
        type=lambda value: int(value, 0),
        default=17,
    )
    parser.add_argument(
        "--cargo-gait",
        type=lambda value: int(value, 0),
        default=0x5004,
    )
    parser.add_argument(
        "--cargo-exit-state",
        type=lambda value: int(value, 0),
        default=4,
    )
    parser.add_argument("--cargo-entry-timeout", type=float, default=6.0)
    parser.add_argument("--cargo-settle-seconds", type=float, default=0.50)
    parser.add_argument("--cargo-exit-timeout", type=float, default=8.0)
    parser.add_argument("--body-deviation", type=float, default=0.03)
    parser.add_argument("--entry-body-deviation", type=float, default=1.80)
    parser.add_argument("--entry-body-overspeed", type=float, default=2.00)
    parser.add_argument("--body-torque", type=float, default=8.0)
    parser.add_argument("--wheel-torque", type=float, default=5.0)
    parser.add_argument("--entry-wheel-overspeed", type=float, default=0.10)
    parser.add_argument("--cart-entry-stop-speed", type=float, default=0.05)
    parser.add_argument("--wheel-overspeed", type=float, default=0.30)
    parser.add_argument("--desync-min", type=float, default=0.02)
    parser.add_argument("--desync-max", type=float, default=0.08)
    parser.add_argument("--probe-minimum-travel", type=float, default=0.002)
    parser.add_argument("--move-minimum-travel", type=float, default=0.02)
    parser.add_argument("--validation-window", type=float, default=1.0)
    parser.add_argument("--target-tolerance", type=float, default=0.03)
    parser.add_argument("--sync-spread", type=float, default=0.03)
    parser.add_argument("--stability-mad", type=float, default=0.03)
    parser.add_argument("--stop-validation-seconds", type=float, default=0.60)
    parser.add_argument("--stop-speed", type=float, default=0.05)
    args = parser.parse_args()
    if not 2.0 <= args.duration <= 8.0:
        parser.error("--duration must be within 2..8 seconds")
    if not 10.0 <= args.rate <= 50.0:
        parser.error("--rate must be within 10..50 Hz")
    if not 0.05 <= args.wheel_speed <= 0.30:
        parser.error("--wheel-speed must be within 0.05..0.30 rad/s")
    return args


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = MotionLayerWheelController(args)
    result = 1
    release_ok = True
    try:
        if args.stage == "read-only":
            node.run_read_only()
        else:
            node.run_active()
        result = 0
    except Exception as error:
        print(f"ERROR {type(error).__name__}: {error}", flush=True)
    finally:
        if args.stage != "read-only":
            release_ok = node.release()
            if not release_ok:
                result = 1
        node.report()
        node.destroy_node()
        rclpy.shutdown()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
