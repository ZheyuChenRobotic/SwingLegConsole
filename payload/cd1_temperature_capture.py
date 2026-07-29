#!/usr/bin/env python3
"""Read CD1 joint temperatures from the ROS feedback topics without commanding motion."""

from __future__ import annotations

import argparse
import math
import time

import rclpy
from drdds.msg import JointsData
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class TemperatureCapture(Node):
    def __init__(self) -> None:
        super().__init__("cd1_temperature_capture")
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(JointsData, "/JOINTS_DATA", self.on_data, qos)
        self.create_subscription(JointsData, "/JOINTS_DATA_10HZ", self.on_data, qos)
        self.latest: list[tuple[float, float] | None] = [None] * 16
        self.maximum: list[tuple[float, float] | None] = [None] * 16
        self.frames = 0
        self.next_report = time.monotonic()

    def on_data(self, message: JointsData) -> None:
        joints = message.data.joints_data
        if len(joints) != 16:
            return
        self.frames += 1
        for index, joint in enumerate(joints):
            motor = float(joint.motion_temp)
            driver = float(joint.driver_temp)
            if not (math.isfinite(motor) and math.isfinite(driver)):
                continue
            self.latest[index] = (motor, driver)
            previous = self.maximum[index]
            self.maximum[index] = (
                max(motor, previous[0]) if previous else motor,
                max(driver, previous[1]) if previous else driver,
            )
        now = time.monotonic()
        if now < self.next_report:
            return
        self.next_report = now + 1.0
        values = []
        for index, sample in enumerate(self.latest):
            if sample is None:
                continue
            values.append(
                f"L{index // 4 + 1}J{index % 4 + 1}="
                f"{sample[0]:.1f}/{sample[1]:.1f}C"
            )
        print("TEMP_LIVE frames=" + str(self.frames) + " " + " ".join(values), flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=15.0)
    args = parser.parse_args()
    rclpy.init()
    node = TemperatureCapture()
    try:
        deadline = time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f"TEMP_CAPTURE_FRAMES={node.frames}", flush=True)
        for index, sample in enumerate(node.maximum):
            if sample is None:
                continue
            print(
                f"TEMP_RESULT leg={index // 4 + 1} joint={index % 4 + 1} "
                f"motor_max={sample[0]:.2f}C driver_max={sample[1]:.2f}C",
                flush=True,
            )
        return 0 if node.frames else 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
