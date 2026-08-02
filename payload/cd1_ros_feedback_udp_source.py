#!/usr/bin/env python3
"""Stream existing ROS joint feedback to the identity node over runtime UDP.

This source is kept on the PC and is executed remotely through ``python3 -``.
It never publishes a ROS command and never writes a robot-side file.
"""

import argparse
import math
import socket
import struct
import time

import rclpy
from drdds.msg import JointsData
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


PACKET = struct.Struct("<4sI48f")
MAGIC = b"C1FB"


class FeedbackSource(Node):
    def __init__(
        self,
        destination: str,
        port: int,
        seconds: float,
        watch_leg: int,
        watch_joint: int,
    ) -> None:
        super().__init__("cd1_pc_streamed_feedback_source")
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(JointsData, "/JOINTS_DATA_10HZ", self.on_data, qos)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.target = (destination, port)
        self.deadline = time.monotonic() + seconds
        self.started_at = time.monotonic()
        self.watch_index = (watch_leg - 1) * 4 + (watch_joint - 1)
        self.sequence = 0
        self.frames = 0
        self.last_log = 0.0
        self.started_at = time.monotonic()
        self.last_leg3_sample_log = 0.0
        self.minimum = [math.inf] * 16
        self.maximum = [-math.inf] * 16
        self.torque_max = [0.0] * 16
        self.initial = [math.nan] * 16
        self.excursion_announced = [False] * 16

    def on_data(self, message: JointsData) -> None:
        joints = message.data.joints_data
        if len(joints) != 16 or any(int(joint.status_word) != 1 for joint in joints):
            return
        values: list[float] = []
        for index, joint in enumerate(joints):
            triple = (
                float(joint.position),
                float(joint.velocity),
                float(joint.torque),
            )
            if not all(math.isfinite(value) for value in triple):
                return
            if not math.isfinite(self.initial[index]):
                self.initial[index] = triple[0]
            self.minimum[index] = min(self.minimum[index], triple[0])
            self.maximum[index] = max(self.maximum[index], triple[0])
            self.torque_max[index] = max(self.torque_max[index], abs(triple[2]))
            excursion = abs(triple[0] - self.initial[index])
            if (
                index != self.watch_index
                and excursion >= 0.010
                and not self.excursion_announced[index]
            ):
                self.excursion_announced[index] = True
                print(
                    f"ROS_FEEDBACK_UNSELECTED_EXCURSION "
                    f"elapsed={time.monotonic() - self.started_at:.3f} "
                    f"leg={index // 4 + 1} joint={index % 4 + 1} "
                    f"initial={self.initial[index]:.6f} "
                    f"actual={triple[0]:.6f} delta={excursion:.6f}",
                    flush=True,
                )
            values.extend(triple)
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        self.sock.sendto(PACKET.pack(MAGIC, self.sequence, *values), self.target)
        self.frames += 1
        now = time.monotonic()
        if self.frames == 1:
            print(
                f"ROS_FEEDBACK_SOURCE_ACTIVE destination={self.target[0]}:{self.target[1]}",
                flush=True,
            )
        if now - self.last_leg3_sample_log >= 0.25:
            leg3 = joints[8:12]
            print(
                f"ROS_FEEDBACK_SAMPLE elapsed={now - self.started_at:.3f} "
                f"leg=3 "
                f"j1_position={float(leg3[0].position):.6f} "
                f"j1_torque={float(leg3[0].torque):.6f} "
                f"j2_position={float(leg3[1].position):.6f} "
                f"j2_torque={float(leg3[1].torque):.6f} "
                f"j3_position={float(leg3[2].position):.6f} "
                f"j3_torque={float(leg3[2].torque):.6f} "
                f"j4_position={float(leg3[3].position):.6f} "
                f"j4_torque={float(leg3[3].torque):.6f}",
                flush=True,
            )
            self.last_leg3_sample_log = now
        if now - self.last_log >= 1.0:
            offset = self.watch_index * 3
            print(
                f"ROS_FEEDBACK_SOURCE frames={self.frames} "
                f"watch_leg={self.watch_index // 4 + 1} "
                f"watch_joint={self.watch_index % 4 + 1} "
                f"position={values[offset]:.6f} "
                f"torque={values[offset + 2]:.6f}",
                flush=True,
            )
            self.last_log = now


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--destination", required=True)
    parser.add_argument("--port", type=int, default=38192)
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--watch-leg", type=int, choices=(1, 2, 3, 4), default=1)
    parser.add_argument("--watch-joint", type=int, choices=(1, 2, 3, 4), default=1)
    args = parser.parse_args()
    rclpy.init()
    node = FeedbackSource(
        args.destination,
        args.port,
        args.seconds,
        args.watch_leg,
        args.watch_joint,
    )
    try:
        while rclpy.ok() and time.monotonic() < node.deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        print(f"ROS_FEEDBACK_SOURCE_END frames={node.frames}", flush=True)
        for index in range(16):
            if not math.isfinite(node.minimum[index]):
                continue
            print(
                f"ROS_FEEDBACK_RESULT leg={index // 4 + 1} "
                f"joint={index % 4 + 1} "
                f"min={node.minimum[index]:.6f} "
                f"max={node.maximum[index]:.6f} "
                f"range={node.maximum[index] - node.minimum[index]:.6f} "
                f"torque_abs_max={node.torque_max[index]:.6f}",
                flush=True,
            )
        return 0 if node.frames else 2
    finally:
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
