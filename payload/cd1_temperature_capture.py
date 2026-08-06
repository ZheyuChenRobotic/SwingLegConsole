#!/usr/bin/env python3
"""Read all 16 CD1 temperatures without sending any joint or ECAN command.

The monitor prefers passive raw-ECAN observation because it uses little memory
and remains available while the motion stack owns the bus.  If raw-socket
permission is unavailable, it lazily subscribes to the existing 10 Hz ROS
topic.  Both sources keep only their latest complete 16-joint sample.
"""

from __future__ import annotations

import argparse
import math
import socket
import struct
import time
from typing import Any


JOINT_COUNT = 16
ETH_P_ALL = 0x0003
FEEDBACK_COMMAND = 0x8921
FEEDBACK_DATA_OFFSET = 24
FEEDBACK_PREFIX_SIZE = 40
JOINT_UNIT_SIZE = 24
FEEDBACK_UNIT_OFFSET = FEEDBACK_DATA_OFFSET + FEEDBACK_PREFIX_SIZE
MINIMUM_FEEDBACK_DATA_SIZE = FEEDBACK_PREFIX_SIZE + JOINT_COUNT * JOINT_UNIT_SIZE
JOINT_UNIT = struct.Struct("<BBBBfffhhHH")
RAW_TEMPERATURE_SCALE = 0.01


class TemperatureState:
    def __init__(self) -> None:
        self.latest: list[tuple[float, float] | None] = [None] * JOINT_COUNT
        self.maximum: list[tuple[float, float] | None] = [None] * JOINT_COUNT
        self.frames = 0
        self.last_frame_at = 0.0

    def update(self, values: list[tuple[float, float]]) -> None:
        if len(values) != JOINT_COUNT:
            return
        self.frames += 1
        self.last_frame_at = time.monotonic()
        for index, (motor, driver) in enumerate(values):
            if not (math.isfinite(motor) and math.isfinite(driver)):
                return
            self.latest[index] = (motor, driver)
            previous = self.maximum[index]
            self.maximum[index] = (
                max(motor, previous[0]) if previous else motor,
                max(driver, previous[1]) if previous else driver,
            )

    def complete(self) -> bool:
        return all(sample is not None for sample in self.latest)

    def fresh(self, maximum_age: float) -> bool:
        return self.complete() and time.monotonic() - self.last_frame_at <= maximum_age


def parse_raw_temperature_frame(
    frame: bytes,
) -> list[tuple[float, float]] | None:
    """Decode a validated 0x8921 feedback frame; never creates a command."""
    if (
        len(frame) < FEEDBACK_UNIT_OFFSET + JOINT_COUNT * JOINT_UNIT_SIZE
        or frame[12:16] != b"DRDR"
        or int.from_bytes(frame[18:20], "little") != FEEDBACK_COMMAND
    ):
        return None
    data_size = int.from_bytes(frame[20:22], "little")
    if (
        data_size < MINIMUM_FEEDBACK_DATA_SIZE
        or len(frame) < FEEDBACK_DATA_OFFSET + data_size
    ):
        return None
    expected_checksum = int.from_bytes(frame[22:24], "little")
    actual_checksum = (
        sum(frame[FEEDBACK_DATA_OFFSET : FEEDBACK_DATA_OFFSET + data_size])
        & 0xFFFF
    )
    if actual_checksum != expected_checksum:
        return None

    result: list[tuple[float, float]] = []
    for index in range(JOINT_COUNT):
        unit = JOINT_UNIT.unpack_from(
            frame,
            FEEDBACK_UNIT_OFFSET + index * JOINT_UNIT_SIZE,
        )
        marker, _channel, _motor_id, _flags = unit[:4]
        position, velocity, torque = unit[4:7]
        motor_raw, driver_raw = unit[7:9]
        if (
            marker != 0x79
            or not all(math.isfinite(value) for value in (position, velocity, torque))
            or not -4000 <= motor_raw <= 20000
            or not -4000 <= driver_raw <= 20000
        ):
            return None
        result.append(
            (
                motor_raw * RAW_TEMPERATURE_SCALE,
                driver_raw * RAW_TEMPERATURE_SCALE,
            )
        )
    return result


class RawEcanTemperatureReader:
    def __init__(self, interface: str = "eth1") -> None:
        self.socket = socket.socket(
            socket.AF_PACKET,
            socket.SOCK_RAW,
            socket.htons(ETH_P_ALL),
        )
        self.socket.bind((interface, 0))
        self.socket.setblocking(False)
        self.state = TemperatureState()
        self.packets = 0
        self.feedback_candidates = 0

    def poll(self, maximum_packets: int = 64) -> None:
        for _ in range(maximum_packets):
            try:
                frame = self.socket.recv(2048)
            except BlockingIOError:
                break
            self.packets += 1
            if (
                len(frame) >= 20
                and frame[12:16] == b"DRDR"
                and int.from_bytes(frame[18:20], "little") == FEEDBACK_COMMAND
            ):
                self.feedback_candidates += 1
            values = parse_raw_temperature_frame(frame)
            if values is not None:
                self.state.update(values)

    def close(self) -> None:
        self.socket.close()


def create_ros_capture(topic: str) -> tuple[Any, Any, TemperatureState]:
    """Import ROS only when raw feedback is absent to minimize resident memory."""
    import rclpy
    from drdds.msg import JointsData
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )

    state = TemperatureState()

    class RosTemperatureCapture(Node):
        def __init__(self) -> None:
            super().__init__("cd1_temperature_capture")
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(JointsData, topic, self.on_data, qos)

        def on_data(self, message: Any) -> None:
            joints = message.data.joints_data
            if len(joints) != JOINT_COUNT:
                return
            values = [
                (float(joint.motion_temp), float(joint.driver_temp))
                for joint in joints
            ]
            state.update(values)

    rclpy.init()
    return rclpy, RosTemperatureCapture(), state


def print_snapshot(state: TemperatureState, source: str) -> None:
    if not state.complete():
        return
    values = [
        f"L{index // 4 + 1}J{index % 4 + 1}="
        f"{sample[0]:.2f}/{sample[1]:.2f}C"
        for index, sample in enumerate(state.latest)
        if sample is not None
    ]
    print(
        f"TEMP_SNAPSHOT frames={state.frames} source={source} "
        + " ".join(values),
        flush=True,
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--stream", action="store_true")
    parser.add_argument("--interval", type=float, default=0.2)
    parser.add_argument("--session-token", default="")
    parser.add_argument(
        "--source",
        choices=("auto", "ecan", "ros"),
        default="auto",
    )
    parser.add_argument(
        "--topic",
        choices=("/JOINTS_DATA", "/JOINTS_DATA_10HZ"),
        default="/JOINTS_DATA_10HZ",
    )
    args = parser.parse_args()
    if args.duration <= 0.0:
        parser.error("--duration must be positive")
    if not 0.1 <= args.interval <= 5.0:
        parser.error("--interval must be between 0.1 and 5.0 seconds")

    raw_reader: RawEcanTemperatureReader | None = None
    if args.source != "ros":
        try:
            raw_reader = RawEcanTemperatureReader()
        except (OSError, PermissionError):
            if args.source == "ecan":
                raise
    ros_api = None
    ros_node = None
    ros_state: TemperatureState | None = None
    started_at = time.monotonic()
    deadline = started_at + args.duration
    next_report = started_at
    next_waiting_report = started_at
    reported_maximum: list[tuple[float, float] | None] = [None] * JOINT_COUNT
    reported_frames = 0

    print(
        f"TEMP_STREAM_READY source_mode={args.source} topic={args.topic} "
        f"interval={args.interval:.3f}",
        flush=True,
    )
    try:
        while args.stream or time.monotonic() < deadline:
            now = time.monotonic()
            if raw_reader is not None:
                raw_reader.poll()
            raw_state = raw_reader.state if raw_reader is not None else None
            raw_fresh = raw_state is not None and raw_state.fresh(1.0)

            # A privileged raw listener sees the same ECAN source used by the
            # DDS bridge, with far less memory. ROS is only a fallback when
            # raw-socket permission is unavailable.
            if ros_node is None and raw_reader is None:
                ros_api, ros_node, ros_state = create_ros_capture(args.topic)
            if ros_node is not None:
                ros_api.spin_once(ros_node, timeout_sec=0.02)
            else:
                time.sleep(0.02)

            source = ""
            selected: TemperatureState | None = None
            if raw_state is not None and raw_state.fresh(1.0):
                source, selected = "ecan", raw_state
            elif ros_state is not None and ros_state.fresh(2.0):
                source, selected = "ros", ros_state

            now = time.monotonic()
            if selected is not None and now >= next_report:
                print_snapshot(selected, source)
                next_report = now + args.interval
                next_waiting_report = now + 1.0
                reported_frames += 1
                for index, sample in enumerate(selected.latest):
                    if sample is None:
                        continue
                    previous = reported_maximum[index]
                    reported_maximum[index] = (
                        max(sample[0], previous[0]) if previous else sample[0],
                        max(sample[1], previous[1]) if previous else sample[1],
                    )
            elif selected is None and now >= next_waiting_report:
                raw_frames = raw_state.frames if raw_state is not None else 0
                ros_frames = ros_state.frames if ros_state is not None else 0
                raw_packets = raw_reader.packets if raw_reader is not None else 0
                raw_candidates = (
                    raw_reader.feedback_candidates if raw_reader is not None else 0
                )
                print(
                    f"TEMP_WAITING raw_packets={raw_packets} "
                    f"raw_candidates={raw_candidates} raw_frames={raw_frames} "
                    f"ros_frames={ros_frames}",
                    flush=True,
                )
                next_waiting_report = now + 1.0

        if args.stream:
            return 0
        print(f"TEMP_CAPTURE_FRAMES={reported_frames}", flush=True)
        for index, sample in enumerate(reported_maximum):
            if sample is None:
                continue
            print(
                f"TEMP_RESULT leg={index // 4 + 1} joint={index % 4 + 1} "
                f"motor_max={sample[0]:.2f}C driver_max={sample[1]:.2f}C",
                flush=True,
            )
        return 0 if reported_frames else 2
    finally:
        if raw_reader is not None:
            raw_reader.close()
        if ros_node is not None:
            ros_node.destroy_node()
            ros_api.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
