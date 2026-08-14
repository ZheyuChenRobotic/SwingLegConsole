#!/usr/bin/env python3
"""Read all 16 CD1 temperatures without sending any joint or ECAN command.

The monitor prefers passive raw-ECAN observation because it uses little memory
and remains available while the motion stack owns the bus.  If raw-socket
permission is unavailable, it lazily subscribes to the existing 10 Hz ROS
topic.  Both sources keep only their latest complete 16-joint sample.
"""

from __future__ import annotations

import argparse
import ctypes
import errno
import fcntl
import math
import select
import socket
import struct
import time
from typing import Any


JOINT_COUNT = 16
ETH_P_ALL = 0x0003
VENDOR_RECV_FLAGS = -0x80000000
SIOCGIFHWADDR = 0x8927
SO_ATTACH_FILTER = 26
FEEDBACK_COMMAND = 0x8921
FEEDBACK_DATA_OFFSET = 24
FEEDBACK_PREFIX_SIZE = 40
JOINT_UNIT_SIZE = 24
FEEDBACK_UNIT_OFFSET = FEEDBACK_DATA_OFFSET + FEEDBACK_PREFIX_SIZE
MINIMUM_FEEDBACK_DATA_SIZE = FEEDBACK_PREFIX_SIZE + JOINT_COUNT * JOINT_UNIT_SIZE
JOINT_UNIT = struct.Struct("<BBBBfffhhHH")
RAW_TEMPERATURE_SCALE = 0.01


class SockaddrLl(ctypes.Structure):
    _fields_ = (
        ("sll_family", ctypes.c_ushort),
        ("sll_protocol", ctypes.c_ushort),
        ("sll_ifindex", ctypes.c_int),
        ("sll_hatype", ctypes.c_ushort),
        ("sll_pkttype", ctypes.c_ubyte),
        ("sll_halen", ctypes.c_ubyte),
        ("sll_addr", ctypes.c_ubyte * 8),
    )


class SockFilter(ctypes.Structure):
    _fields_ = (
        ("code", ctypes.c_ushort),
        ("jt", ctypes.c_ubyte),
        ("jf", ctypes.c_ubyte),
        ("k", ctypes.c_uint32),
    )


class SockFprog(ctypes.Structure):
    _fields_ = (
        ("length", ctypes.c_ushort),
        ("filters", ctypes.POINTER(SockFilter)),
    )


LIBC = ctypes.CDLL(None, use_errno=True)
LIBC.recvfrom.argtypes = (
    ctypes.c_int,
    ctypes.c_void_p,
    ctypes.c_size_t,
    ctypes.c_int,
    ctypes.POINTER(SockaddrLl),
    ctypes.POINTER(ctypes.c_uint32),
)
LIBC.recvfrom.restype = ctypes.c_ssize_t
LIBC.setsockopt.argtypes = (
    ctypes.c_int,
    ctypes.c_int,
    ctypes.c_int,
    ctypes.c_void_p,
    ctypes.c_uint32,
)
LIBC.setsockopt.restype = ctypes.c_int


def attach_feedback_filter(descriptor: socket.socket) -> object:
    instructions = (SockFilter * 6)(
        SockFilter(0x20, 0, 0, 12),
        SockFilter(0x15, 0, 3, 0x44524452),
        SockFilter(0x28, 0, 0, 18),
        SockFilter(0x15, 0, 1, 0x2189),
        SockFilter(0x06, 0, 0, 2048),
        SockFilter(0x06, 0, 0, 0),
    )
    program = SockFprog(len(instructions), instructions)
    if LIBC.setsockopt(
        descriptor.fileno(),
        socket.SOL_SOCKET,
        SO_ATTACH_FILTER,
        ctypes.byref(program),
        ctypes.sizeof(program),
    ) != 0:
        error_number = ctypes.get_errno()
        raise OSError(error_number, "attach ECAN temperature filter failed")
    return instructions


def receive_vendor_frame(
    descriptor: socket.socket,
    *,
    interface_index: int,
    source_mac: bytes,
) -> bytes:
    address = SockaddrLl()
    address.sll_family = socket.AF_PACKET
    address.sll_ifindex = interface_index
    address.sll_halen = len(source_mac)
    for index, value in enumerate(source_mac):
        address.sll_addr[index] = value
    address_size = ctypes.c_uint32(ctypes.sizeof(address))
    storage = ctypes.create_string_buffer(2048)
    received = LIBC.recvfrom(
        descriptor.fileno(),
        storage,
        len(storage),
        VENDOR_RECV_FLAGS,
        ctypes.byref(address),
        ctypes.byref(address_size),
    )
    if received < 0:
        error_number = ctypes.get_errno()
        if error_number in (errno.EAGAIN, errno.EWOULDBLOCK):
            raise BlockingIOError(error_number, "vendor ECAN queue is empty")
        raise OSError(error_number, "vendor ECAN recvfrom failed")
    if received > len(storage):
        return b""
    return storage.raw[:received]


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
        self.interface = interface
        self.interface_index = socket.if_nametoindex(interface)
        self.socket: socket.socket
        self._feedback_filter: object
        self.source_mac = b""
        self.state = TemperatureState()
        self.packets = 0
        self.feedback_candidates = 0
        self.receive_errors = 0
        self.socket_reopens = 0
        self._next_reopen_at = 0.0
        self._open_socket()

    def _open_socket(self) -> None:
        descriptor = socket.socket(
            socket.AF_PACKET,
            socket.SOCK_RAW,
            socket.htons(ETH_P_ALL),
        )
        descriptor.setblocking(False)
        interface_request = struct.pack(
            "256s",
            self.interface.encode("ascii")[:15],
        )
        interface_response = fcntl.ioctl(
            descriptor.fileno(),
            SIOCGIFHWADDR,
            interface_request,
        )
        self.source_mac = interface_response[18:24]
        feedback_filter = attach_feedback_filter(descriptor)
        self.socket = descriptor
        self._feedback_filter = feedback_filter
        self.socket_reopens += 1
        # The vendor kernel provides the current ECAN receive batch to a new
        # compatible socket but does not continuously clone later batches to
        # a second observer. Reopening remains receive-only and gives the PC a
        # fresh snapshot without sending init, handshake, or motion frames.
        self._next_reopen_at = time.monotonic() + 0.18

    def _reopen_if_due(self) -> None:
        if time.monotonic() < self._next_reopen_at:
            return
        old_socket = self.socket
        old_filter = self._feedback_filter
        self._open_socket()
        old_socket.close()
        del old_filter

    def poll(self, maximum_packets: int = 64) -> None:
        self._reopen_if_due()
        for _ in range(maximum_packets):
            readable, _, _ = select.select([self.socket], [], [], 0.0)
            if not readable:
                break
            try:
                frame = receive_vendor_frame(
                    self.socket,
                    interface_index=self.interface_index,
                    source_mac=self.source_mac,
                )
            except BlockingIOError:
                break
            except OSError:
                self.receive_errors += 1
                continue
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
        del self._feedback_filter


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
                    f"raw_receive_errors="
                    f"{raw_reader.receive_errors if raw_reader is not None else 0} "
                    f"raw_socket_reopens="
                    f"{raw_reader.socket_reopens if raw_reader is not None else 0} "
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
