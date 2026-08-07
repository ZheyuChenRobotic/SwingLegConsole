#!/usr/bin/env python3
"""Passively capture all 16 raw CD1 ECAN feedback slots.

This source is kept on the PC and executed remotely through ``python3 -``.
It opens one read-only AF_PACKET listener, never sends a packet, and never
creates or edits a robot-side file.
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
    """Keep only checksum candidates with the DRDR/0x8921 wire header."""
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
        raise OSError(error_number, "attach ECAN feedback filter failed")
    return instructions


def receive_vendor_frame(
    descriptor: socket.socket,
    *,
    interface_index: int,
    source_mac: bytes,
) -> bytes:
    """Mirror the vendor SocketRaw recvfrom ABI without sending a packet."""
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


def parse_feedback_frame(
    frame: bytes,
) -> list[tuple[int, int, float, float, float]] | None:
    """Return channel, motor id, position, velocity and torque for 16 slots."""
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
    if expected_checksum != actual_checksum:
        return None

    result: list[tuple[int, int, float, float, float]] = []
    for index in range(JOINT_COUNT):
        values = JOINT_UNIT.unpack_from(
            frame,
            FEEDBACK_UNIT_OFFSET + index * JOINT_UNIT_SIZE,
        )
        marker, channel, motor_id, _flags = values[:4]
        position, velocity, torque = values[4:7]
        if marker != 0x79 or not all(
            math.isfinite(value) for value in (position, velocity, torque)
        ):
            return None
        result.append((channel, motor_id, position, velocity, torque))
    return result


class SlotStats:
    def __init__(self) -> None:
        self.channel = -1
        self.motor_id = -1
        self.initial = math.nan
        self.final = math.nan
        self.minimum = math.inf
        self.maximum = -math.inf
        self.velocity_abs_max = 0.0
        self.torque_abs_max = 0.0

    def update(
        self,
        channel: int,
        motor_id: int,
        position: float,
        velocity: float,
        torque: float,
    ) -> None:
        self.channel = channel
        self.motor_id = motor_id
        if not math.isfinite(self.initial):
            self.initial = position
        self.final = position
        self.minimum = min(self.minimum, position)
        self.maximum = max(self.maximum, position)
        self.velocity_abs_max = max(self.velocity_abs_max, abs(velocity))
        self.torque_abs_max = max(self.torque_abs_max, abs(torque))

    @property
    def complete(self) -> bool:
        return math.isfinite(self.initial) and math.isfinite(self.final)

    @property
    def movement_range(self) -> float:
        return self.maximum - self.minimum if self.complete else math.nan


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--interface", default="eth1")
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--sample-interval", type=float, default=0.25)
    args = parser.parse_args()
    if not 1.0 <= args.seconds <= 60.0:
        parser.error("--seconds must be between 1 and 60")
    if not 0.10 <= args.sample_interval <= 2.0:
        parser.error("--sample-interval must be between 0.10 and 2.0")

    descriptor = socket.socket(
        socket.AF_PACKET,
        socket.SOCK_RAW,
        socket.htons(ETH_P_ALL),
    )
    # This CD1 image exposes the ECAN receive queue through the vendor's
    # non-standard MSG_CMSG_COMPAT bit.  A normal bound AF_PACKET listener
    # (and libpcap/tcpdump) sees only unrelated Ethernet traffic while the
    # vendor runtime is active.  Match the proven SocketRaw recvfrom call:
    # leave the socket unbound and pass the signed 0x80000000 flag.
    descriptor.setblocking(False)
    feedback_filter = attach_feedback_filter(descriptor)
    interface_index = socket.if_nametoindex(args.interface)
    interface_request = struct.pack(
        "256s",
        args.interface.encode("ascii")[:15],
    )
    interface_response = fcntl.ioctl(
        descriptor.fileno(),
        SIOCGIFHWADDR,
        interface_request,
    )
    source_mac = interface_response[18:24]
    stats = [SlotStats() for _ in range(JOINT_COUNT)]
    packets = 0
    candidates = 0
    frames = 0
    receive_errors = 0
    started = time.monotonic()
    deadline = started + args.seconds
    next_sample = started
    print(
        f"RAW_FEEDBACK_READY interface={args.interface} "
        f"seconds={args.seconds:.3f} send_count=0",
        flush=True,
    )
    try:
        while time.monotonic() < deadline:
            readable, _, _ = select.select([descriptor], [], [], 0.05)
            if not readable:
                continue
            try:
                frame = receive_vendor_frame(
                    descriptor,
                    interface_index=interface_index,
                    source_mac=source_mac,
                )
            except BlockingIOError:
                continue
            except OSError:
                # The vendor kernel may wake the raw descriptor for an
                # unrelated queue and reject that individual read.  The
                # production C++ listener treats this as transient too.
                receive_errors += 1
                continue
            packets += 1
            if (
                len(frame) >= 20
                and frame[12:16] == b"DRDR"
                and int.from_bytes(frame[18:20], "little") == FEEDBACK_COMMAND
            ):
                candidates += 1
            values = parse_feedback_frame(frame)
            if values is None:
                continue
            frames += 1
            for index, values_for_slot in enumerate(values):
                stats[index].update(*values_for_slot)
            now = time.monotonic()
            if now >= next_sample:
                moving = sorted(
                    (
                        (slot.movement_range, index)
                        for index, slot in enumerate(stats)
                        if slot.complete
                    ),
                    reverse=True,
                )[:4]
                summary = " ".join(
                    f"slot={index} range={movement_range:.6f}"
                    for movement_range, index in moving
                )
                print(
                    f"RAW_FEEDBACK_SAMPLE elapsed={now - started:.3f} "
                    f"frames={frames} {summary}",
                    flush=True,
                )
                next_sample = now + args.sample_interval
    finally:
        descriptor.close()
        del feedback_filter

    print(
        f"RAW_FEEDBACK_END packets={packets} candidates={candidates} "
        f"frames={frames} receive_errors={receive_errors} send_count=0",
        flush=True,
    )
    for index, slot in enumerate(stats):
        if not slot.complete:
            continue
        print(
            f"RAW_FEEDBACK_RESULT slot={index} "
            f"assumed_leg={index // 4 + 1} assumed_joint={index % 4 + 1} "
            f"channel={slot.channel} motor_id={slot.motor_id} "
            f"initial={slot.initial:.6f} final={slot.final:.6f} "
            f"min={slot.minimum:.6f} max={slot.maximum:.6f} "
            f"range={slot.movement_range:.6f} "
            f"velocity_abs_max={slot.velocity_abs_max:.6f} "
            f"torque_abs_max={slot.torque_abs_max:.6f}",
            flush=True,
        )
    return 0 if frames else 2


if __name__ == "__main__":
    raise SystemExit(main())
