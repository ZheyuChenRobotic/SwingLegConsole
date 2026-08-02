#!/usr/bin/env python3
"""Capture one current motion_master joint command without sending packets.

The source is streamed from the PC. The only robot-side object is a bounded
408-byte tmpfs snapshot consumed by the temporary isolator and removed by the
motion cleanup trap.
"""

from __future__ import annotations

import argparse
import math
import os
import socket
import stat
import struct
import time


ETH_P_ALL = 0x0003
PACKET_OUTGOING = 4
FRAME_SIZE = 408
UNIT_OFFSET = 24
JOINT_COUNT = 16
UNIT = struct.Struct("<BBBBfffhhHH")
JOINT_COMMAND = 0x8912


def valid_joint_command(frame: bytes) -> bool:
    if (
        len(frame) != FRAME_SIZE
        or frame[12:16] != b"DRDR"
        or int.from_bytes(frame[18:20], "little") != JOINT_COMMAND
        or int.from_bytes(frame[20:22], "little") != JOINT_COUNT * UNIT.size
    ):
        return False
    if (
        sum(frame[UNIT_OFFSET:]) & 0xFFFF
    ) != int.from_bytes(frame[22:24], "little"):
        return False
    for index in range(JOINT_COUNT):
        values = UNIT.unpack_from(frame, UNIT_OFFSET + index * UNIT.size)
        if values[0] != 0x79:
            return False
        if not all(math.isfinite(value) for value in values[4:7]):
            return False
    return True


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--interface", default="eth1")
    parser.add_argument("--seconds", type=float, default=2.0)
    parser.add_argument(
        "--output",
        default="/dev/shm/cd1_motion_master_command_v1",
    )
    args = parser.parse_args()
    if not 0.5 <= args.seconds <= 5.0:
        parser.error("--seconds must be between 0.5 and 5")
    if args.output != "/dev/shm/cd1_motion_master_command_v1":
        parser.error("--output is restricted to the approved tmpfs snapshot")

    descriptor = socket.socket(
        socket.AF_PACKET,
        socket.SOCK_RAW,
        socket.htons(ETH_P_ALL),
    )
    descriptor.bind((args.interface, 0))
    descriptor.settimeout(0.05)
    deadline = time.monotonic() + args.seconds
    packets = 0
    candidates = 0
    snapshot: bytes | None = None
    try:
        while time.monotonic() < deadline:
            try:
                frame, address = descriptor.recvfrom(2048)
            except socket.timeout:
                continue
            packets += 1
            packet_type = int(address[2]) if len(address) > 2 else -1
            if packet_type != PACKET_OUTGOING:
                continue
            if (
                len(frame) == FRAME_SIZE
                and frame[12:16] == b"DRDR"
                and int.from_bytes(frame[18:20], "little") == JOINT_COMMAND
            ):
                candidates += 1
            if valid_joint_command(frame):
                snapshot = frame
    finally:
        descriptor.close()

    if snapshot is None:
        print(
            "MOTION_COMMAND_SNAPSHOT_FAILED "
            f"packets={packets} candidates={candidates} send_count=0",
            flush=True,
        )
        return 2

    flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC
    if hasattr(os, "O_NOFOLLOW"):
        flags |= os.O_NOFOLLOW
    output = os.open(args.output, flags, 0o600)
    try:
        written = os.write(output, snapshot)
        os.fsync(output)
    finally:
        os.close(output)
    status = os.stat(args.output, follow_symlinks=False)
    if (
        written != FRAME_SIZE
        or not stat.S_ISREG(status.st_mode)
        or status.st_size != FRAME_SIZE
    ):
        print("MOTION_COMMAND_SNAPSHOT_FAILED reason=write_validation", flush=True)
        return 3

    controls: dict[int, int] = {}
    for index in range(JOINT_COUNT):
        values = UNIT.unpack_from(snapshot, UNIT_OFFSET + index * UNIT.size)
        control = int(values[9])
        controls[control] = controls.get(control, 0) + 1
        print(
            "MOTION_COMMAND_SLOT "
            f"slot={index} leg={index // 4 + 1} joint={index % 4 + 1} "
            f"position={values[4]:+.6f} velocity={values[5]:+.6f} "
            f"torque={values[6]:+.6f} kp={values[7]} kd={values[8]} "
            f"control={control}",
            flush=True,
        )
    print(
        "MOTION_COMMAND_SNAPSHOT_OK "
        f"packets={packets} candidates={candidates} controls={controls} "
        f"bytes={status.st_size} send_count=0 persistent_robot_write=0",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
