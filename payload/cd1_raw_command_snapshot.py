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
MAX_COMMAND_VELOCITY_RAD_S = 0.001
MAX_COMMAND_POSITION_DRIFT_RAD = 0.002
MAX_COMMAND_TORQUE_NM = 30.0
MAX_COMMAND_TORQUE_DRIFT_NM = 0.25
MINIMUM_STABLE_FRAMES = 5
MINIMUM_STABLE_SECONDS = 0.20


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
        position, velocity, torque = (
            float(values[4]),
            float(values[5]),
            float(values[6]),
        )
        kp, kd, control = int(values[7]), int(values[8]), int(values[9])
        if (
            abs(position) > 20.0
            or abs(velocity) > MAX_COMMAND_VELOCITY_RAD_S
            or abs(torque) > MAX_COMMAND_TORQUE_NM
        ):
            return False
        if not 0 <= kp <= 1000 or not 0 <= kd <= 100:
            return False
        if index % 4 == 3:
            if control not in (4, 60):
                return False
        elif control != 4:
            return False
    return True


def command_positions(frame: bytes) -> tuple[float, ...]:
    return tuple(
        float(UNIT.unpack_from(frame, UNIT_OFFSET + index * UNIT.size)[4])
        for index in range(JOINT_COUNT)
    )


def command_torques(frame: bytes) -> tuple[float, ...]:
    return tuple(
        float(UNIT.unpack_from(frame, UNIT_OFFSET + index * UNIT.size)[6])
        for index in range(JOINT_COUNT)
    )


def command_hold_signature(frame: bytes) -> tuple[tuple[int, int, int], ...]:
    """Return gain/control fields that must not change during proof."""
    return tuple(
        (
            int(values[7]),
            int(values[8]),
            int(values[9]),
        )
        for index in range(JOINT_COUNT)
        for values in (
            UNIT.unpack_from(frame, UNIT_OFFSET + index * UNIT.size),
        )
    )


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
    stable_started: float | None = None
    stable_frames = 0
    stable_minimum = [math.inf] * JOINT_COUNT
    stable_maximum = [-math.inf] * JOINT_COUNT
    stable_torque_minimum = [math.inf] * JOINT_COUNT
    stable_torque_maximum = [-math.inf] * JOINT_COUNT
    stable_hold_signature: tuple[tuple[int, int, int], ...] | None = None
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
            candidate = (
                len(frame) == FRAME_SIZE
                and frame[12:16] == b"DRDR"
                and int.from_bytes(frame[18:20], "little") == JOINT_COMMAND
            )
            if candidate:
                candidates += 1
            if valid_joint_command(frame):
                now = time.monotonic()
                positions = command_positions(frame)
                torques = command_torques(frame)
                hold_signature = command_hold_signature(frame)
                if stable_started is None:
                    stable_started = now
                    stable_frames = 1
                    stable_minimum = list(positions)
                    stable_maximum = list(positions)
                    stable_torque_minimum = list(torques)
                    stable_torque_maximum = list(torques)
                    stable_hold_signature = hold_signature
                else:
                    next_minimum = [
                        min(current, value)
                        for current, value in zip(stable_minimum, positions)
                    ]
                    next_maximum = [
                        max(current, value)
                        for current, value in zip(stable_maximum, positions)
                    ]
                    next_torque_minimum = [
                        min(current, value)
                        for current, value in zip(
                            stable_torque_minimum, torques
                        )
                    ]
                    next_torque_maximum = [
                        max(current, value)
                        for current, value in zip(
                            stable_torque_maximum, torques
                        )
                    ]
                    if any(
                        upper - lower > MAX_COMMAND_POSITION_DRIFT_RAD
                        for lower, upper in zip(next_minimum, next_maximum)
                    ) or any(
                        upper - lower > MAX_COMMAND_TORQUE_DRIFT_NM
                        for lower, upper in zip(
                            next_torque_minimum, next_torque_maximum
                        )
                    ) or hold_signature != stable_hold_signature:
                        # A changing position target is not a stationary hold.
                        # Restart the proof window at this newest valid frame.
                        stable_started = now
                        stable_frames = 1
                        stable_minimum = list(positions)
                        stable_maximum = list(positions)
                        stable_torque_minimum = list(torques)
                        stable_torque_maximum = list(torques)
                        stable_hold_signature = hold_signature
                        snapshot = None
                    else:
                        stable_frames += 1
                        stable_minimum = next_minimum
                        stable_maximum = next_maximum
                        stable_torque_minimum = next_torque_minimum
                        stable_torque_maximum = next_torque_maximum
                if (
                    stable_frames >= MINIMUM_STABLE_FRAMES
                    and stable_started is not None
                    and now - stable_started >= MINIMUM_STABLE_SECONDS
                ):
                    snapshot = frame
                    # Stop at the end of the proven stationary window so the
                    # handoff follows the newest evidence without another
                    # unobserved portion of the two-second timeout.
                    break
            elif candidate:
                # A moving/invalid command frame interrupts the proof.  Do not
                # join stationary samples across an intervening active target.
                stable_started = None
                stable_frames = 0
                stable_minimum = [math.inf] * JOINT_COUNT
                stable_maximum = [-math.inf] * JOINT_COUNT
                stable_torque_minimum = [math.inf] * JOINT_COUNT
                stable_torque_maximum = [-math.inf] * JOINT_COUNT
                stable_hold_signature = None
                snapshot = None
    finally:
        descriptor.close()

    if snapshot is None:
        print(
            "MOTION_COMMAND_SNAPSHOT_FAILED "
            f"packets={packets} candidates={candidates} "
            f"stable_frames={stable_frames} send_count=0",
            flush=True,
        )
        return 2

    # The launcher removes its own previous tmpfs object before invoking us.
    # O_EXCL turns any concurrent recreation of this predictable safety path
    # into a hard failure instead of letting root truncate an object it did not
    # create.
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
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
        or status.st_uid != 0
        or status.st_gid != 0
        or stat.S_IMODE(status.st_mode) != 0o600
        or status.st_nlink != 1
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
        f"stable_frames={stable_frames} "
        f"stable_min_seconds={MINIMUM_STABLE_SECONDS:.3f} "
        f"position_drift_limit={MAX_COMMAND_POSITION_DRIFT_RAD:.6f} "
        f"torque_drift_limit={MAX_COMMAND_TORQUE_DRIFT_NM:.6f} "
        f"bytes={status.st_size} send_count=0 persistent_robot_write=0",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
