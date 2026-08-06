#!/usr/bin/env python3
"""Passively capture all 16 raw CD1 ECAN feedback slots.

This source is kept on the PC and executed remotely through ``python3 -``.
It opens one read-only AF_PACKET listener, never sends a packet, and never
creates or edits a robot-side file.
"""

from __future__ import annotations

import argparse
import math
import socket
import struct
import time


JOINT_COUNT = 16
ETH_P_ALL = 0x0003
FEEDBACK_COMMAND = 0x8921
FEEDBACK_DATA_OFFSET = 24
FEEDBACK_PREFIX_SIZE = 40
JOINT_UNIT_SIZE = 24
FEEDBACK_UNIT_OFFSET = FEEDBACK_DATA_OFFSET + FEEDBACK_PREFIX_SIZE
MINIMUM_FEEDBACK_DATA_SIZE = FEEDBACK_PREFIX_SIZE + JOINT_COUNT * JOINT_UNIT_SIZE
JOINT_UNIT = struct.Struct("<BBBBfffhhHH")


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
    descriptor.bind((args.interface, 0))
    descriptor.settimeout(0.05)
    stats = [SlotStats() for _ in range(JOINT_COUNT)]
    packets = 0
    candidates = 0
    frames = 0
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
            try:
                frame = descriptor.recv(2048)
            except socket.timeout:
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

    print(
        f"RAW_FEEDBACK_END packets={packets} candidates={candidates} "
        f"frames={frames} send_count=0",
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
