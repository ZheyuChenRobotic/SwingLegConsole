#!/usr/bin/env python3
"""Receive runtime ROS feedback and expose the existing isolator SHM ABI.

The source is streamed from the PC over stdin.  The only robot-side object is a
bounded /dev/shm file, removed when the process exits.
"""

import argparse
import fcntl
import mmap
import os
import signal
import socket
import struct
import time


PACKET = struct.Struct("<4sI48f")
JOINT = struct.Struct("<BBBBfffhhHH")
MAGIC = b"C1FB"
SHM_SIZE = 24 + 2048
FRAME_SIZE = 452
DATA_SIZE = 424
FRAME_OFFSET = 24
UNIT_OFFSET = 64
SHM_PATH = "/dev/shm/cd1_joint_feedback_v1"
running = True


def stop(_signum: int, _frame: object) -> None:
    global running
    running = False


def make_frame(packet_sequence: int, values: tuple[float, ...]) -> bytes:
    frame = bytearray(FRAME_SIZE)
    frame[0:6] = b"\xff" * 6
    frame[6:12] = b"\x02\x43\x44\x31\x00\x01"
    frame[12:16] = b"DRDR"
    frame[16] = packet_sequence & 0xFF
    frame[17] = 1
    frame[18:20] = (0x8921).to_bytes(2, "little")
    frame[20:22] = DATA_SIZE.to_bytes(2, "little")
    for index in range(16):
        position, velocity, torque = values[index * 3 : index * 3 + 3]
        JOINT.pack_into(
            frame,
            UNIT_OFFSET + index * JOINT.size,
            0x79,
            index // 4,
            index % 4 + 2,
            0,
            position,
            velocity,
            torque,
            0,
            0,
            1,
            0,
        )
    checksum = sum(frame[FRAME_OFFSET : FRAME_OFFSET + DATA_SIZE]) & 0xFFFF
    frame[22:24] = checksum.to_bytes(2, "little")
    return bytes(frame)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--bind", default="10.21.33.103")
    parser.add_argument("--port", type=int, default=38192)
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--handoff-marker", default="")
    parser.add_argument("--released-marker", default="")
    args = parser.parse_args()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    fd = os.open(SHM_PATH, os.O_RDWR | os.O_CREAT | os.O_TRUNC, 0o600)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    mapping = None
    frames = 0
    shared_sequence = 0
    last_frame = time.monotonic()
    last_stale_log = 0.0
    deadline = last_frame + args.seconds
    handoff = False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        os.ftruncate(fd, SHM_SIZE)
        mapping = mmap.mmap(fd, SHM_SIZE, access=mmap.ACCESS_WRITE)
        mapping[:] = b"\x00" * SHM_SIZE
        sock.bind((args.bind, args.port))
        sock.settimeout(0.05)
        print(
            f"ROS_FEEDBACK_WRITER_READY bind={args.bind}:{args.port} "
            f"path={SHM_PATH}",
            flush=True,
        )
        while running and time.monotonic() < deadline:
            if args.handoff_marker and os.path.exists(args.handoff_marker):
                handoff = True
                print(
                    f"ROS_FEEDBACK_WRITER_HANDOFF frames={frames} "
                    f"path={SHM_PATH}",
                    flush=True,
                )
                break
            try:
                packet, _peer = sock.recvfrom(PACKET.size + 16)
            except socket.timeout:
                now = time.monotonic()
                if (
                    frames
                    and now - last_frame > 0.75
                    and now - last_stale_log >= 1.0
                ):
                    print(
                        f"ROS_FEEDBACK_WRITER_STALE age={now - last_frame:.3f}",
                        flush=True,
                    )
                    last_stale_log = now
                continue
            if len(packet) != PACKET.size:
                continue
            magic, packet_sequence, *values = PACKET.unpack(packet)
            if magic != MAGIC:
                continue
            frame = make_frame(packet_sequence, tuple(values))
            shared_sequence += 2
            struct.pack_into("<Q", mapping, 0, shared_sequence - 1)
            struct.pack_into(
                "<QII",
                mapping,
                8,
                time.monotonic_ns(),
                len(frame),
                0,
            )
            mapping[24 : 24 + len(frame)] = frame
            struct.pack_into("<Q", mapping, 0, shared_sequence)
            frames += 1
            last_frame = time.monotonic()
            if frames == 1 or frames % 10 == 0:
                print(
                    f"ROS_FEEDBACK_WRITER_ACTIVE frames={frames} "
                    f"sequence={shared_sequence} "
                    f"leg1_j1_position={values[0]:.6f} "
                    f"leg1_j1_torque={values[2]:.6f}",
                    flush=True,
                )
        print(
            f"ROS_FEEDBACK_WRITER_END frames={frames} handoff={int(handoff)}",
            flush=True,
        )
        return 0 if frames else 2
    finally:
        sock.close()
        if mapping is not None:
            mapping.close()
        os.close(fd)
        if handoff:
            if args.released_marker:
                with open(args.released_marker, "wb"):
                    pass
            print("ROS_FEEDBACK_WRITER_RELEASED preserve_shm=1", flush=True)
        else:
            try:
                os.unlink(SHM_PATH)
            except FileNotFoundError:
                pass
            print("ROS_FEEDBACK_WRITER_CLEAN", flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
