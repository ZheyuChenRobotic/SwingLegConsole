from __future__ import annotations

"""Read-only CD1 temperature tap for an already-running vendor process.

The helper is streamed to the robot and runs as root only so it can read
``/proc/<pid>/mem``.  It never attaches with ptrace, never opens ECAN, and has
no socket/send/control path.  Only checksum-valid full 0x8921 feedback frames
already present in ``swing_leg_run`` memory are emitted.
"""

import argparse
import errno
import math
import os
import struct
import sys
import time
from pathlib import Path


FRAME_SIZE = 452
MAGIC_OFFSET = 12
COMMAND_OFFSET = 18
PAYLOAD_SIZE_OFFSET = 20
CHECKSUM_OFFSET = 22
DATA_OFFSET = 24
JOINTS_OFFSET = 64
FEEDBACK_COMMAND = 0x8921
FEEDBACK_PAYLOAD_SIZE = 424
JOINT = struct.Struct("<BBBBfffhhHH")
MAX_REGION_BYTES = 64 * 1024 * 1024
MAX_TOTAL_SCAN_BYTES = 128 * 1024 * 1024
SCAN_CHUNK_BYTES = 1024 * 1024


def vendor_pids() -> list[int]:
    pids: list[int] = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            comm = (entry / "comm").read_text(encoding="ascii").strip()
            cmdline = (entry / "cmdline").read_bytes().replace(b"\x00", b" ")
        except (OSError, UnicodeError):
            continue
        if comm == "swing_leg_run" or b"/swing_leg_run" in cmdline:
            pids.append(int(entry.name))
    return sorted(set(pids), reverse=True)


def writable_regions(pid: int):
    maps_path = Path(f"/proc/{pid}/maps")
    for line in maps_path.read_text(encoding="ascii", errors="replace").splitlines():
        fields = line.split(maxsplit=5)
        if len(fields) < 2 or not fields[1].startswith("rw"):
            continue
        start_text, end_text = fields[0].split("-", 1)
        start, end = int(start_text, 16), int(end_text, 16)
        size = end - start
        if size <= 0 or size > MAX_REGION_BYTES:
            continue
        yield start, end


def valid_feedback(frame: bytes) -> bool:
    if len(frame) != FRAME_SIZE or frame[MAGIC_OFFSET : MAGIC_OFFSET + 4] != b"DRDR":
        return False
    if int.from_bytes(frame[COMMAND_OFFSET : COMMAND_OFFSET + 2], "little") != FEEDBACK_COMMAND:
        return False
    if int.from_bytes(frame[PAYLOAD_SIZE_OFFSET : PAYLOAD_SIZE_OFFSET + 2], "little") != FEEDBACK_PAYLOAD_SIZE:
        return False
    expected = int.from_bytes(frame[CHECKSUM_OFFSET : CHECKSUM_OFFSET + 2], "little")
    actual = sum(frame[DATA_OFFSET : DATA_OFFSET + FEEDBACK_PAYLOAD_SIZE]) & 0xFFFF
    if actual != expected:
        return False
    for index in range(16):
        offset = JOINTS_OFFSET + index * JOINT.size
        try:
            _head, _leg, _joint, _pad, position, velocity, torque, motor, driver, status, data_id = JOINT.unpack_from(frame, offset)
        except struct.error:
            return False
        if not all(math.isfinite(value) for value in (position, velocity, torque)):
            return False
        if not -4000 <= motor <= 20000 or not -4000 <= driver <= 20000:
            return False
        if not 0 <= status <= 0xFFFF or not 0 <= data_id <= 0xFFFF:
            return False
    return True


def scan_frame_addresses(pid: int) -> list[int]:
    mem_fd = os.open(f"/proc/{pid}/mem", os.O_RDONLY)
    addresses: list[int] = []
    scanned = 0
    overlap = FRAME_SIZE + MAGIC_OFFSET
    try:
        for start, end in writable_regions(pid):
            if scanned >= MAX_TOTAL_SCAN_BYTES:
                break
            cursor = start
            carry = b""
            while cursor < end and scanned < MAX_TOTAL_SCAN_BYTES:
                count = min(SCAN_CHUNK_BYTES, end - cursor)
                try:
                    block = os.pread(mem_fd, count, cursor)
                except OSError as exc:
                    if exc.errno in (errno.EIO, errno.EFAULT, errno.EPERM):
                        break
                    raise
                if not block:
                    break
                combined = carry + block
                combined_address = cursor - len(carry)
                search_from = 0
                while True:
                    magic_at = combined.find(b"DRDR", search_from)
                    if magic_at < 0:
                        break
                    frame_at = magic_at - MAGIC_OFFSET
                    if frame_at >= 0 and frame_at + FRAME_SIZE <= len(combined):
                        frame = combined[frame_at : frame_at + FRAME_SIZE]
                        if valid_feedback(frame):
                            address = combined_address + frame_at
                            if address not in addresses:
                                addresses.append(address)
                    search_from = magic_at + 4
                carry = combined[-overlap:]
                cursor += len(block)
                scanned += len(block)
    finally:
        os.close(mem_fd)
    return addresses


def read_frame(pid: int, address: int) -> bytes | None:
    try:
        fd = os.open(f"/proc/{pid}/mem", os.O_RDONLY)
        try:
            frame = os.pread(fd, FRAME_SIZE, address)
        finally:
            os.close(fd)
    except OSError:
        return None
    return frame if valid_feedback(frame) else None


def emit_frame(frame: bytes) -> None:
    fields: list[str] = []
    for index in range(16):
        leg, joint = index // 4 + 1, index % 4 + 1
        offset = JOINTS_OFFSET + index * JOINT.size
        _head, _raw_leg, _raw_joint, _pad, position, velocity, torque, motor, driver, status, data_id = JOINT.unpack_from(frame, offset)
        fields.append(
            f"L{leg}J{joint}={position:.7g},{velocity:.7g},{torque:.7g},"
            f"{motor * 0.01:.2f},{driver * 0.01:.2f},{status},{data_id}"
        )
    print(
        "CD1_TEMPERATURE_V1 source_ns="
        + str(time.monotonic_ns())
        + " "
        + " ".join(fields),
        flush=True,
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--interval", type=float, default=0.2)
    parser.add_argument("--startup-timeout", type=float, default=3.0)
    args = parser.parse_args()
    # Collector B must learn the exact remote owner before it may honour a
    # user stop or an automatic source handoff.  stderr stays separate from
    # the machine-readable temperature stream on stdout.
    print(f"PROCESS_TAP_HELPER_PID={os.getpid()}", file=sys.stderr, flush=True)
    if not 1.0 <= args.duration <= 86400.0:
        parser.error("--duration must be between 1 and 86400")
    if not 0.1 <= args.interval <= 5.0:
        parser.error("--interval must be between 0.1 and 5")
    if not 1.0 <= args.startup_timeout <= 30.0:
        parser.error("--startup-timeout must be between 1 and 30")

    started_at = time.monotonic()
    deadline = started_at + args.duration
    pid = 0
    addresses: list[int] = []
    address_index = 0
    last_scan = 0.0
    emitted = 0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if emitted == 0 and now - started_at >= args.startup_timeout:
            break
        if not addresses or now - last_scan >= 5.0:
            last_scan = now
            candidates = vendor_pids()
            if not candidates:
                print("PROCESS_TAP_WAITING reason=no_vendor_process", flush=True)
                time.sleep(min(args.interval, max(0.0, deadline - time.monotonic())))
                continue
            candidate_pid = candidates[0]
            if candidate_pid != pid or not addresses:
                pid = candidate_pid
                try:
                    addresses = scan_frame_addresses(pid)
                except OSError as exc:
                    addresses = []
                    print(
                        f"PROCESS_TAP_WAITING pid={pid} reason=scan_{exc.errno}",
                        flush=True,
                    )
                address_index = 0
                if addresses:
                    print(
                        f"PROCESS_TAP_READY pid={pid} candidates={len(addresses)}",
                        flush=True,
                    )
        frame = None
        if addresses:
            for offset in range(len(addresses)):
                index = (address_index + offset) % len(addresses)
                frame = read_frame(pid, addresses[index])
                if frame is not None:
                    address_index = index
                    break
            if frame is None:
                addresses = []
        if frame is not None:
            emit_frame(frame)
            emitted += 1
        time.sleep(min(args.interval, max(0.0, deadline - time.monotonic())))
    print(f"PROCESS_TAP_COMPLETE samples={emitted}", flush=True)
    return 0 if emitted else 2


if __name__ == "__main__":
    raise SystemExit(main())
