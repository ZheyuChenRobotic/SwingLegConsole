from __future__ import annotations

import ast
import math
import re
import struct
import sys
from pathlib import Path


if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    FACTORY_DIR,
    connect,
    run_command,
)


RECV_RE = re.compile(
    r'recvfrom\([^,]+,\s*"((?:\\.|[^"])*)",\s*(\d+),.*\)\s*=\s*(\d+)'
)
UNIT = struct.Struct("<BBBBfffhhHH")
UNIT_OFFSET = 64


def decode(value: str) -> bytes:
    result = ast.literal_eval('b"' + value + '"')
    if not isinstance(result, bytes):
        raise TypeError("trace value is not bytes")
    return result


def velocity_reversals(values: list[float], threshold: float = 0.03) -> int:
    previous = 0
    reversals = 0
    for value in values:
        direction = 1 if value > threshold else (-1 if value < -threshold else 0)
        if direction == 0:
            continue
        if previous and direction != previous:
            reversals += 1
        previous = direction
    return reversals


def main() -> int:
    client, profile = connect(True)
    frames: list[bytes] = []
    aggregate_samples: list[list[tuple[object, ...]]] = []
    try:
        command = (
            f"cd -- {FACTORY_DIR}; "
            "echo FILES=$(find . -maxdepth 1 -type f "
            "\\( -name 'live_recv_trace' -o -name 'live_recv_trace.*' \\) "
            "| wc -l); "
            "grep -h 'recvfrom(' live_recv_trace live_recv_trace.* "
            "2>/dev/null | tail -500"
        )
        code, output = run_command(client, command, timeout=60)
        if code != 0:
            print(output)
            return code
        lines = output.splitlines()
        if lines and lines[0].startswith("FILES="):
            print(
                f"LIVE_TRACE_FILES host={profile['selected_host']} "
                f"{lines.pop(0)}"
            )
        for line in lines:
            match = RECV_RE.search(line)
            if not match:
                continue
            requested = int(match.group(2))
            received = int(match.group(3))
            captured = decode(match.group(1))
            if (
                received == 452
                and requested >= received
                and len(captured) == received
                and captured[12:16] == b"DRDR"
                and captured[18:20] == b"\x21\x89"
            ):
                frames.append(captured)
                continue

            # The vendor process can receive a large aggregate buffer rather
            # than one 452-byte Ethernet frame.  In that layout the first CD1
            # joint block begins at byte 22 and contains 16 packed 24-byte
            # JointUnit records.  Search rather than hard-code the offset so
            # the analyzer also tolerates a short prefix variation.
            required = UNIT.size * 16
            for offset in range(0, len(captured) - required + 1):
                if all(captured[offset + index * UNIT.size] == 0x79 for index in range(16)):
                    units = [
                        UNIT.unpack_from(captured, offset + index * UNIT.size)
                        for index in range(16)
                    ]
                    if all(
                        math.isfinite(float(unit[4]))
                        and math.isfinite(float(unit[5]))
                        and math.isfinite(float(unit[6]))
                        for unit in units
                    ):
                        aggregate_samples.append(units)
                    break
    finally:
        client.close()

    print(
        f"LIVE_FEEDBACK_FRAMES total={len(frames)} "
        f"aggregate_samples={len(aggregate_samples)}"
    )
    if not frames and not aggregate_samples:
        return 2

    decoded: list[list[tuple[object, ...]]] = [
        [
            UNIT.unpack_from(frame, UNIT_OFFSET + index * UNIT.size)
            for index in range(16)
        ]
        for frame in frames
    ]
    decoded.extend(aggregate_samples)
    for index in range(16):
        units = [frame[index] for frame in decoded]
        positions = [
            float(unit[4])
            for unit in units
            if unit[0] == 0x79 and math.isfinite(float(unit[4]))
        ]
        velocities = [
            float(unit[5])
            for unit in units
            if unit[0] == 0x79 and math.isfinite(float(unit[5]))
        ]
        torques = [
            float(unit[6])
            for unit in units
            if unit[0] == 0x79 and math.isfinite(float(unit[6]))
        ]
        if not positions:
            continue
        print(
            f"LIVE_RESULT leg={index // 4 + 1} joint={index % 4 + 1} "
            f"samples={len(positions)} first={positions[0]:+.6f} "
            f"last={positions[-1]:+.6f} min={min(positions):+.6f} "
            f"max={max(positions):+.6f} span={max(positions)-min(positions):.6f} "
            f"velocity_abs_max={max(map(abs, velocities)):.6f} "
            f"velocity_reversals={velocity_reversals(velocities)} "
            f"torque_abs_max={max(map(abs, torques)):.6f}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
