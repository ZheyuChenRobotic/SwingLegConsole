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

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


RECV_RE = re.compile(
    r'recvfrom\([^,]+,\s*"((?:\\.|[^"])*)",\s*(\d+),.*\)\s*=\s*(\d+)'
)
UNIT = struct.Struct("<BBBBfffhhHH")
TRACE_DIRS = (
    "/home/user/swing-leg-packet-capture",
    "/home/user/swing-leg-factory-baseline",
)


def decode(value: str) -> bytes:
    result = ast.literal_eval('b"' + value + '"')
    if not isinstance(result, bytes):
        raise TypeError("trace bytes did not decode as bytes")
    return result


def candidate_score(frame: bytes, offset: int) -> tuple[int, int]:
    if offset + 16 * UNIT.size > len(frame):
        return 0, 0
    markers = 0
    finite = 0
    for index in range(16):
        unit = UNIT.unpack_from(frame, offset + index * UNIT.size)
        markers += int(unit[0] == 0x79)
        finite += int(all(math.isfinite(float(unit[item])) for item in (4, 5, 6)))
    return markers, finite


def main() -> int:
    client, profile = connect(True)
    frames: list[bytes] = []
    try:
        directories = " ".join(TRACE_DIRS)
        command = (
            "for directory in " + directories + "; do "
            "test -d \"$directory\" || continue; "
            "for file in \"$directory\"/trace* \"$directory\"/passive_recv_trace*; do "
            "test -f \"$file\" || continue; "
            "grep -m 4 'recvfrom(.*= 452$' \"$file\" 2>/dev/null || true; "
            "done; done | head -24"
        )
        code, output = run_command(client, command, timeout=45)
        if code != 0:
            print(output)
            return code
        for line in output.splitlines():
            match = RECV_RE.search(line)
            if not match:
                continue
            requested = int(match.group(2))
            received = int(match.group(3))
            frame = decode(match.group(1))
            if received == len(frame) and requested >= received:
                frames.append(frame)
    finally:
        client.close()

    print(f"FEEDBACK_TRACE host={profile['selected_host']} recv_frames={len(frames)}")
    if not frames:
        return 2
    lengths: dict[int, int] = {}
    for frame in frames:
        lengths[len(frame)] = lengths.get(len(frame), 0) + 1
    print(f"LENGTHS {lengths}")
    sample = next((frame for frame in frames if len(frame) == 452), frames[0])
    print(f"SAMPLE length={len(sample)} hex={sample[:96].hex(' ')}")
    print(
        "MAGIC "
        + " ".join(
            f"DRDR@{index}"
            for index in range(max(0, len(sample) - 3))
            if sample[index : index + 4] == b"DRDR"
        )
    )
    candidates = []
    for offset in range(0, max(0, len(sample) - 16 * UNIT.size + 1)):
        markers, finite = candidate_score(sample, offset)
        if markers >= 8 or (finite == 16 and offset in (24, 38, 64)):
            candidates.append((offset, markers, finite))
    print(f"CANDIDATES {candidates[:80]}")
    for offset, markers, finite in candidates[:8]:
        print(f"DECODE offset={offset} markers={markers} finite={finite}")
        for index in range(16):
            unit = UNIT.unpack_from(sample, offset + index * UNIT.size)
            print(
                f"  index={index} marker={unit[0]} channel={unit[1]} "
                f"motor={unit[2]} flags={unit[3]} pos={unit[4]:+.6f} "
                f"vel={unit[5]:+.6f} tor={unit[6]:+.6f} "
                f"kp={unit[7]} kd={unit[8]} control={unit[9]} extra={unit[10]}"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
