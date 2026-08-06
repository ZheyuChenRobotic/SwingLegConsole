from __future__ import annotations

import ast
import argparse
import collections
import re
import struct
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    connect,
    run_command,
    sudo_command,
)


REMOTE_PREFIX = "/tmp/cd1_motion_master_send.trace"
SEND_RE = re.compile(
    r'sendto\([^,]+,\s*"((?:\\.|[^"])*)",\s*(\d+),.*\)\s*=\s*(\d+)'
)
UNIT = struct.Struct("<BBBBfffhhHH")


def decode_bytes(text: str) -> bytes:
    value = ast.literal_eval('b"' + text + '"')
    if not isinstance(value, bytes):
        raise ValueError("strace argument is not bytes")
    return value


def collect(client) -> list[bytes]:
    frames: list[bytes] = []
    command = (
        f"grep -h 'sendto(' {REMOTE_PREFIX} {REMOTE_PREFIX}.* "
        "2>/dev/null | grep ', 408,' | head -120"
    )
    code, text = run_command(client, command, timeout=40)
    if code not in (0, 1):
        raise RuntimeError(f"remote trace filtering failed exit={code}")
    for line in text.splitlines():
        match = SEND_RE.search(line)
        if not match:
            continue
        frame = decode_bytes(match.group(1))
        requested = int(match.group(2))
        written = int(match.group(3))
        if requested == written == len(frame):
            frames.append(frame)
    return frames


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--analyze-only", action="store_true")
    args = parser.parse_args()
    client, profile = connect(True)
    try:
        if not args.analyze_only:
            script = (
                f"sudo -n rm -f {REMOTE_PREFIX} {REMOTE_PREFIX}.*; "
                "pid=$(pgrep -x motion_master | head -1); "
                "test -n \"$pid\"; "
                "set +e; "
                "sudo -n timeout --signal=INT --kill-after=1s 2s "
                "strace -ff -tt -xx -s 4096 -e trace=sendto "
                f"-o {REMOTE_PREFIX} -p \"$pid\"; "
                "rc=$?; "
                f"sudo -n chmod a+r {REMOTE_PREFIX} {REMOTE_PREFIX}.* "
                "2>/dev/null || true; "
                "echo MOTION_MASTER_TRACE_RC=$rc; "
                "systemctl is-active motion_master.service robot_server.service"
            )
            code, output = sudo_command(client, profile, script, timeout=12)
            print(output, flush=True)
            if code != 0:
                return code

        frames = collect(client)
        print(f"MOTION_MASTER_SENDTO_FRAMES={len(frames)}", flush=True)
        sizes = collections.Counter(len(frame) for frame in frames)
        print(f"MOTION_MASTER_FRAME_SIZES={dict(sorted(sizes.items()))}", flush=True)
        commands: collections.Counter[str] = collections.Counter()
        joint_frames: list[bytes] = []
        for frame in frames:
            if (
                len(frame) >= 24
                and frame[12:14] == b"\x44\x52"
                and frame[14:16] == b"\x44\x52"
            ):
                commands[f"0x{int.from_bytes(frame[18:20], 'little'):04x}"] += 1
            if (
                len(frame) == 408
                and frame[18:20] == b"\x12\x89"
            ):
                joint_frames.append(frame)
        print(f"MOTION_MASTER_COMMANDS={dict(commands)}", flush=True)
        print(f"MOTION_MASTER_JOINT_FRAMES={len(joint_frames)}", flush=True)

        previous: tuple | None = None
        shown = 0
        for number, frame in enumerate(joint_frames):
            units = [
                UNIT.unpack_from(frame, 24 + index * UNIT.size)
                for index in range(16)
            ]
            controls = collections.Counter(int(unit[9]) for unit in units)
            gains = collections.Counter(
                (int(unit[7]), int(unit[8])) for unit in units
            )
            state = (
                tuple(sorted(controls.items())),
                tuple(sorted(gains.items())),
                round(float(units[0][4]), 5),
            )
            if state == previous:
                continue
            previous = state
            print(
                "MOTION_MASTER_JOINT_FRAME "
                f"n={number} seq={frame[16]} "
                f"controls={dict(controls)} gains={dict(gains)} "
                f"j1_pos={units[0][4]:.6f} "
                f"j1_vel={units[0][5]:.6f} "
                f"j1_torque={units[0][6]:.6f}",
                flush=True,
            )
            shown += 1
            if shown >= 20:
                break
        return 0
    finally:
        try:
            sudo_command(
                client,
                profile,
                f"sudo -n rm -f {REMOTE_PREFIX} {REMOTE_PREFIX}.*",
                timeout=8,
            )
        finally:
            client.close()


if __name__ == "__main__":
    raise SystemExit(main())
