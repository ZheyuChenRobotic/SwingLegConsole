from __future__ import annotations

import ast
import argparse
import re
import struct
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    FACTORY_DIR,
    connect,
    restore_services,
    sudo_command,
)


SEND_RE = re.compile(
    r'sendto\([^,]+,\s*"((?:\\.|[^"])*)",\s*(\d+),.*\)\s*=\s*(\d+)'
)
UNIT = struct.Struct("<BBBBfffhhHH")


def decode_strace_bytes(value: str) -> bytes:
    decoded = ast.literal_eval('b"' + value + '"')
    if not isinstance(decoded, bytes):
        raise ValueError("strace value was not bytes")
    return decoded


def collect_frames(client) -> list[bytes]:
    sftp = client.open_sftp()
    try:
        names = [
            name
            for name in sftp.listdir(FACTORY_DIR)
            if name == "trace" or name.startswith("trace.")
        ]
        frames: list[bytes] = []
        for name in sorted(names):
            with sftp.open(FACTORY_DIR + "/" + name, "r") as stream:
                text = stream.read().decode("utf-8", errors="replace")
            for line in text.splitlines():
                match = SEND_RE.search(line)
                if not match:
                    continue
                frame = decode_strace_bytes(match.group(1))
                requested = int(match.group(2))
                written = int(match.group(3))
                if requested != written or len(frame) != requested:
                    continue
                if (
                    len(frame) >= 24 + UNIT.size * 16
                    and frame[12:14] == b"\x44\x52"
                    and frame[14:16] == b"\x44\x52"
                    and frame[18:20] == b"\x12\x89"
                ):
                    frames.append(frame)
        return frames
    finally:
        sftp.close()


def unpack_units(frame: bytes) -> list[tuple]:
    return [
        UNIT.unpack_from(frame, 24 + index * UNIT.size)
        for index in range(16)
    ]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--analyze-only", action="store_true")
    args = parser.parse_args()
    client, profile = connect(True)
    print(f"CAPTURE_CONNECTED host={profile['selected_host']}", flush=True)
    try:
        if not args.analyze_only:
            script = (
                f"cd -- {FACTORY_DIR}; "
                "sudo -n rm -f trace trace.*; "
                "set +e; "
                "sudo -n timeout --signal=INT --kill-after=3s 13s "
                "strace -ff -xx -s 4096 -e trace=sendto -o trace ./swing_leg_run; "
                "rc=$?; sudo -n chmod a+r trace trace.* 2>/dev/null || true; "
                "echo STRACE_RUN_EXIT=$rc; exit 0"
            )
            code, output = sudo_command(client, profile, script, timeout=20)
            print(f"CAPTURE_COMMAND_EXIT={code}\n{output}", flush=True)
            if code != 0:
                return code

        frames = collect_frames(client)
        print(f"JOINT_COMMAND_FRAMES={len(frames)}", flush=True)
        if not frames:
            return 2

        previous: tuple[float, int, int, int] | None = None
        changes = 0
        for frame_number, frame in enumerate(frames):
            units = unpack_units(frame)
            joint = units[0]
            state = (
                round(float(joint[4]), 6),
                int(joint[7]),
                int(joint[8]),
                int(joint[9]),
            )
            if state == previous:
                continue
            previous = state
            controls: dict[int, int] = {}
            for unit in units:
                controls[int(unit[9])] = controls.get(int(unit[9]), 0) + 1
            active = [
                f"{index // 4 + 1}:{index % 4 + 1}"
                for index, unit in enumerate(units)
                if int(unit[9]) == 4
            ]
            print(
                "FACTORY_FRAME "
                f"n={frame_number} seq={frame[16]} "
                f"leg1_joint1_pos={joint[4]:.6f} "
                f"vel={joint[5]:.6f} torque={joint[6]:.6f} "
                f"kp={joint[7]} kd={joint[8]} control={joint[9]} "
                f"controls={controls} active={','.join(active) or '-'}",
                flush=True,
            )
            changes += 1
            if changes >= 40:
                break

        full_gain = [
            (index, unpack_units(frame))
            for index, frame in enumerate(frames)
            if unpack_units(frame)[0][7] >= 80
        ]
        detail_samples: list[tuple[int, list[tuple]]] = []
        if full_gain:
            detail_samples.append(full_gain[0])
            last_position = tuple(round(float(unit[4]), 5) for unit in full_gain[0][1][:4])
            for item in full_gain[1:]:
                position = tuple(round(float(unit[4]), 5) for unit in item[1][:4])
                if position != last_position:
                    detail_samples.append(item)
                    last_position = position
                if len(detail_samples) >= 8:
                    break
            if detail_samples[-1][0] != full_gain[-1][0]:
                detail_samples.append(full_gain[-1])
        else:
            for index in (3, len(frames) // 2, len(frames) - 1):
                if 0 <= index < len(frames):
                    detail_samples.append((index, unpack_units(frames[index])))

        for frame_number, units in detail_samples:
            print(f"FACTORY_DETAIL frame={frame_number}", flush=True)
            for index, unit in enumerate(units[:4]):
                print(
                    f"  leg=1 joint={index + 1} marker={unit[0]} "
                    f"channel={unit[1]} motor={unit[2]} flags={unit[3]} "
                    f"position={unit[4]:.6f} velocity={unit[5]:.6f} "
                    f"torque={unit[6]:.6f} kp={unit[7]} kd={unit[8]} "
                    f"control={unit[9]} extra={unit[10]}",
                    flush=True,
                )
        return 0
    finally:
        try:
            restore_services(client, profile)
        finally:
            client.close()


if __name__ == "__main__":
    raise SystemExit(main())
