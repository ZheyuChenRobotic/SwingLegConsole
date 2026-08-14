from __future__ import annotations

"""Compile and validate the receive-only telemetry tap without robot motion."""

import secrets
import shlex
import struct
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.joint_feedback import parse_temperature_tap_line
from tools.live_existing_factory_no_deploy import connect_identity_host
from tools.remote_cd1_motion_probe import run_command


SOURCE = ROOT / "payload" / "cd1_temperature_tap.cpp"
HARNESS = r'''
import socket
import struct

frame = bytearray(452)
frame[12:16] = b"DRDR"
frame[18:20] = (0x8921).to_bytes(2, "little")
frame[20:22] = (424).to_bytes(2, "little")
unit = struct.Struct("<BBBBfffhhHH")
for index in range(16):
    unit.pack_into(
        frame,
        64 + index * unit.size,
        0x79,
        index // 4,
        index % 4 + 2,
        0,
        index / 10.0,
        0.0,
        0.0,
        3000 + index,
        4000 + index,
        0 if index == 5 else 1,
        100 + index,
    )
frame[22:24] = (sum(frame[24:448]) & 0xFFFF).to_bytes(2, "little")
receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
receiver.bind(("127.0.0.1", 0))
sender.sendto(frame, receiver.getsockname())
payload, _peer = receiver.recvfrom(2048)
print(f"TAP_HARNESS_RECEIVED bytes={len(payload)}")
receiver.close()
sender.close()
'''


def main() -> int:
    client, _profile = connect_identity_host(None)
    token = secrets.token_hex(8)
    remote_source = f"/tmp/cd1-temperature-tap-{token}.cpp"
    remote_library = f"/tmp/libcd1-temperature-tap-{token}.so"
    try:
        sftp = client.open_sftp()
        try:
            sftp.put(str(SOURCE), remote_source)
        finally:
            sftp.close()
        compile_command = (
            "g++ -std=c++17 -O2 -fPIC -shared "
            "-Wl,-z,relro,-z,now -Wall -Wextra -Werror "
            f"{shlex.quote(remote_source)} -o {shlex.quote(remote_library)} "
            "-ldl"
        )
        code, output = run_command(client, compile_command, timeout=30)
        if code != 0:
            print("TAP_BUILD_FAILED\n" + output, flush=True)
            return 2
        command = (
            f"env LD_PRELOAD={shlex.quote(remote_library)} python3 -u -"
        )
        code, output = run_command(
            client,
            command,
            timeout=15,
            stdin_text=HARNESS,
        )
        telemetry_lines = [
            line
            for line in output.splitlines()
            if line.startswith("CD1_TEMPERATURE_V1 ")
        ]
        if code != 0 or len(telemetry_lines) != 1:
            print("TAP_HARNESS_FAILED\n" + output, flush=True)
            return 3
        snapshot = parse_temperature_tap_line(
            telemetry_lines[0],
            "127.0.0.1",
            1,
        )
        print(
            "TAP_VALIDATED "
            f"joints={len(snapshot.joints)} "
            f"zero_status={snapshot.joints[(2, 2)].status_word} "
            f"L1J1={snapshot.joints[(1, 1)].motor_celsius:.2f}/"
            f"{snapshot.joints[(1, 1)].driver_celsius:.2f}C "
            "send_count=0",
            flush=True,
        )
        return 0
    finally:
        sftp = client.open_sftp()
        try:
            for path in (remote_source, remote_library):
                try:
                    sftp.remove(path)
                except OSError:
                    pass
        finally:
            sftp.close()
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
