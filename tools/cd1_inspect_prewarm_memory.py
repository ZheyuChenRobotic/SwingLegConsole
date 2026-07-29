from __future__ import annotations

import json
import shlex
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.cd1_prewarm_motion_probe import (
    PID_FILE,
    REMOTE_BINARY,
    REMOTE_CONFIG,
    REMOTE_DIR,
    deploy,
)
from tools.remote_cd1_motion_probe import connect, run_command, sudo_script


INSPECT_CODE = r"""
import json
import struct
import sys

pid = int(sys.argv[1])
exe = sys.argv[2]
with open(f"/proc/{pid}/maps", encoding="ascii") as stream:
    rows = [line.split() for line in stream if exe in line]
base_row = next(row for row in rows if row[2] == "00000000")
base = int(base_row[0].split("-", 1)[0], 16)
with open(f"/proc/{pid}/mem", "rb", buffering=0) as memory:
    def read(address, size):
        memory.seek(address)
        return memory.read(size)

    vector_begin, vector_end, vector_capacity = struct.unpack(
        "<QQQ", read(base + 0x1C0B0, 24)
    )
    count = (vector_end - vector_begin) // 4
    ids = [] if count == 0 else list(
        struct.unpack(f"<{count}i", read(vector_begin, count * 4))
    )
    mask = struct.unpack("<Q", read(base + 0x1C0A8, 8))[0]
    units = read(base + 0x1B588, 32 * 24)
    unit_rows = []
    for index in range(32):
        raw = units[index * 24:(index + 1) * 24]
        meta = list(raw[:4])
        position, velocity, torque, kp, kd, control, reserved = struct.unpack(
            "<fffhhHH", raw[4:]
        )
        if any(meta) or position or velocity or torque or kp or kd or control or reserved:
            unit_rows.append({
                "index": index,
                "meta": meta,
                "position": position,
                "velocity": velocity,
                "torque": torque,
                "kp10": kp,
                "kd10": kd,
                "control": control,
                "reserved": reserved,
            })
print(json.dumps({
    "base": hex(base),
    "vector": [hex(vector_begin), hex(vector_end), hex(vector_capacity)],
    "ids": ids,
    "joint_mask": hex(mask),
    "units": unit_rows,
}, ensure_ascii=False))
"""


def config_for(mask: int) -> str:
    return (
        "kp=80.0\n"
        "kd=4.0\n"
        "kp1=0.0\n"
        "kd1=0.0\n"
        "swing_freq=0.1\n"
        "hipx_pos_list=0.173,0.183,0.173,0.163,0.173\n"
        f"enable_legs_mask=0x{mask:X}\n"
    )


def main() -> int:
    client, profile = connect()
    try:
        deploy(client)
        for mask in (1, 2, 4, 8):
            sftp = client.open_sftp()
            try:
                with sftp.file(REMOTE_CONFIG, "w") as stream:
                    stream.write(config_for(mask))
                sftp.chmod(REMOTE_CONFIG, 0o600)
            finally:
                sftp.close()

            root_script = (
                f"cd {shlex.quote(REMOTE_DIR)}; "
                f"printf '%s\\n' \"$$\" > {shlex.quote(PID_FILE)}; "
                "exec stdbuf -oL -eL ./swing_leg_run"
            )
            command = "exec sudo -S -p '' sh -c " + shlex.quote(root_script)
            channel = client.get_transport().open_session(timeout=15)
            try:
                channel.exec_command("sh -lc " + shlex.quote(command))
                channel.sendall((profile["sudo_password"] + "\n").encode())
                channel.shutdown_write()

                pid = ""
                deadline = time.monotonic() + 8
                while time.monotonic() < deadline:
                    code, output = run_command(
                        client,
                        f"p=$(cat {shlex.quote(PID_FILE)} 2>/dev/null || true); "
                        "test -n \"$p\" && case \"$(ps -o stat= -p $p 2>/dev/null)\" "
                        "in T*) echo $p;; esac",
                        timeout=3,
                    )
                    if code == 0 and output.strip().isdigit():
                        pid = output.strip()
                        break
                    time.sleep(0.03)
                if not pid:
                    raise RuntimeError(f"mask 0x{mask:X}: prewarm stop not reached")

                inspect_command = (
                    "sudo -n python3 -c "
                    + shlex.quote(INSPECT_CODE)
                    + " "
                    + shlex.quote(pid)
                    + " "
                    + shlex.quote(REMOTE_BINARY)
                )
                code, output = sudo_script(
                    client, profile, inspect_command, timeout=15
                )
                if code != 0:
                    raise RuntimeError(output)
                payload = json.loads(output.splitlines()[-1])
                print(f"MASK=0x{mask:X} PID={pid} DATA={json.dumps(payload, ensure_ascii=False)}")
            finally:
                sudo_script(
                    client,
                    profile,
                    "p=$(cat " + shlex.quote(PID_FILE) + " 2>/dev/null || true); "
                    "parent=''; test -z \"$p\" || parent=$(ps -o ppid= -p \"$p\" | tr -d ' '); "
                    "test -z \"$p\" || sudo -n kill -KILL \"$p\" 2>/dev/null || true; "
                    "test -z \"$parent\" || sudo -n kill -KILL \"$parent\" 2>/dev/null || true; "
                    "rm -f " + shlex.quote(PID_FILE),
                    timeout=10,
                )
                channel.close()
                time.sleep(0.2)

        code, output = run_command(
            client,
            "systemctl is-active motion_master.service robot_server.service; "
            "pgrep -af swing_leg_run || true",
            timeout=15,
        )
        print("POSTCHECK\n" + output)
        return code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
