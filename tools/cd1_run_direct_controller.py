from __future__ import annotations

import shlex
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.remote_cd1_motion_probe import connect, run_command, sudo_script


REMOTE_BINARY = "/home/user/swing-leg-direct-dev/cd1_direct_controller"


def main() -> int:
    trace_mode = "--trace-debug" in sys.argv[1:]
    gdb_mode = "--gdb-debug" in sys.argv[1:]
    arguments = [
        item for item in sys.argv[1:] if item not in {"--trace-debug", "--asan-debug", "--gdb-debug"}
    ] or ["--read-only"]
    client, profile = connect()
    try:
        code, output = run_command(
            client,
            "test -x " + shlex.quote(REMOTE_BINARY) + "; "
            "systemctl is-active motion_master.service robot_server.service; "
            "ip -brief link show eth1",
            timeout=20,
        )
        print("PRECHECK\n" + output)
        if code:
            raise RuntimeError("direct controller precheck failed")

        trace_prefix = (
            "strace -xx -s 4096 -e trace=sendto,recvfrom " if trace_mode else ""
        )
        if gdb_mode:
            trace_prefix = (
                "gdb -q -batch -ex 'set pagination off' -ex run "
                "-ex 'thread apply all bt full' --args "
            )
        asan_environment = "ASAN_OPTIONS=abort_on_error=1:detect_leaks=0 " if "--asan-debug" in sys.argv[1:] else ""
        command = (
            "sudo -n " + asan_environment + "timeout --signal=INT --kill-after=2s 12s "
            + trace_prefix
            + shlex.quote(REMOTE_BINARY)
            + " "
            + " ".join(shlex.quote(argument) for argument in arguments)
        )
        code, output = sudo_script(client, profile, command, timeout=20)
        print("CONTROLLER\n" + output)
        print(f"CONTROLLER_EXIT={code}")

        check_code, check_output = run_command(
            client,
            "systemctl is-active motion_master.service robot_server.service; "
            "pgrep -af cd1_direct_controller || true",
            timeout=15,
        )
        print("POSTCHECK\n" + check_output)
        return code or check_code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
