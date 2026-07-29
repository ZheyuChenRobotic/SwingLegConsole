from __future__ import annotations

import argparse
import shlex
import sys
import time
from pathlib import Path


if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import connect, run_command


ORIGINAL_REMOTE_DIR = "/opt/robot/bin"
SLOW_REMOTE_DIR = "/home/user/autosethome-slow"
MAX_RUNTIME_SECONDS = 180


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--slow",
        action="store_true",
        help="run the copied profile with CD1 velocity reduced to 0.55 rad/s",
    )
    args = parser.parse_args()
    remote_dir = SLOW_REMOTE_DIR if args.slow else ORIGINAL_REMOTE_DIR
    remote_program = remote_dir + "/AutoSetHome2"
    variant = "slow" if args.slow else "original"

    client, profile = connect(True)
    try:
        code, output = run_command(
            client,
            "test -x " + shlex.quote(remote_program) + " && "
            "test -r " + shlex.quote(remote_dir + "/pid_config.ini") + " && "
            "test \"$(systemctl is-active motion_master.service)\" = active && "
            "test \"$(systemctl is-active robot_server.service)\" = active && "
            "ip -brief link show eth1 | grep -q LOWER_UP && "
            "test -z \"$(pgrep -x AutoSetHome2 2>/dev/null)\" && "
            "test -z \"$(pgrep -x swing_leg_run 2>/dev/null)\" && "
            "echo PRECHECK_OK",
            timeout=20,
        )
        print(
            f"TARGET={profile['selected_host']} VARIANT={variant} "
            f"PROGRAM={remote_program}",
            flush=True,
        )
        print(output, flush=True)
        if code != 0 or "PRECHECK_OK" not in output:
            print(f"PRECHECK_FAILED exit={code}", flush=True)
            return 2

        remote_script = (
            "cd " + shlex.quote(remote_dir) + " && "
            f"exec timeout --signal=INT --kill-after=5s {MAX_RUNTIME_SECONDS}s "
            "stdbuf -oL -eL ./AutoSetHome2"
        )
        command = (
            "sudo -S -p '' sh -lc "
            + shlex.quote(remote_script)
        )
        channel = client.get_transport().open_session(timeout=20)  # type: ignore[union-attr]
        channel.exec_command(command)
        channel.sendall((str(profile["sudo_password"]) + "\n").encode("utf-8"))
        channel.shutdown_write()
        started = time.monotonic()
        next_heartbeat = started + 10.0
        while True:
            emitted = False
            if channel.recv_ready():
                print(
                    channel.recv(65536).decode("utf-8", errors="replace"),
                    end="",
                    flush=True,
                )
                emitted = True
            if channel.recv_stderr_ready():
                print(
                    channel.recv_stderr(65536).decode("utf-8", errors="replace"),
                    end="",
                    flush=True,
                )
                emitted = True
            if (
                channel.exit_status_ready()
                and not channel.recv_ready()
                and not channel.recv_stderr_ready()
            ):
                break
            now = time.monotonic()
            if now >= next_heartbeat:
                print(f"AUTOSETHOME_RUNNING elapsed={now - started:.1f}s", flush=True)
                next_heartbeat = now + 10.0
            if not emitted:
                time.sleep(0.05)
        exit_code = channel.recv_exit_status()
        channel.close()
        print(
            f"AUTOSETHOME_EXIT={exit_code} elapsed={time.monotonic() - started:.1f}s",
            flush=True,
        )

        post_code, post_output = run_command(
            client,
            "echo POST_SERVICES; "
            "systemctl is-active "
            "motion_master.service robot_server.service ecan_master.service 2>&1 || true; "
            "echo POST_PROCESSES; "
            "pgrep -a -f 'AutoSetHome2|swing_leg_run|cd1_.*controller' "
            "2>/dev/null || true",
            timeout=20,
        )
        print(post_output, flush=True)
        if post_code != 0:
            print(f"POSTCHECK_EXIT={post_code}", flush=True)
        return exit_code
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
