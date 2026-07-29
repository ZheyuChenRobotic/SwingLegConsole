from __future__ import annotations

"""Validate the 16-channel temperature topic during a low-speed wheel session.

The wheel has no mechanical hard stop.  This tool therefore uses one wheel at a
very low, alternating speed only to establish an original-vendor active feedback
session.  It never treats the motion command finishing as a temperature result:
all 16 ``TEMP_RESULT`` records must be received from ``/JOINTS_DATA``.
"""

import argparse
import shlex
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import FACTORY_DIR, connect
from tools.live_factory_isolated_joint_v090 import (
    REMOTE_ISOLATOR,
    run_isolated,
    stage_and_build,
)


LOCAL_CAPTURE = ROOT / "payload" / "cd1_temperature_capture.py"
REMOTE_CAPTURE = FACTORY_DIR + "/cd1_temperature_capture.py"


def read_channel(channel) -> tuple[int, str]:
    stdout = bytearray()
    stderr = bytearray()
    while not channel.exit_status_ready() or channel.recv_ready() or channel.recv_stderr_ready():
        if channel.recv_ready():
            stdout.extend(channel.recv(65536))
        if channel.recv_stderr_ready():
            stderr.extend(channel.recv_stderr(65536))
        if not channel.exit_status_ready():
            time.sleep(0.05)
    return channel.recv_exit_status(), (stdout + stderr).decode("utf-8", errors="replace")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Read true 16-joint temperatures while one wheel is active at low speed."
    )
    parser.add_argument("--leg", choices=(1, 2, 3, 4), type=int, default=1)
    parser.add_argument("--seconds", type=float, default=12.0)
    parser.add_argument("--wheel-speed", type=float, default=0.05)
    args = parser.parse_args()
    if not 8.0 <= args.seconds <= 30.0:
        parser.error("--seconds must be between 8 and 30")
    if not 0.05 <= args.wheel_speed <= 0.20:
        parser.error("--wheel-speed must be between 0.05 and 0.20 for this temperature probe")

    # Include the vendor countdown and a short post-motion window in the capture.
    capture_seconds = int(args.seconds + 20.0)
    client, profile = connect(True)
    capture = None
    try:
        stage_and_build(client)
        sftp = client.open_sftp()
        try:
            sftp.put(str(LOCAL_CAPTURE), REMOTE_CAPTURE)
            sftp.chmod(REMOTE_CAPTURE, 0o700)
        finally:
            sftp.close()

        capture = client.get_transport().open_session(timeout=10)
        capture.settimeout(capture_seconds + 20)
        capture_command = "bash -lc " + shlex.quote(
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            f"exec python3 -u {shlex.quote(REMOTE_CAPTURE)} --duration {capture_seconds}"
        )
        capture.exec_command(capture_command)
        time.sleep(0.75)

        print(
            "TEMP_ACTIVE_WHEEL_BEGIN "
            f"leg={args.leg} seconds={args.seconds:.1f} wheel_speed={args.wheel_speed:.3f}",
            flush=True,
        )
        run_isolated(
            client,
            profile,
            leg=args.leg,
            joint=4,
            seconds=args.seconds,
            wheel_speed=args.wheel_speed,
            position_amplitude=0.03,
            position_frequency=0.10,
            body_kp=0,
            body_kd=0,
            joint23_kp=0,
            joint23_kd=0,
            wheel_alternate=True,
        )
        capture_code, capture_output = read_channel(capture)
        print(f"TEMP_ACTIVE_CAPTURE_EXIT={capture_code}", flush=True)
        print(capture_output, end="", flush=True)
        temperature_records = capture_output.count("TEMP_RESULT leg=")
        if capture_code == 0 and temperature_records == 16:
            print("TEMP_ACTIVE_WHEEL_VALIDATED=1", flush=True)
            return 0
        print(
            "TEMP_ACTIVE_WHEEL_VALIDATED=0 "
            f"temperature_records={temperature_records}",
            flush=True,
        )
        return 3
    finally:
        if capture is not None and not capture.exit_status_ready():
            capture.close()
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
