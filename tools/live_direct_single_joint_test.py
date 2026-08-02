from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    build,
    connect,
    move_leg1_joint1,
    restore_services,
    stop_direct_processes,
)
from tools.live_factory_exclusive_joint_test import (
    CaptureReader,
    connect_feedback_host,
    deploy_capture,
    start_capture,
)


def emergency_stop_direct() -> None:
    client, profile = connect(True)
    try:
        stop_direct_processes(client, profile)
        restore_services(client, profile)
        print("DIRECT_CAPTURE_SAFETY_STOP_SENT", flush=True)
    finally:
        client.close()


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Run the direct ECAN single-J1 controller while recording all "
            "16 joints from the companion host"
        )
    )
    parser.add_argument("--travel", type=float, default=0.08)
    parser.add_argument("--frequency", type=float, default=0.10)
    parser.add_argument("--kp", type=int, default=200)
    parser.add_argument("--kd", type=int, default=12)
    parser.add_argument("--torque-limit", type=float, default=6.0)
    parser.add_argument("--temperature-limit", type=float, default=75.0)
    args = parser.parse_args()
    if not 0.02 <= args.travel <= 0.12:
        parser.error("--travel must be within 0.02..0.12 rad")
    if not 0.05 <= args.frequency <= 0.20:
        parser.error("--frequency must be within 0.05..0.20 Hz")
    if not 80 <= args.kp <= 200:
        parser.error("--kp must be within 80..200")
    if not 4 <= args.kd <= 20:
        parser.error("--kd must be within 4..20")

    direct_client, direct_profile = connect(True)
    feedback_client = connect_feedback_host()
    capture_channel: paramiko.Channel | None = None
    reader: CaptureReader | None = None
    motion_output = ""
    try:
        print(
            f"DIRECT_HOST={direct_profile['selected_host']} "
            "FEEDBACK_HOST=10.21.33.106",
            flush=True,
        )
        build(direct_client)
        deploy_capture(feedback_client)
        capture_duration = 28.0
        capture_channel = start_capture(
            feedback_client,
            duration=capture_duration,
            torque_limit=args.torque_limit,
            wheel_torque_limit=3.0,
            temperature_limit=args.temperature_limit,
        )
        reader = CaptureReader(
            capture_channel,
            emergency_stop=emergency_stop_direct,
        )
        reader.start()
        time.sleep(2.0)
        if reader.abort.is_set():
            raise RuntimeError("feedback guard aborted during baseline")

        motion_output = move_leg1_joint1(
            direct_client,
            direct_profile,
            max_travel=args.travel,
            frequency=args.frequency,
            kp=args.kp,
            kd=args.kd,
            torque_limit=args.torque_limit,
        )
        if reader.abort.is_set():
            raise RuntimeError("all-joint feedback safety guard aborted the run")
        reader.join(timeout=capture_duration + 8.0)
        if reader.is_alive():
            raise RuntimeError("feedback capture did not finish")
        capture_code = capture_channel.recv_exit_status()
        print(f"CAPTURE_REMOTE_EXIT={capture_code}", flush=True)
        if capture_code != 0:
            raise RuntimeError(f"feedback capture exit={capture_code}")
        if (
            "CAPTURE_FRAMES=0" in reader.output
            or "CAPTURE_RESULT" not in reader.output
        ):
            raise RuntimeError("no usable 16-joint feedback was captured")
        if "AXIS_RESULT leg=1 joint=1" not in motion_output:
            raise RuntimeError("direct controller did not produce a J1 result")
        print("DIRECT_SINGLE_JOINT_TEST_COMPLETE", flush=True)
        return 0
    finally:
        if reader is not None and reader.abort.is_set():
            try:
                stop_direct_processes(direct_client, direct_profile)
                restore_services(direct_client, direct_profile)
            except Exception as error:
                print(
                    f"DIRECT_ABORT_CLEANUP_ERROR "
                    f"{type(error).__name__}: {error}",
                    flush=True,
                )
        if capture_channel is not None:
            capture_channel.close()
        feedback_client.close()
        direct_client.close()


if __name__ == "__main__":
    raise SystemExit(main())
