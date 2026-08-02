from __future__ import annotations

import argparse
import shlex
import sys
import threading
import time
from pathlib import Path
from typing import Callable

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from tools.live_cd1_cycle_acceptance_v090 import run_command, sudo_command
from tools.live_factory_isolated_joint_v090 import (
    FACTORY_DIR,
    connect,
    run_isolated,
    stage_and_build,
)


LOCAL_CAPTURE = ROOT / "payload" / "cd1_feedback_capture.txt"
REMOTE_CAPTURE = "/home/user/swing-leg-test/cd1_feedback_capture.txt"


def connect_feedback_host() -> paramiko.SSHClient:
    profile = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        hostname=str(profile["host"]),
        port=int(profile["port"]),
        username=str(profile["username"]),
        password=str(profile["ssh_password"]),
        timeout=8,
        auth_timeout=8,
        banner_timeout=8,
        allow_agent=False,
        look_for_keys=False,
    )
    return client


def deploy_capture(client: paramiko.SSHClient) -> None:
    compile(LOCAL_CAPTURE.read_text(encoding="utf-8"), str(LOCAL_CAPTURE), "exec")
    code, output = run_command(
        client,
        "umask 077 && mkdir -p /home/user/swing-leg-test",
        timeout=10,
    )
    if code != 0:
        raise RuntimeError(output or "feedback directory creation failed")
    sftp = client.open_sftp()
    try:
        sftp.put(str(LOCAL_CAPTURE), REMOTE_CAPTURE)
        sftp.chmod(REMOTE_CAPTURE, 0o700)
    finally:
        sftp.close()


def start_capture(
    client: paramiko.SSHClient,
    *,
    duration: float,
    torque_limit: float,
    wheel_torque_limit: float,
    temperature_limit: float,
) -> paramiko.Channel:
    command = (
        "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
        f"exec python3 -u {shlex.quote(REMOTE_CAPTURE)} "
        f"--duration {duration:.3f} "
        f"--torque-limit {torque_limit:.3f} "
        f"--wheel-torque-limit {wheel_torque_limit:.3f} "
        f"--temperature-limit {temperature_limit:.3f}"
    )
    transport = client.get_transport()
    if transport is None or not transport.is_active():
        raise RuntimeError("feedback SSH transport is inactive")
    channel = transport.open_session(timeout=10)
    channel.exec_command("bash -lc " + shlex.quote(command))
    return channel


def emergency_stop_factory() -> None:
    client, profile = connect(True)
    try:
        script = (
            "pids=$(pgrep -f "
            "'[s]wing-leg-factory-baseline/swing_leg_run' 2>/dev/null || true); "
            "for pid in $pids; do sudo -n kill -INT \"$pid\" 2>/dev/null || true; done; "
            "sleep 0.2; "
            "for pid in $pids; do sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; "
            "echo CAPTURE_SAFETY_STOP_SENT"
        )
        code, output = sudo_command(client, profile, script, timeout=12)
        print(f"CAPTURE_SAFETY_STOP_EXIT={code}\n{output}", flush=True)
    finally:
        client.close()


class CaptureReader(threading.Thread):
    def __init__(
        self,
        channel: paramiko.Channel,
        *,
        emergency_stop: Callable[[], None] = emergency_stop_factory,
    ) -> None:
        super().__init__(daemon=True)
        self.channel = channel
        self.emergency_stop = emergency_stop
        self.output = ""
        self.abort = threading.Event()
        self._buffer = ""
        self._stop_sent = False

    def _consume(self, chunk: bytes) -> None:
        self._buffer += chunk.decode("utf-8", errors="replace")
        while "\n" in self._buffer:
            line, self._buffer = self._buffer.split("\n", 1)
            self.output += line + "\n"
            print(line, flush=True)
            if line.startswith("CAPTURE_ABORT"):
                self.abort.set()
                if not self._stop_sent:
                    self._stop_sent = True
                    self.emergency_stop()

    def run(self) -> None:
        while True:
            if self.channel.recv_ready():
                self._consume(self.channel.recv(65536))
            if self.channel.recv_stderr_ready():
                self._consume(self.channel.recv_stderr(65536))
            if (
                self.channel.exit_status_ready()
                and not self.channel.recv_ready()
                and not self.channel.recv_stderr_ready()
            ):
                break
            time.sleep(0.01)
        if self._buffer:
            self.output += self._buffer
            print(self._buffer, flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run one gated vendor joint while recording all 16 joints on host 106"
    )
    parser.add_argument("--leg", type=int, choices=(1, 2, 3, 4), default=1)
    parser.add_argument("--joint", type=int, choices=(1, 2, 3, 4), default=1)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--amplitude", type=float, default=0.08)
    parser.add_argument("--frequency", type=float, default=0.10)
    parser.add_argument("--torque-limit", type=float, default=6.0)
    parser.add_argument("--wheel-torque-limit", type=float, default=3.0)
    parser.add_argument("--temperature-limit", type=float, default=65.0)
    args = parser.parse_args()
    if args.joint != 1:
        parser.error("this first gated acceptance wrapper currently permits J1 only")
    if not 2.0 <= args.seconds <= 20.0:
        parser.error("--seconds must be within 2..20")
    if not 0.02 <= args.amplitude <= 0.25:
        parser.error("--amplitude must be within 0.02..0.25 rad")
    if not 0.05 <= args.frequency <= 0.20:
        parser.error("--frequency must be within 0.05..0.20 Hz")

    factory_client, factory_profile = connect(True)
    feedback_client = connect_feedback_host()
    capture_channel: paramiko.Channel | None = None
    reader: CaptureReader | None = None
    motion_error: Exception | None = None
    try:
        print(
            f"FACTORY_HOST={factory_profile['selected_host']} FEEDBACK_HOST=10.21.33.106",
            flush=True,
        )
        stage_and_build(factory_client)
        deploy_capture(feedback_client)
        capture_duration = max(24.0, args.seconds + 16.0)
        capture_channel = start_capture(
            feedback_client,
            duration=capture_duration,
            torque_limit=args.torque_limit,
            wheel_torque_limit=args.wheel_torque_limit,
            temperature_limit=args.temperature_limit,
        )
        reader = CaptureReader(capture_channel)
        reader.start()
        time.sleep(2.0)
        if reader.abort.is_set():
            raise RuntimeError("feedback guard aborted during baseline")
        try:
            run_isolated(
                factory_client,
                factory_profile,
                leg=args.leg,
                joint=args.joint,
                seconds=args.seconds,
                wheel_speed=2.0,
                position_amplitude=args.amplitude,
                position_frequency=args.frequency,
                body_kp=400,
                body_kd=20,
                joint23_kp=800,
                joint23_kd=40,
                j1_one_sided=True,
                trace_feedback=True,
                exclusive_after_init=True,
            )
        except Exception as exc:
            motion_error = exc
            print(f"FACTORY_MOTION_ERROR {type(exc).__name__}: {exc}", flush=True)
        if reader.abort.is_set():
            raise RuntimeError("all-joint feedback safety guard aborted the run")
        reader.join(timeout=capture_duration + 8.0)
        if reader.is_alive():
            raise RuntimeError("feedback capture did not finish")
        capture_code = capture_channel.recv_exit_status()
        print(f"CAPTURE_REMOTE_EXIT={capture_code}", flush=True)
        if capture_code != 0:
            raise RuntimeError(f"feedback capture exit={capture_code}")
        if "CAPTURE_FRAMES=0" in reader.output or "CAPTURE_RESULT" not in reader.output:
            raise RuntimeError("no usable 16-joint feedback was captured")
        if motion_error is not None:
            raise motion_error
        print("GATED_FACTORY_TEST_COMPLETE", flush=True)
        return 0
    finally:
        if capture_channel is not None:
            capture_channel.close()
        feedback_client.close()
        factory_client.close()


if __name__ == "__main__":
    raise SystemExit(main())
