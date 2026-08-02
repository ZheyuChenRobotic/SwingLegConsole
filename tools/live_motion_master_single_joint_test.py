from __future__ import annotations

import shlex
import sys
import time
from pathlib import Path

import paramiko


sys.stdout.reconfigure(encoding="utf-8", errors="replace")
sys.stderr.reconfigure(encoding="utf-8", errors="replace")

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.live_cd1_cycle_acceptance_v090 import (
    connect,
    run_command,
    sudo_command,
)
from tools.live_factory_exclusive_joint_test import (
    CaptureReader,
    connect_feedback_host,
    deploy_capture,
    start_capture,
)
from tools.live_factory_isolated_joint_v090 import stage_and_build


LOCAL_OVERRIDE = ROOT / "payload" / "motion_master_single_joint_override.conf"
REMOTE_OVERRIDE_UPLOAD = (
    "/home/user/swing-leg-factory-baseline/"
    "motion_master_single_joint_override.conf"
)
RUNTIME_DROPIN_DIR = "/run/systemd/system/motion_master.service.d"
RUNTIME_OVERRIDE = RUNTIME_DROPIN_DIR + "/90-cd1-single-joint.conf"
RUNTIME_BINARY_DIR = "/run/cd1-motion-master"
RUNTIME_BINARY = RUNTIME_BINARY_DIR + "/motion_master"


def emergency_restore_motion_master() -> None:
    client, profile = connect(True)
    try:
        script = (
            f"sudo -n rm -f {shlex.quote(RUNTIME_OVERRIDE)}; "
            f"sudo -n rm -f {shlex.quote(RUNTIME_BINARY)}; "
            f"sudo -n rmdir {shlex.quote(RUNTIME_BINARY_DIR)} "
            "2>/dev/null || true; "
            "sudo -n systemctl daemon-reload; "
            "sudo -n systemctl restart motion_master.service; "
            "i=0; while test $i -lt 90; do "
            "test -n \"$(pgrep -x motion_master 2>/dev/null)\" "
            "&& break; sleep 0.2; i=$((i+1)); done; "
            "test -n \"$(pgrep -x motion_master 2>/dev/null)\"; "
            "echo MOTION_MASTER_EMERGENCY_RESTORED; "
            "systemctl is-active motion_master.service robot_server.service"
        )
        code, output = sudo_command(client, profile, script, timeout=35)
        print(f"EMERGENCY_RESTORE_EXIT={code}\n{output}", flush=True)
    finally:
        client.close()


def install_override(
    client: paramiko.SSHClient,
    profile: dict[str, object],
) -> None:
    sftp = client.open_sftp()
    try:
        sftp.put(str(LOCAL_OVERRIDE), REMOTE_OVERRIDE_UPLOAD)
        sftp.chmod(REMOTE_OVERRIDE_UPLOAD, 0o600)
    finally:
        sftp.close()
    script = (
        f"sudo -n install -d -m 755 {shlex.quote(RUNTIME_BINARY_DIR)}; "
        "sudo -n install -m 755 "
        "/opt/robot/share/motion_master/bin/motion_master "
        f"{shlex.quote(RUNTIME_BINARY)}; "
        f"sudo -n setcap -r {shlex.quote(RUNTIME_BINARY)} "
        "2>/dev/null || true; "
        f"test -z \"$(getcap {shlex.quote(RUNTIME_BINARY)} 2>/dev/null)\"; "
        f"sudo -n install -d -m 755 {shlex.quote(RUNTIME_DROPIN_DIR)}; "
        f"sudo -n install -m 644 {shlex.quote(REMOTE_OVERRIDE_UPLOAD)} "
        f"{shlex.quote(RUNTIME_OVERRIDE)}; "
        "sudo -n systemctl daemon-reload; "
        "systemctl show motion_master.service -p DropInPaths -p ExecStart "
        "-p AmbientCapabilities -p CPUSchedulingPolicy "
        "-p CPUSchedulingPriority -p CPUAffinity"
    )
    code, output = sudo_command(client, profile, script, timeout=20)
    print(f"OVERRIDE_INSTALL_EXIT={code}\n{output}", flush=True)
    if code != 0 or RUNTIME_OVERRIDE not in output:
        raise RuntimeError("motion_master runtime override was not installed")


def start_filtered_motion_master(
    client: paramiko.SSHClient,
    profile: dict[str, object],
) -> str:
    started_epoch = int(time.time()) - 1
    script = (
        "sudo -n systemctl restart motion_master.service; "
        "i=0; while test $i -lt 90; do "
        "test -n \"$(pgrep -x motion_master 2>/dev/null)\" "
        "&& break; sleep 0.2; i=$((i+1)); done; "
        "motion_pid=$(pgrep -x motion_master | head -1); "
        "test -n \"$motion_pid\"; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "echo FILTERED_CHILD_READY pid=$motion_pid; "
        "if ! sudo -n grep -q 'libcd1_factory_joint_isolator.so' "
        "\"/proc/$motion_pid/maps\"; then "
        "echo FILTERED_LIBRARY_MISSING pid=$motion_pid; exit 31; fi; "
        "echo FILTERED_LIBRARY_LOADED pid=$motion_pid; "
        "sleep 28; "
        "echo FILTERED_SERVICE_STATE; "
        "systemctl is-active motion_master.service robot_server.service; "
        "echo FILTERED_SERVICE_ENVIRONMENT; "
        "systemctl show motion_master.service -p Environment; "
        "echo FILTERED_SERVICE_LOG; "
        f"sudo -n journalctl -u motion_master.service --since @{started_epoch} "
        "--no-pager -o cat | tail -240"
    )
    code, output = sudo_command(client, profile, script, timeout=60)
    print(f"FILTERED_MOTION_EXIT={code}\n{output}", flush=True)
    if code != 0:
        raise RuntimeError("filtered motion_master run failed")
    return output


def restore_normal_motion_master(
    client: paramiko.SSHClient,
    profile: dict[str, object],
) -> None:
    script = (
        f"sudo -n rm -f {shlex.quote(RUNTIME_OVERRIDE)}; "
        f"sudo -n rm -f {shlex.quote(RUNTIME_BINARY)}; "
        f"sudo -n rmdir {shlex.quote(RUNTIME_BINARY_DIR)} "
        "2>/dev/null || true; "
        "sudo -n systemctl daemon-reload; "
        "sudo -n systemctl restart motion_master.service; "
        "i=0; while test $i -lt 90; do "
        "test -n \"$(pgrep -x motion_master 2>/dev/null)\" "
        "&& break; sleep 0.2; i=$((i+1)); done; "
        "test -n \"$(pgrep -x motion_master 2>/dev/null)\"; "
        "echo NORMAL_SERVICE_STATE; "
        "systemctl is-active motion_master.service robot_server.service; "
        "echo NORMAL_SERVICE_DROPINS; "
        "systemctl show motion_master.service -p DropInPaths -p Environment"
    )
    code, output = sudo_command(client, profile, script, timeout=35)
    print(f"NORMAL_RESTORE_EXIT={code}\n{output}", flush=True)
    if (
        code != 0
        or output.count("active") < 2
        or RUNTIME_OVERRIDE in output
        or "LD_PRELOAD=" in output
    ):
        raise RuntimeError("normal motion_master service was not restored")


def main() -> int:
    identity_client, identity_profile = connect(True)
    feedback_client = connect_feedback_host()
    capture_channel: paramiko.Channel | None = None
    reader: CaptureReader | None = None
    override_installed = False
    restored = False
    try:
        print(
            f"SELF_HOSTED_CONTROL=10.21.33.103 "
            "FEEDBACK_HOST=10.21.33.106",
            flush=True,
        )
        stage_and_build(identity_client)
        deploy_capture(feedback_client)
        capture_duration = 60.0
        capture_channel = start_capture(
            feedback_client,
            duration=capture_duration,
            torque_limit=6.0,
            wheel_torque_limit=3.0,
            temperature_limit=75.0,
        )
        reader = CaptureReader(
            capture_channel,
            emergency_stop=emergency_restore_motion_master,
        )
        reader.start()
        time.sleep(2.0)
        if reader.abort.is_set():
            raise RuntimeError("feedback guard aborted during baseline")

        install_override(identity_client, identity_profile)
        override_installed = True
        filtered_log = start_filtered_motion_master(
            identity_client,
            identity_profile,
        )
        restore_normal_motion_master(identity_client, identity_profile)
        restored = True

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
        required_markers = (
            "ISOLATOR_ARMED",
            "ISOLATED_MOTION_BEGIN",
            "ISOLATED_MOTION_END",
        )
        missing = [
            marker for marker in required_markers
            if marker not in filtered_log
        ]
        if missing:
            raise RuntimeError(
                "filtered motion log missing " + ",".join(missing)
            )
        print("SELF_HOSTED_SINGLE_JOINT_TEST_COMPLETE", flush=True)
        return 0
    finally:
        if override_installed and not restored:
            try:
                restore_normal_motion_master(
                    identity_client,
                    identity_profile,
                )
            except Exception as error:
                print(
                    f"NORMAL_RESTORE_ERROR {type(error).__name__}: {error}",
                    flush=True,
                )
        if capture_channel is not None:
            capture_channel.close()
        feedback_client.close()
        identity_client.close()


if __name__ == "__main__":
    raise SystemExit(main())
