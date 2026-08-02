from __future__ import annotations

"""Read-only audit of the CD1 state that gates joint temperature feedback."""

import shlex
import sys
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults


def connect(host: str, settings: dict[str, object]) -> paramiko.SSHClient:
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        hostname=host,
        port=int(settings["port"]),
        username=str(settings["username"]),
        password=str(settings["ssh_password"]),
        timeout=10,
        auth_timeout=10,
        banner_timeout=10,
        allow_agent=False,
        look_for_keys=False,
    )
    return client


def run(client: paramiko.SSHClient, script: str, timeout: float = 25.0) -> str:
    _stdin, stdout, stderr = client.exec_command(
        "bash -lc " + shlex.quote(script),
        timeout=timeout,
    )
    output = stdout.read() + stderr.read()
    code = stdout.channel.recv_exit_status()
    return f"exit={code}\n" + output.decode("utf-8", errors="replace")


def main() -> int:
    settings = load_cd1_connection_defaults()
    identity = connect(str(settings["identity_host"]), settings)
    control = connect(str(settings["host"]), settings)
    try:
        identity_script = (
            "echo SERVICE_STATE; "
            "systemctl show motion_master.service robot_server.service "
            "-p Id -p ActiveState -p SubState -p MainPID -p ExecMainStartTimestamp "
            "-p FragmentPath -p DropInPaths -p Environment --no-pager; "
            "echo SERVICE_UNIT; systemctl cat motion_master.service --no-pager; "
            "echo PROCESSES; "
            "ps -eo pid,ppid,stat,lstart,comm,args | grep -E "
            "'[m]otion_master|[r]obot_server|[s]wing_leg_run|"
            "[c]d1_cycle_controller|[c]d1_joint_motion_test'; "
            "echo RUNTIME_MARKERS; "
            "ls -la /tmp/cd1_factory_* /dev/shm/cd1_joint_feedback_v1 "
            "/run/systemd/system/motion_master.service.d "
            "/etc/systemd/system/motion_master.service.d 2>&1 || true; "
            "echo ECAN_LINK; ip -s link show eth1; "
            "echo ECAN_NEIGHBOURS; ip neigh show dev eth1; "
            "echo RECENT_ERRORS; "
            "journalctl -b -u motion_master.service -u robot_server.service "
            "-n 800 --no-pager -o short-iso 2>&1 | "
            "grep -Ei 'error|fail|timeout|ecan|joint|power|exception|fatal' "
            "| tail -160 || true; "
            "echo RECENT_TAIL; "
            "journalctl -b -u motion_master.service -n 80 --no-pager "
            "-o short-iso 2>&1"
        )
        control_script = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "echo RELEVANT_TOPICS; "
            "ros2 topic list -t 2>&1 | "
            "grep -Ei 'motion|status|state|power|battery|joint|emergency|estop' "
            "| head -160; "
            "echo TOPIC_INFO_10HZ; "
            "ros2 topic info /JOINTS_DATA_10HZ -v 2>&1; "
            "echo TOPIC_INFO_FULL; ros2 topic info /JOINTS_DATA -v 2>&1; "
            "echo TOPIC_HZ_10HZ; "
            "timeout 6s ros2 topic hz /JOINTS_DATA_10HZ "
            "--window 20 2>&1 || true; "
            "echo TOPIC_HZ_FULL; "
            "timeout 6s ros2 topic hz /JOINTS_DATA "
            "--window 20 2>&1 || true; "
            "echo SERVICE_TYPES; "
            "ros2 service type /SDK_MODE 2>&1; "
            "ros2 service type /JOINTS/POWER 2>&1; "
            "echo MOTION_STATE; "
            "timeout 4s ros2 topic echo /MOTION_STATE --once 2>&1 || true; "
            "echo MOTION_STATUS; "
            "timeout 4s ros2 topic echo /MOTION_STATUS --once 2>&1 || true; "
            "echo MOTION_NODE_STATUS; "
            "timeout 4s ros2 topic echo /NODECTL_STATUS/motion_master "
            "--once 2>&1 || true; "
            "echo ROBOT_NODE_STATUS; "
            "timeout 4s ros2 topic echo /NODECTL_STATUS/robot_server "
            "--once 2>&1 || true; "
            "echo BATTERY_DATA; "
            "timeout 4s ros2 topic echo /BATTERY_DATA --once 2>&1 || true"
        )
        print("===== IDENTITY_READ_ONLY =====")
        print(run(identity, identity_script, timeout=35))
        print("===== CONTROL_READ_ONLY =====")
        print(run(control, control_script, timeout=30))
        return 0
    finally:
        identity.close()
        control.close()


if __name__ == "__main__":
    raise SystemExit(main())
