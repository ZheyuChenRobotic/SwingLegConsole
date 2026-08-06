from __future__ import annotations

"""Read-only diagnostic for CD1's ROS joint-feedback source on the 106 host."""

import shlex
import sys
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults


def main() -> int:
    settings = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(
            hostname=str(settings["host"]),
            port=int(settings["port"]),
            username=str(settings["username"]),
            password=str(settings["ssh_password"]),
            timeout=10,
            auth_timeout=10,
            banner_timeout=10,
            allow_agent=False,
            look_for_keys=False,
        )
        probe = (
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "echo CONTROL_HOST=$(hostname); "
            "echo ROS_NODES; ros2 node list 2>&1 | head -40; "
            "echo ROS_TOPICS; ros2 topic list 2>&1 | grep -E "
            "'JOINTS_DATA|joint' | head -40; "
            "echo TEMPERATURE_ENDPOINTS; "
            "ros2 topic list 2>&1 | grep -Ei 'temp|thermal' | head -40; "
            "ros2 service list 2>&1 | grep -Ei 'temp|thermal|joint' | head -80; "
            "echo JOINTS_DATA_INFO; ros2 topic info /JOINTS_DATA -v 2>&1 | head -60; "
            "echo RELEVANT_PROCESSES; "
            "ps -eo pid,ppid,stat,comm,args | grep -E "
            "'[r]obot_server|[m]otion_master|[r]os2|[d]rdds|[j]oint' | head -80; "
            "echo RELEVANT_SERVICES; "
            "systemctl --no-pager --type=service --all 2>&1 | grep -E "
            "'robot|motion|dds|joint' | head -80; "
            "echo JOINTS_DATA_10HZ_ONCE; "
            "timeout 8s ros2 topic echo /JOINTS_DATA_10HZ --once 2>&1 | head -80; "
            "echo PROBE_FINISHED"
        )
        command = "bash -lc " + shlex.quote(probe)
        _stdin, stdout, stderr = client.exec_command(command, timeout=25)
        output = (stdout.read() + stderr.read()).decode("utf-8", errors="replace")
        code = stdout.channel.recv_exit_status()
        print(f"FEEDBACK_PATH_EXIT={code}", flush=True)
        print(output, end="", flush=True)
        has_topic = "/JOINTS_DATA" in output
        has_message = "joints_data" in output or "motion_temp" in output
        print(
            f"FEEDBACK_PATH_SUMMARY topic={int(has_topic)} message={int(has_message)}",
            flush=True,
        )
        identity = paramiko.SSHClient()
        identity.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            identity.connect(
                hostname=str(settings["identity_host"]),
                port=int(settings["port"]),
                username=str(settings["username"]),
                password=str(settings["ssh_password"]),
                timeout=10,
                auth_timeout=10,
                banner_timeout=10,
                allow_agent=False,
                look_for_keys=False,
            )
            identity_probe = (
                "echo IDENTITY_HOST=$(hostname); echo IDENTITY_UPTIME=$(cut -d. -f1 /proc/uptime); "
                "echo JOINT_POWER; "
                "for f in /sys/class/power/jt_key_mcu/status "
                "/sys/class/power/jt_key_mcu/online; do "
                "test -r $f && echo $f=$(cat $f); done; "
                "echo ECAN_LINK; ip -brief link show eth1 2>&1; "
                "echo ECAN_COUNTERS; ip -s link show eth1 2>&1 | head -12; "
                "echo ECAN_PROCESSES; "
                "ps -eo pid,ppid,stat,comm,args | grep -E "
                "'[e]can|[m]otion_master|[r]obot_server|[s]wing_leg_run' | head -80; "
                "echo TEMPERATURE_FILES; "
                "find /run /dev/shm /sys/class/thermal -maxdepth 3 "
                "-type f \\( -iname '*temp*' -o -iname '*thermal*' \\) "
                "2>/dev/null | head -80; "
                "echo MOTION_MASTER_RECENT; "
                "journalctl -u motion_master.service -n 40 --no-pager 2>&1 | tail -40; "
                "echo IDENTITY_PROBE_FINISHED"
            )
            command = "bash -lc " + shlex.quote(identity_probe)
            _stdin, stdout, stderr = identity.exec_command(command, timeout=20)
            identity_output = (stdout.read() + stderr.read()).decode(
                "utf-8", errors="replace"
            )
            identity_code = stdout.channel.recv_exit_status()
            print(f"IDENTITY_PATH_EXIT={identity_code}", flush=True)
            print(identity_output, end="", flush=True)
        finally:
            identity.close()
        return 0 if code == 0 and has_topic and has_message else 2
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
