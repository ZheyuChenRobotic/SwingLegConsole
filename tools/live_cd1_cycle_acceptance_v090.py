from __future__ import annotations

import argparse
import os
import shlex
import sys
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults


REMOTE_DIR = "/home/user/swing-leg-cycle-v090"
REMOTE_BASE = REMOTE_DIR + "/cd1_direct_controller.cpp"
REMOTE_CYCLE = REMOTE_DIR + "/cd1_cycle_controller.cpp"
REMOTE_BINARY = REMOTE_DIR + "/cd1_cycle_controller"
FACTORY_DIR = "/home/user/swing-leg-factory-baseline"
FACTORY_BINARY = FACTORY_DIR + "/swing_leg_run"
FACTORY_CONFIG = FACTORY_DIR + "/swing_leg_run.ini"


def connect(use_identity_host: bool = False) -> tuple[paramiko.SSHClient, dict[str, object]]:
    profile = load_cd1_connection_defaults()
    override_name = "CD1_IDENTITY_HOST" if use_identity_host else "CD1_CONTROL_HOST"
    override_host = os.environ.get(override_name, "").strip()
    selected_host = override_host or (
        str(profile["identity_host"]) if use_identity_host else str(profile["host"])
    )
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        hostname=selected_host,
        port=int(profile["port"]),
        username=str(profile["username"]),
        password=str(profile["ssh_password"]),
        timeout=10,
        auth_timeout=10,
        banner_timeout=10,
        allow_agent=False,
        look_for_keys=False,
    )
    profile["selected_host"] = selected_host
    return client, profile


def run_command(
    client: paramiko.SSHClient,
    script: str,
    *,
    timeout: float = 30,
    stdin_text: str = "",
) -> tuple[int, str]:
    channel = client.get_transport().open_session(timeout=timeout)  # type: ignore[union-attr]
    channel.settimeout(timeout)
    channel.exec_command("sh -lc " + shlex.quote(script))
    if stdin_text:
        channel.sendall(stdin_text.encode("utf-8"))
    channel.shutdown_write()
    stdout = bytearray()
    stderr = bytearray()
    try:
        while True:
            if channel.recv_ready():
                stdout.extend(channel.recv(65536))
            if channel.recv_stderr_ready():
                stderr.extend(channel.recv_stderr(65536))
            if (
                channel.exit_status_ready()
                and not channel.recv_ready()
                and not channel.recv_stderr_ready()
            ):
                break
        code = channel.recv_exit_status()
    finally:
        channel.close()
    output = (stdout + stderr).decode("utf-8", errors="replace").strip()
    return code, output


def sudo_command(
    client: paramiko.SSHClient,
    profile: dict[str, object],
    script: str,
    *,
    timeout: float = 30,
) -> tuple[int, str]:
    return run_command(
        client,
        "sudo -S -p '' -v && " + script,
        timeout=timeout,
        stdin_text=str(profile["sudo_password"]) + "\n",
    )


def status(client: paramiko.SSHClient) -> None:
    script = (
        "echo IDENTITY; hostname; uname -m; "
        "test -r /etc/os-release && sed -n '1,8p' /etc/os-release; "
        "echo LINKS; ip -brief link show eth1 2>&1; "
        "echo SERVICES; systemctl is-active motion_master.service robot_server.service; "
        "echo PROCESSES; ps -eo pid,ppid,stat,comm,args | "
        "grep -E '[s]wing_leg_run|[c]d1_cycle_controller|[m]otion_master|[r]obot_server' || true; "
        "echo TOOLCHAIN; command -v g++; g++ --version | head -1"
    )
    code, output = run_command(client, script, timeout=20)
    print(f"STATUS_EXIT={code}\n{output}")
    if code != 0:
        raise RuntimeError("CD1 status check failed")


def build(client: paramiko.SSHClient) -> None:
    code, output = run_command(
        client, "umask 077 && mkdir -p -- " + shlex.quote(REMOTE_DIR), timeout=15
    )
    if code != 0:
        raise RuntimeError(output or "remote directory creation failed")
    sftp = client.open_sftp()
    try:
        sftp.put(str(ROOT / "payload" / "cd1_direct_controller.cpp"), REMOTE_BASE)
        sftp.put(str(ROOT / "payload" / "cd1_cycle_controller.cpp"), REMOTE_CYCLE)
        sftp.chmod(REMOTE_BASE, 0o600)
        sftp.chmod(REMOTE_CYCLE, 0o600)
    finally:
        sftp.close()
    script = (
        f"cd -- {shlex.quote(REMOTE_DIR)} && "
        "g++ -std=c++17 -O2 -Wall -Wextra -pedantic "
        "cd1_cycle_controller.cpp -o cd1_cycle_controller.upload -pthread && "
        "chmod 700 cd1_cycle_controller.upload && "
        "mv -f cd1_cycle_controller.upload cd1_cycle_controller && "
        "file cd1_cycle_controller && ./cd1_cycle_controller --help"
    )
    code, output = run_command(client, script, timeout=60)
    print(f"BUILD_EXIT={code}\n{output}")
    if code != 0 or "joint 4 is always treated as a wheel" not in output:
        raise RuntimeError("target compile failed")


def read_only(client: paramiko.SSHClient, profile: dict[str, object]) -> str:
    script = (
        "sudo -n timeout --signal=INT --kill-after=2s 8s "
        + shlex.quote(REMOTE_BINARY)
        + " --read-only"
    )
    code, output = sudo_command(client, profile, script, timeout=15)
    print(f"READ_ONLY_EXIT={code}\n{output}")
    if code != 0 or "FEEDBACK frames=" not in output:
        raise RuntimeError("direct ECAN feedback check failed")
    return output


def stop_direct_processes(
    client: paramiko.SSHClient, profile: dict[str, object]
) -> None:
    script = (
        "pids=$(pgrep -f '[c]d1_cycle_controller --cycle' 2>/dev/null || true); "
        "for pid in $pids; do sudo -n kill -INT \"$pid\" 2>/dev/null || true; done; "
        "sleep 0.3; "
        "pids=$(pgrep -f '[c]d1_cycle_controller --cycle' 2>/dev/null || true); "
        "for pid in $pids; do sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; "
        "echo DIRECT_PROCESSES_CLEAN"
    )
    code, output = sudo_command(client, profile, script, timeout=12)
    print(f"CLEAN_EXIT={code}\n{output}")


def restore_services(
    client: paramiko.SSHClient, profile: dict[str, object]
) -> None:
    script = (
        "sudo -n systemctl start motion_master.service robot_server.service; "
        "i=0; while test $i -lt 20; do "
        "m=$(systemctl is-active motion_master.service 2>/dev/null || true); "
        "r=$(systemctl is-active robot_server.service 2>/dev/null || true); "
        "test \"$m\" = active && test \"$r\" = active && break; "
        "sleep 0.5; i=$((i+1)); done; "
        "systemctl is-active motion_master.service robot_server.service"
    )
    code, output = sudo_command(client, profile, script, timeout=25)
    print(f"RESTORE_EXIT={code}\n{output}")
    if code != 0:
        raise RuntimeError("service restore failed")


def move_leg1_joint1(
    client: paramiko.SSHClient,
    profile: dict[str, object],
    *,
    max_travel: float = 0.080,
    frequency: float = 0.10,
    kp: int = 200,
    kd: int = 12,
    torque_limit: float = 6.0,
) -> str:
    ready_script = (
        "test \"$(systemctl is-active robot_server.service)\" = active; "
        "test \"$(systemctl is-active motion_master.service)\" = active; "
        "ip -brief link show eth1 | grep -q 'LOWER_UP'; "
        "echo SHARED_FEEDBACK_PATH_READY"
    )
    code, output = run_command(client, ready_script, timeout=15)
    print(f"FEEDBACK_PATH_EXIT={code}\n{output}")
    if code != 0:
        raise RuntimeError("motion_master feedback path is not ready")

    move_script = (
        "sudo -n timeout --signal=INT --kill-after=3s 32s "
        + shlex.quote(REMOTE_BINARY)
        + " --cycle --legs 1 --joints 1 --count 1 "
        f"--max-travel {max_travel:.3f} --frequency {frequency:.3f} "
        f"--kp {kp} --kd {kd} "
        f"--torque-limit {torque_limit:.3f} --stall-velocity 0.02 "
        "--tracking-error 0.010 --backoff 0.008 "
        "--wheel-speed 0.25 --wheel-kd 1 --wheel-torque-limit 2.0 "
        "--feedback-timeout 0.50"
    )
    try:
        code, output = sudo_command(client, profile, move_script, timeout=40)
        print(f"MOVE_EXIT={code}\n{output}")
        if code not in (0, 124, 130):
            raise RuntimeError(f"motion controller failed with exit={code}")
        return output
    finally:
        stop_direct_processes(client, profile)
        restore_services(client, profile)


def factory_baseline(
    client: paramiko.SSHClient, profile: dict[str, object]
) -> str:
    local_binary = ROOT.parent / "swing-leg-test-260603" / "swing_leg_run"
    local_config = ROOT / "payload" / "cd1_direct_test_config.txt"
    code, output = run_command(
        client, "umask 077 && mkdir -p -- " + shlex.quote(FACTORY_DIR), timeout=15
    )
    if code != 0:
        raise RuntimeError(output or "factory directory creation failed")
    sftp = client.open_sftp()
    try:
        sftp.put(str(local_binary), FACTORY_BINARY)
        sftp.put(str(local_config), FACTORY_CONFIG)
        sftp.chmod(FACTORY_BINARY, 0o700)
        sftp.chmod(FACTORY_CONFIG, 0o600)
    finally:
        sftp.close()
    code, output = run_command(
        client,
        f"cd -- {shlex.quote(FACTORY_DIR)} && "
        "sha256sum swing_leg_run && cat swing_leg_run.ini && "
        "ldd ./swing_leg_run 2>&1 && ! ldd ./swing_leg_run 2>&1 | grep -q 'not found'",
        timeout=20,
    )
    print(f"FACTORY_PRECHECK_EXIT={code}\n{output}")
    if code != 0 or "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d" not in output:
        raise RuntimeError("factory binary/config validation failed")

    run_script = (
        f"cd -- {shlex.quote(FACTORY_DIR)}; "
        "sudo -n timeout --signal=INT --kill-after=3s 18s "
        "stdbuf -oL -eL ./swing_leg_run"
    )
    try:
        code, output = sudo_command(client, profile, run_script, timeout=25)
        print(f"FACTORY_MOVE_EXIT={code}\n{output}")
        if code not in (0, 124, 130):
            raise RuntimeError(f"factory controller failed with exit={code}")
        return output
    finally:
        cleanup = (
            "pids=$(pgrep -f '[s]wing-leg-factory-baseline/swing_leg_run' "
            "2>/dev/null || true); "
            "for pid in $pids; do sudo -n kill -INT \"$pid\" 2>/dev/null || true; done; "
            "sleep 0.3; "
            "pids=$(pgrep -f '[s]wing-leg-factory-baseline/swing_leg_run' "
            "2>/dev/null || true); "
            "for pid in $pids; do sudo -n kill -TERM \"$pid\" 2>/dev/null || true; done; "
            "echo FACTORY_PROCESSES_CLEAN"
        )
        clean_code, clean_output = sudo_command(
            client, profile, cleanup, timeout=12
        )
        print(f"FACTORY_CLEAN_EXIT={clean_code}\n{clean_output}")
        restore_services(client, profile)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "stage",
        choices=("status", "build", "read-only", "move", "factory", "all"),
    )
    parser.add_argument(
        "--identity",
        action="store_true",
        help="connect to the CD1 identity host instead of the companion control host",
    )
    args = parser.parse_args()

    client, profile = connect(args.identity)
    print(
        "CONNECTED "
        f"host={profile['selected_host']} identity_host={profile['identity_host']} "
        f"topology={profile['topology']}"
    )
    try:
        if args.stage in {"status", "all"}:
            status(client)
        if args.stage in {"build", "all"}:
            build(client)
        if args.stage in {"read-only", "all"}:
            read_only(client, profile)
        if args.stage in {"move", "all"}:
            move_leg1_joint1(client, profile)
        if args.stage in {"factory", "all"}:
            factory_baseline(client, profile)
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
