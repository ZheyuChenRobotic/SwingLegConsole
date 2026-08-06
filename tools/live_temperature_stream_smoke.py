from __future__ import annotations

"""Exercise the main program's temperature stream without sending motion."""

import argparse
import shlex
import sys
import threading
import time
from pathlib import Path

import paramiko

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.temperature import TemperatureSnapshot, TemperatureStreamClient


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=15.0)
    args = parser.parse_args()
    if not 3.0 <= args.seconds <= 300.0:
        parser.error("--seconds must be between 3 and 300")

    settings = load_cd1_connection_defaults()
    snapshots: list[TemperatureSnapshot] = []
    errors: list[str] = []
    states: list[str] = []
    monitor = TemperatureStreamClient(
        identity_host=str(settings["host"]),
        port=int(settings["port"]),
        username=str(settings["username"]),
        auth_mode="password",
        password=str(settings["ssh_password"]),
        key_path="",
        known_hosts_path=ROOT / "test-data" / "temperature_known_hosts",
        sudo_password=str(settings["sudo_password"]),
        source_identity_host=str(settings["identity_host"]),
        fallback_hosts=(str(settings["identity_host"]),),
        sample_interval=0.2,
        stale_timeout=3.0,
    )

    def received(snapshot: TemperatureSnapshot) -> None:
        snapshots.append(snapshot)
        if len(snapshots) <= 3 or len(snapshots) % 25 == 0:
            hottest = max(
                max(value.motor_celsius, value.driver_celsius)
                for value in snapshot.joints.values()
            )
            print(
                f"STREAM_SAMPLE count={len(snapshots)} frames={snapshot.frames} "
                f"joints={len(snapshot.joints)} hottest={hottest:.2f}C",
                flush=True,
            )

    def state_changed(message: str) -> None:
        if not states or message != states[-1]:
            states.append(message)
            print(f"STREAM_STATE {message}", flush=True)

    def failed(exc: Exception) -> None:
        errors.append(str(exc))
        print(f"STREAM_RETRY {exc}", flush=True)

    thread = threading.Thread(
        target=monitor.run,
        args=(received, state_changed, failed),
        daemon=True,
    )
    started_at = time.monotonic()
    thread.start()
    # Probe after startup settles so ps reports steady-state rather than the
    # short SSH/deployment/import burst.
    probe_delay = max(1.0, min(args.seconds - 1.0, args.seconds * 0.75))
    time.sleep(probe_delay)
    probe = paramiko.SSHClient()
    probe.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    remote_pid: int | None = None
    remote_trigger_pid: int | None = None
    remote_interface: str | None = None
    remote_mode: str | None = None
    resource_host = monitor.active_host
    try:
        probe.connect(
            hostname=resource_host,
            port=int(settings["port"]),
            username=str(settings["username"]),
            password=str(settings["ssh_password"]),
            timeout=8,
            auth_timeout=8,
            banner_timeout=8,
            allow_agent=False,
            look_for_keys=False,
        )
        remote_pid = monitor._remote_pid
        remote_trigger_pid = monitor._remote_trigger_pid
        remote_interface = monitor._remote_interface
        remote_mode = monitor._remote_mode
        _stdin, stdout, _stderr = probe.exec_command(
            (
                "ps -o pid=,rss=,vsz=,pcpu=,pmem=,etime=,cmd= -p "
                + ",".join(
                    str(pid)
                    for pid in (remote_pid, remote_trigger_pid)
                    if pid is not None
                )
                + "; "
                if remote_pid is not None or remote_trigger_pid is not None
                else "true; "
            )
            + "free -m | sed -n '1,2p'",
            timeout=10,
        )
        resources = stdout.read().decode("utf-8", errors="replace").strip()
        print("STREAM_RESOURCES\n" + (resources or "process_not_ready"), flush=True)
    except Exception as exc:
        print(f"STREAM_RESOURCES unavailable={exc}", flush=True)
    finally:
        probe.close()
    time.sleep(max(0.0, args.seconds - probe_delay))
    monitor.stop()
    thread.join(timeout=5.0)
    elapsed = time.monotonic() - started_at

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    cleanup_verified = False
    leaked = ""
    try:
        client.connect(
            hostname=resource_host,
            port=int(settings["port"]),
            username=str(settings["username"]),
            password=str(settings["ssh_password"]),
            timeout=8,
            auth_timeout=8,
            banner_timeout=8,
            allow_agent=False,
            look_for_keys=False,
        )
        leak_checks: list[str] = []
        if remote_pid is not None and remote_interface is not None:
            root_check = (
                f"pid={remote_pid}; iface={shlex.quote(remote_interface)}; "
                "exe=$(readlink \"/proc/$pid/exe\" 2>/dev/null || true); "
                "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" 2>/dev/null || true); "
                "if test \"${exe##*/}\" = tcpdump; then "
                "case \"$cmd\" in *\"-i $iface\"*\"-w -\"*) "
                "echo \"$pid $cmd\";; esac; fi"
            )
            sudo_runner = (
                "sudo -S -p ''" if str(settings["sudo_password"]) else "sudo -n"
            )
            stdin, stdout, _stderr = client.exec_command(
                "bash -lc "
                + shlex.quote(
                    f"exec {sudo_runner} sh -c {shlex.quote(root_check)}"
                ),
                timeout=10,
            )
            if str(settings["sudo_password"]):
                stdin.write(str(settings["sudo_password"]) + "\n")
                stdin.flush()
            capture_leak = stdout.read().decode(
                "utf-8",
                errors="replace",
            ).strip()
            if capture_leak:
                leak_checks.append(capture_leak)
        if remote_trigger_pid is not None:
            _stdin, stdout, _stderr = client.exec_command(
                f"pid={remote_trigger_pid}; "
                "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" "
                "2>/dev/null || true); "
                "case \"$cmd\" in "
                "*'ros2 topic echo --no-daemon /JOINTS_DATA_10HZ "
                "drdds/msg/JointsData --filter False'*) "
                "echo \"$pid $cmd\";; esac",
                timeout=10,
            )
            trigger_leak = stdout.read().decode(
                "utf-8",
                errors="replace",
            ).strip()
            if trigger_leak:
                leak_checks.append(trigger_leak)
        leaked = "\n".join(leak_checks)
        cleanup_verified = True
    except Exception as exc:
        print(f"STREAM_CLEANUP_CHECK unavailable={exc}", flush=True)
    finally:
        client.close()

    print(
        f"STREAM_SUMMARY elapsed={elapsed:.2f}s samples={len(snapshots)} "
        f"errors={len(errors)} thread_alive={int(thread.is_alive())} "
        f"cleanup_verified={int(cleanup_verified)} "
        f"remote_process_leak={int(bool(leaked))}",
        flush=True,
    )
    print(
        f"STREAM_CAPTURE mode={remote_mode or '-'} "
        f"interface={remote_interface or '-'} pid={remote_pid or '-'} "
        f"trigger_pid={remote_trigger_pid or '-'}",
        flush=True,
    )
    if leaked:
        print(leaked, flush=True)
    return 0 if not thread.is_alive() and cleanup_verified and not leaked else 3


if __name__ == "__main__":
    raise SystemExit(main())
