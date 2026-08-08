from __future__ import annotations

"""Validate the main window's temperature-only path without motion control."""

import argparse
import os
import shlex
import sys
import tempfile
import time
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import paramiko
from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QApplication, QMessageBox


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import (
    DEFAULT_CONNECTION_SETTINGS_PATH,
    load_cd1_connection_defaults,
)
import ui.main_window as main_window_module
from ui.main_window import MainWindow


def _exact_process_leaks(
    *,
    host: str,
    settings: dict[str, object],
    capture_pid: int | None,
    capture_interface: str | None,
    trigger_pid: int | None,
) -> list[str]:
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        host,
        port=int(settings["port"]),
        username=str(settings["username"]),
        password=str(settings["ssh_password"]),
        timeout=8,
        auth_timeout=8,
        banner_timeout=8,
        allow_agent=False,
        look_for_keys=False,
    )
    try:
        checks: list[str] = []
        if capture_pid is not None and capture_interface:
            if capture_interface == "proc":
                checks.append(
                    f"pid={capture_pid}; "
                    "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" "
                    "2>/dev/null || true); "
                    "case \"$cmd\" in "
                    "*'python3 -u - --duration 86400'*'--startup-timeout 3'*) "
                    "printf 'process:%s\\n' \"$cmd\";; esac"
                )
            else:
                checks.append(
                    f"pid={capture_pid}; iface={shlex.quote(capture_interface)}; "
                    "exe=$(readlink \"/proc/$pid/exe\" 2>/dev/null || true); "
                    "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" "
                    "2>/dev/null || true); "
                    "if test \"${exe##*/}\" = tcpdump; then "
                    "case \"$cmd\" in *\"-i $iface\"*\"-w -\"*) "
                    "printf 'capture:%s\\n' \"$cmd\";; esac; fi"
                )
        if trigger_pid is not None:
            checks.append(
                f"pid={trigger_pid}; "
                "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" "
                "2>/dev/null || true); "
                "case \"$cmd\" in "
                "*'ros2 topic echo --no-daemon /JOINTS_DATA_10HZ "
                "drdds/msg/JointsData --filter False'*) "
                "printf 'trigger:%s\\n' \"$cmd\";; esac"
            )
        if not checks:
            return []
        _stdin, stdout, _stderr = client.exec_command(
            "sh -c " + shlex.quote("; ".join(checks)),
            timeout=10,
        )
        return [
            line
            for line in stdout.read().decode(
                "utf-8",
                errors="replace",
            ).splitlines()
            if line.strip()
        ]
    finally:
        client.close()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument(
        "--connect-main",
        action="store_true",
        help="exercise the main window's read-only Connect flow first",
    )
    args = parser.parse_args()
    if not 10.0 <= args.seconds <= 300.0:
        parser.error("--seconds must be between 10 and 300")

    defaults = load_cd1_connection_defaults()
    print("UI_STAGE defaults_loaded", flush=True)
    app = QApplication.instance() or QApplication([])
    print("UI_STAGE qapplication_ready", flush=True)

    def report_message(kind: str, _parent, title: str, message: str, *args):
        compact = " ".join(str(message).split())
        print(
            f"UI_MESSAGE kind={kind} title={title!r} message={compact!r}",
            flush=True,
        )
        if kind == "question":
            return QMessageBox.Yes
        return QMessageBox.Ok

    # Modal dialogs are unsafe in the offscreen Qt plugin on Windows. The
    # production GUI remains unchanged; this acceptance harness records them.
    class OffscreenMessageBox:
        Yes = QMessageBox.Yes
        No = QMessageBox.No
        Ok = QMessageBox.Ok

        question = staticmethod(
            lambda *values: report_message("question", *values)
        )
        warning = staticmethod(
            lambda *values: report_message("warning", *values)
        )
        critical = staticmethod(
            lambda *values: report_message("critical", *values)
        )
        information = staticmethod(
            lambda *values: report_message("information", *values)
        )

    main_window_module.QMessageBox = OffscreenMessageBox
    snapshots = 0
    first_snapshot_at: float | None = None
    last_snapshot_at: float | None = None
    hottest = float("-inf")
    feedback_lost = False

    with tempfile.TemporaryDirectory(prefix="swing-leg-temperature-ui-") as directory:
        data_dir = Path(directory)
        print(f"UI_STAGE creating_window data_dir={data_dir}", flush=True)
        window = MainWindow(
            archive_path=ROOT / "resources" / "swing-leg-test-260603.zip",
            data_dir=data_dir,
            connection_settings_path=DEFAULT_CONNECTION_SETTINGS_PATH,
            settings=QSettings(
                str(data_dir / "window.ini"),
                QSettings.IniFormat,
            ),
        )
        print("UI_STAGE window_ready", flush=True)
        original_apply = window._apply_temperature_snapshot

        def record(snapshot) -> None:
            nonlocal snapshots, first_snapshot_at, last_snapshot_at, hottest
            now = time.monotonic()
            snapshots += 1
            first_snapshot_at = first_snapshot_at or now
            last_snapshot_at = now
            hottest = max(
                hottest,
                max(
                    max(
                        value.raw.motor_celsius,
                        value.raw.driver_celsius,
                    )
                    for value in snapshot.joints.values()
                ),
            )
            if snapshots <= 3 or snapshots % 25 == 0:
                print(
                    f"UI_STAGE snapshot count={snapshots} joints={len(snapshot.joints)}",
                    flush=True,
                )
            original_apply(snapshot)

        window._apply_temperature_snapshot = record
        if args.connect_main:
            # This non-interactive acceptance harness intentionally confirms
            # both read-only CD1 nodes up front. The real GUI still prompts
            # separately for identity and companion host keys.
            window._connect_robot(
                accept_host_key=True,
                accept_companion_host_key=True,
            )
            connect_deadline = time.monotonic() + 20.0
            while (
                (
                    not window.robot.connected
                    or window.busy_count > 0
                )
                and time.monotonic() < connect_deadline
            ):
                app.processEvents()
                time.sleep(0.01)
            if not window.robot.connected or window.busy_count > 0:
                print(
                    "UI_TEMPERATURE_STOP reason=main_connect_timeout",
                    flush=True,
                )
                return 3
            # Temperature monitoring is intentionally independent of the
            # motion-controller compatibility gate. A different robot model
            # may keep motion fail-closed while its read-only 16-joint
            # temperature stream remains fully usable.
            print(
                "UI_MAIN_CONNECTED "
                f"controller_verified={int(window.deployed)}",
                flush=True,
            )
            profile = window.compatibility_profile
            if profile is not None:
                print(
                    "UI_COMPATIBILITY "
                    f"class={profile.device_class} "
                    f"feedback={profile.feedback_state} "
                    f"motion_allowed={int(profile.motion_allowed)} "
                    f"route={profile.selected_motion_route} "
                    f"block_reason={' '.join(profile.block_reason.split())!r}",
                    flush=True,
                )
        else:
            window._begin_temperature_session_log(str(defaults["identity_host"]))
            print("UI_STAGE session_log_ready", flush=True)
            window._start_temperature_monitor()
            print("UI_STAGE temperature_worker_started", flush=True)
        started_at = time.monotonic()
        deadline = started_at + args.seconds
        try:
            last_progress = started_at
            while time.monotonic() < deadline:
                app.processEvents()
                if time.monotonic() - last_progress >= 1.0:
                    last_progress = time.monotonic()
                    print(
                        f"UI_STAGE loop samples={snapshots} status={window.temperature_status_label.text()!r}",
                        flush=True,
                    )
                status = window.temperature_status_label.text()
                if snapshots > 0 and status.startswith("等待设备温度反馈"):
                    feedback_lost = True
                    print(
                        "UI_TEMPERATURE_STOP reason=feedback_lost_or_sleep",
                        flush=True,
                    )
                    break
                time.sleep(0.01)

            worker = window._temperature_worker
            client = worker.client if worker is not None else None
            capture_pid = client._remote_pid if client is not None else None
            trigger_pid = (
                client._remote_trigger_pid if client is not None else None
            )
            capture_interface = (
                client._remote_interface if client is not None else None
            )
            active_host = (
                client.active_host
                if client is not None
                else str(defaults["host"])
            )
            live_label_text = window.temperature_labels[(1, 1)].text()
            window._stop_temperature_monitor(silent=True)
            history_path = window._temperature_session_log.path
            window._end_temperature_session_log("acceptance_complete")
            cleanup_deadline = time.monotonic() + 8.0
            while (
                window._temperature_worker is not None
                and time.monotonic() < cleanup_deadline
            ):
                app.processEvents()
                time.sleep(0.01)
            app.processEvents()
            worker_alive = window._temperature_worker is not None
            leaks = _exact_process_leaks(
                host=active_host,
                settings=defaults,
                capture_pid=capture_pid,
                capture_interface=capture_interface,
                trigger_pid=trigger_pid,
            )
            elapsed = time.monotonic() - started_at
            active_seconds = (
                0.0
                if first_snapshot_at is None or last_snapshot_at is None
                else last_snapshot_at - first_snapshot_at
            )
            active_rate = (
                0.0
                if active_seconds <= 0.0
                else max(0, snapshots - 1) / active_seconds
            )
            history_size = (
                history_path.stat().st_size
                if history_path is not None and history_path.exists()
                else 0
            )
            history_rows = 0
            if history_path is not None and history_path.exists():
                history_rows = sum(
                    1
                    for line in history_path.read_text(
                        encoding="utf-8",
                        errors="replace",
                    ).splitlines()
                    if line[:4].isdigit()
                )
            label_text = live_label_text
            label_valid = "°C" in label_text and "--" not in label_text
            print(
                f"UI_TEMPERATURE_SUMMARY elapsed={elapsed:.2f}s "
                f"samples={snapshots} active_rate={active_rate:.2f}Hz "
                f"hottest={hottest if snapshots else 0.0:.2f}C "
                f"feedback_lost={int(feedback_lost)} "
                f"robot_connected={int(window.robot.connected)} "
                f"controller_verified={int(window.deployed)} "
                f"worker_alive={int(worker_alive)} "
                f"remote_process_leak={int(bool(leaks))} "
                f"history_bytes={history_size} history_rows={history_rows} "
                f"label_valid={int(label_valid)} label={label_text!r}",
                flush=True,
            )
            for leak in leaks:
                print(leak, flush=True)
            return (
                0
                if snapshots >= 16
                and not feedback_lost
                and not worker_alive
                and not leaks
                and history_rows >= 32
                and label_valid
                else 3
            )
        finally:
            window.close()
            app.processEvents()


if __name__ == "__main__":
    raise SystemExit(main())
