from __future__ import annotations

"""Bounded Runtime7 parameter acceptance using only the normal /tmp copy.

This tool deliberately skips package/tap synchronization.  It first proves
that the persistent Runtime7 binary and INI already match the local verified
package, then starts one selected J4, captures the actual temporary INI,
collects live 16-joint feedback, and sends one planned Ctrl+C after the exact
vendor motion-start marker.  It never edits /home/user/7.
"""

import argparse
import hashlib
import json
import math
import shlex
import sys
import threading
import time
from pathlib import Path
from typing import Any

import paramiko

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.joint_feedback import parse_temperature_tap_line
from controller.robot import RobotConnection
from controller.runtime_package import (
    PARAMETER_LIMITS,
    REMOTE_RUNTIME_DIR,
    inspect_runtime_package,
)


PACKAGE_DIR = ROOT.parent / "7"
KNOWN_HOSTS = ROOT / "test-data" / "cd1_20260804_live_known_hosts"
HOST = "10.21.33.103"
PORT = 22
USERNAME = "user"
PASSWORD = "'"


class AcceptanceFailure(RuntimeError):
    def __init__(self, message: str, details: dict[str, Any] | None = None) -> None:
        super().__init__(message)
        self.details = dict(details or {})


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _monitor_client() -> paramiko.SSHClient:
    client = paramiko.SSHClient()
    client.load_host_keys(str(KNOWN_HOSTS))
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    client.connect(
        HOST,
        port=PORT,
        username=USERNAME,
        password=PASSWORD,
        look_for_keys=False,
        allow_agent=False,
        timeout=5,
        banner_timeout=5,
        auth_timeout=5,
    )
    return client


def _read_command(
    client: paramiko.SSHClient,
    command: str,
    *,
    sudo: bool = False,
) -> str:
    remote_command = command
    if sudo:
        remote_command = (
            "sudo -S -p '' sh -c " + shlex.quote(command)
        )
    stdin, stdout, stderr = client.exec_command(remote_command, timeout=12)
    if sudo:
        stdin.write(PASSWORD + "\n")
        stdin.flush()
    code = stdout.channel.recv_exit_status()
    output = stdout.read().decode("utf-8", "replace")
    error = stderr.read().decode("utf-8", "replace")
    if code != 0:
        raise RuntimeError(
            f"read-only remote command failed exit={code}: {error or output}"
        )
    return output


def _runtime_snapshot(client: paramiko.SSHClient) -> dict[str, dict[str, Any]]:
    output = _read_command(
        client,
        "sha256sum /home/user/7/swing_leg_run "
        "/home/user/7/swing_leg_run.ini && "
        "stat -c '%n|%s|%Y|%a' /home/user/7/swing_leg_run "
        "/home/user/7/swing_leg_run.ini",
    )
    result: dict[str, dict[str, Any]] = {}
    for line in output.splitlines():
        if "  /home/user/7/" in line:
            digest, path = line.split(None, 1)
            result.setdefault(path.strip(), {})["sha256"] = digest.lower()
        elif line.startswith("/home/user/7/") and "|" in line:
            path, size, mtime, mode = line.split("|", 3)
            result.setdefault(path, {}).update(
                size=int(size),
                mtime=int(mtime),
                mode=mode,
            )
    return result


def _exact_motion_processes(client: paramiko.SSHClient) -> list[str]:
    output = _read_command(
        client,
        r'''for proc in /proc/[0-9]*; do
          test -r "$proc/comm" || continue
          test "$(cat "$proc/comm" 2>/dev/null || true)" = swing_leg_run || continue
          pid=${proc##*/}
          printf '%s|%s|' "$pid" "$(readlink "$proc/cwd" 2>/dev/null || true)"
          tr '\000' ' ' <"$proc/cmdline" 2>/dev/null || true
          printf '\n'
        done''',
    )
    return [line for line in output.splitlines() if line.strip()]


def _temporary_directories(client: paramiko.SSHClient) -> list[str]:
    output = _read_command(
        client,
        "find /tmp -maxdepth 1 -type d -name 'cd1-runtime7.*' "
        "-printf '%p\\n' 2>/dev/null | sort",
    )
    return [line for line in output.splitlines() if line.strip()]


def _capture_temporary_ini(
    result: dict[str, str],
    done: threading.Event,
) -> None:
    client: paramiko.SSHClient | None = None
    try:
        client = _monitor_client()
        deadline = time.monotonic() + 18.0
        command = r'''pids=$(pgrep -x swing_leg_run 2>/dev/null || true)
        count=$(printf '%s\n' "$pids" | grep -c '[0-9]' || true)
        test "$count" -le 1 || { printf 'MULTIPLE=%s\n' "$pids"; exit 0; }
        test "$count" = 1 || exit 0
        pid=$pids
        directory=$(readlink "/proc/$pid/cwd" 2>/dev/null || true)
        case "$directory" in /tmp/cd1-runtime7.*) ;; *) exit 0;; esac
        file="$directory/swing_leg_run.ini"
        test -r "$file" || exit 0
        printf 'PID=%s\nPATH=%s\n' "$pid" "$file"
        cat "$file"'''
        while time.monotonic() < deadline and not done.is_set():
            output = _read_command(client, command, sudo=True)
            if output.startswith("MULTIPLE="):
                result["error"] = (
                    "multiple concurrent swing_leg_run processes: "
                    + output.strip()
                )
                return
            if output.startswith("PID=") and "\nPATH=" in output and "kp_foot=" in output:
                pid_line, _, remainder = output.partition("\n")
                path_line, _, text = remainder.partition("\n")
                result["pid"] = pid_line.removeprefix("PID=")
                result["path"] = path_line.removeprefix("PATH=")
                result["text"] = text
                return
            time.sleep(0.05)
    except Exception as exc:
        result["error"] = f"{exc.__class__.__name__}: {exc}"
    finally:
        if client is not None:
            client.close()


def _parse_ini(text: str) -> dict[str, str]:
    values: dict[str, str] = {}
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith(("#", ";")) or "=" not in line:
            continue
        key, value = line.split("=", 1)
        values[key.strip()] = value.strip()
    return values


def _feedback_summary(lines: list[str], leg: int, joint: int) -> dict[str, Any]:
    snapshots = []
    errors: list[str] = []
    for index, line in enumerate(lines, 1):
        try:
            snapshots.append(parse_temperature_tap_line(line, HOST, index))
        except Exception as exc:
            errors.append(f"{exc.__class__.__name__}: {exc}")
    if not snapshots:
        raise RuntimeError("no valid 16-joint telemetry captured during motion")

    selected = [snapshot.joints[(leg, joint)] for snapshot in snapshots]
    selected_positions = [row.position_rad for row in selected]
    selected_velocities = [row.velocity_rad_s for row in selected]
    selected_torques = [row.measured_torque_nm for row in selected]
    selected_temperatures = [
        max(row.motor_celsius, row.driver_celsius) for row in selected
    ]
    unselected_ranges: dict[str, float] = {}
    for axis in sorted(snapshots[0].joints):
        if axis == (leg, joint):
            continue
        positions = [snapshot.joints[axis].position_rad for snapshot in snapshots]
        unselected_ranges[f"L{axis[0]}J{axis[1]}"] = max(positions) - min(positions)

    return {
        "frames": len(snapshots),
        "parse_errors": errors,
        "selected_axis": f"L{leg}J{joint}",
        "position_min_rad": min(selected_positions),
        "position_max_rad": max(selected_positions),
        "position_range_rad": max(selected_positions) - min(selected_positions),
        "max_abs_velocity_rad_s": max(abs(value) for value in selected_velocities),
        "max_abs_torque_nm": max(abs(value) for value in selected_torques),
        "max_temperature_celsius": max(selected_temperatures),
        "largest_unselected_position_range_rad": max(unselected_ranges.values()),
        "unselected_position_ranges_rad": unselected_ranges,
    }


def _parse_overrides(assignments: list[str]) -> dict[str, float]:
    overrides: dict[str, float] = {}
    for assignment in assignments:
        name, separator, raw_value = assignment.partition("=")
        if not separator or name not in PARAMETER_LIMITS:
            raise ValueError(f"invalid --set assignment: {assignment}")
        try:
            value = float(raw_value)
        except ValueError as exc:
            raise ValueError(f"invalid numeric override: {assignment}") from exc
        minimum, maximum = PARAMETER_LIMITS[name]
        if not math.isfinite(value) or not minimum <= value <= maximum:
            raise ValueError(f"override outside Runtime7 limits: {assignment}")
        overrides[name] = value
    return overrides


def run(
    profile_name: str,
    kp_foot: float,
    duration: float,
    leg: int,
    joint: int = 4,
    overrides: dict[str, float] | None = None,
) -> dict[str, Any]:
    if not 1 <= leg <= 4:
        raise ValueError("leg must be 1..4")
    if not 1 <= joint <= 4:
        raise ValueError("joint must be 1..4")
    if not 1.0 <= duration <= 8.0:
        raise ValueError("motion duration must be 1..8 seconds")
    if not PARAMETER_LIMITS["kp_foot"][0] <= kp_foot <= PARAMETER_LIMITS["kp_foot"][1]:
        raise ValueError("kp_foot is outside Runtime7 limits")

    package = inspect_runtime_package(PACKAGE_DIR)
    local_expected = {
        "/home/user/7/swing_leg_run": _sha256(package.binary),
        "/home/user/7/swing_leg_run.ini": _sha256(package.ini),
    }
    monitor = _monitor_client()
    baseline = _runtime_snapshot(monitor)
    active_before = _exact_motion_processes(monitor)
    temp_before = _temporary_directories(monitor)
    if active_before:
        raise RuntimeError(f"existing swing_leg_run detected: {active_before}")
    for path, digest in local_expected.items():
        if baseline.get(path, {}).get("sha256") != digest:
            raise RuntimeError(
                f"persistent runtime mismatch; refusing live start: {path}"
            )
    tap_check = _read_command(
        monitor,
        "test -s /home/user/7/libcd1_temperature_tap.so && "
        "file /home/user/7/libcd1_temperature_tap.so | "
        "grep -q 'ELF 64-bit LSB shared object, ARM aarch64' && "
        "env CD1_HARD_FUSE_MASK=0x0000 "
        "LD_PRELOAD=/home/user/7/libcd1_temperature_tap.so /bin/true 2>&1",
    ).strip()
    expected_tap_probe = (
        "CD1_HARD_FUSE_READY mask=0x0000 "
        "mode=passive_zero_gain_control1"
    )
    if tap_check != expected_tap_probe:
        raise AcceptanceFailure(
            "installed Runtime7 feedback tap does not match the current controller",
            {
                "expected_probe": expected_tap_probe,
                "actual_probe": tap_check or "<no output>",
                "persistent_runtime": baseline,
            },
        )

    robot = RobotConnection(KNOWN_HOSTS)
    robot.connect(
        HOST,
        PORT,
        USERNAME,
        "password",
        password=PASSWORD,
    )
    # Persistent files were independently hash-verified above.  Bypass sync so
    # this acceptance changes only the normal /tmp runtime copy.
    robot._deployed_dir = REMOTE_RUNTIME_DIR  # type: ignore[attr-defined]
    robot._runtime_parameter_defaults = dict(  # type: ignore[attr-defined]
        package.parameter_defaults
    )

    parameters = dict(package.parameter_defaults)
    parameters.update(
        kp_foot=float(kp_foot),
        mxx5_runtime_dir=REMOTE_RUNTIME_DIR,
    )
    parameters.update(overrides or {})
    captured_ini: dict[str, str] = {}
    monitor_done = threading.Event()
    capture_thread = threading.Thread(
        target=_capture_temporary_ini,
        args=(captured_ini, monitor_done),
        daemon=True,
    )
    capture_thread.start()

    motion_started_at: float | None = None
    telemetry_start = 0
    stop_result = ""
    failure: Exception | None = None
    try:
        robot.start_vendor_motion(
            REMOTE_RUNTIME_DIR,
            [leg],
            PASSWORD,
            vendor_parameters=parameters,
            joints=[joint],
        )
        marker_deadline = time.monotonic() + 8.0
        while robot.running and time.monotonic() < marker_deadline:
            if robot._vendor_test_started_seen:  # type: ignore[attr-defined]
                motion_started_at = time.monotonic()
                telemetry_start, _rows = robot.telemetry_after(0)
                break
            time.sleep(0.02)
        if motion_started_at is None:
            raise RuntimeError("vendor motion-start marker was not observed")

        deadline = motion_started_at + duration
        while robot.running and time.monotonic() < deadline:
            time.sleep(0.02)
        if not robot.running:
            raise RuntimeError("vendor process exited before the planned stop")
        stop_result = robot.stop_vendor_motion(REMOTE_RUNTIME_DIR, PASSWORD)
    except Exception as exc:
        failure = exc
        if robot.running:
            try:
                stop_result = robot.stop_vendor_motion(
                    REMOTE_RUNTIME_DIR,
                    PASSWORD,
                )
            except Exception as stop_exc:
                failure = RuntimeError(f"{exc}; planned stop also failed: {stop_exc}")
    finally:
        monitor_done.set()
        capture_thread.join(timeout=3.0)
        for _ in range(100):
            if not robot.running:
                break
            time.sleep(0.05)

    telemetry_end, motion_lines = robot.telemetry_after(telemetry_start)
    log_sequence, logs = robot.logs_after(0)
    del telemetry_end, log_sequence

    after = _runtime_snapshot(monitor)
    active_after = _exact_motion_processes(monitor)
    temp_after = _temporary_directories(monitor)
    monitor.close()

    try:
        robot.disconnect()
    except Exception as exc:
        if failure is None:
            failure = exc

    if failure is not None:
        raise AcceptanceFailure(
            str(failure),
            {
                "exception_type": failure.__class__.__name__,
                "stop_result": stop_result,
                "persistent_runtime_before": baseline,
                "persistent_runtime_after": after,
                "active_processes_after": active_after,
                "temporary_ini_capture": captured_ini,
                "new_temporary_directories": sorted(
                    set(temp_after) - set(temp_before)
                ),
                "operator_log_tail": logs[-30:],
            },
        ) from failure
    if stop_result != "VENDOR_CTRL_C_ACKNOWLEDGED":
        raise RuntimeError(f"unexpected planned-stop result: {stop_result}")
    if baseline != after:
        raise RuntimeError("persistent Runtime7 files changed during parameter run")
    if active_after:
        raise RuntimeError(f"residual swing_leg_run after planned stop: {active_after}")
    if "text" not in captured_ini:
        raise RuntimeError(
            "temporary INI was not captured: " + captured_ini.get("error", "unknown")
        )

    ini_values = _parse_ini(captured_ini["text"])
    mismatches: dict[str, dict[str, str]] = {}
    for name in PARAMETER_LIMITS:
        expected = f"{float(parameters[name]):.6g}"
        actual = ini_values.get(name, "<missing>")
        try:
            numerically_equal = math.isclose(
                float(actual),
                float(expected),
                rel_tol=0.0,
                abs_tol=1e-12,
            )
        except ValueError:
            numerically_equal = False
        if not numerically_equal:
            mismatches[name] = {"expected": expected, "actual": actual}
    joint_key = ("hipx", "hipy", "knee", "foot")[joint - 1]
    expected_switches = {
        f"enable_leg{candidate}_{candidate_joint}": (
            "1" if candidate == leg and candidate_joint == joint_key else "0"
        )
        for candidate in range(1, 5)
        for candidate_joint in ("hipx", "hipy", "knee", "foot")
    }
    for name, expected in expected_switches.items():
        actual = ini_values.get(name, "<missing>")
        if actual != expected:
            mismatches[name] = {"expected": expected, "actual": actual}
    expected_mask = f"0x{1 << (leg - 1):X}"
    if ini_values.get("enable_legs_mask") != expected_mask:
        mismatches["enable_legs_mask"] = {
            "expected": expected_mask,
            "actual": ini_values.get("enable_legs_mask", "<missing>"),
        }
    if mismatches:
        raise RuntimeError(f"temporary INI mismatch: {mismatches}")

    feedback = _feedback_summary(motion_lines, leg, joint)
    if feedback["position_range_rad"] <= 0.01:
        raise RuntimeError(
            f"selected L{leg}J{joint} did not show enough real angular movement: "
            f"{feedback['position_range_rad']:.6f} rad"
        )

    return {
        "profile": profile_name,
        "kp_foot": parameters["kp_foot"],
        "kd_foot": parameters["kd_foot"],
        "swing_frequency": parameters["swing_frequency"],
        "amplitude3": parameters["amplitude3"],
        "leg": leg,
        "joint": joint,
        "planned_motion_seconds": duration,
        "stop_result": stop_result,
        "temporary_ini_path": captured_ini["path"],
        "temporary_ini_verified_fields": len(PARAMETER_LIMITS),
        "parameter_overrides": dict(sorted((overrides or {}).items())),
        "persistent_runtime_unchanged": baseline == after,
        "persistent_runtime": after,
        "new_temporary_directories": sorted(set(temp_after) - set(temp_before)),
        "feedback": feedback,
        "operator_log_tail": logs[-20:],
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--profile", required=True)
    parser.add_argument("--kp-foot", required=True, type=float)
    parser.add_argument("--duration", type=float, default=3.0)
    parser.add_argument("--leg", type=int, default=1)
    parser.add_argument("--joint", type=int, default=4)
    parser.add_argument(
        "--set",
        action="append",
        default=[],
        metavar="NAME=VALUE",
        help="override any Runtime7 numeric field; may be repeated",
    )
    args = parser.parse_args()
    try:
        result = run(
            args.profile,
            args.kp_foot,
            args.duration,
            args.leg,
            args.joint,
            _parse_overrides(args.set),
        )
    except AcceptanceFailure as exc:
        print(
            json.dumps(
                {
                    "status": "failed",
                    "message": str(exc),
                    "details": exc.details,
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        return 2
    except Exception as exc:
        print(
            json.dumps(
                {
                    "status": "failed",
                    "message": str(exc) or exc.__class__.__name__,
                    "details": {"exception_type": exc.__class__.__name__},
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        return 2
    print(
        json.dumps(
            {"status": "passed", "result": result},
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
