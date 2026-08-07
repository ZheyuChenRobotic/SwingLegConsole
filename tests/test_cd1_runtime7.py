from __future__ import annotations

import hashlib
import inspect
import tempfile
import unittest
from pathlib import Path

from controller.robot import MXX5_DEFAULT_PARAMETERS, RobotConnection
from controller.runtime_package import (
    REMOTE_RUNTIME_DIR,
    RuntimePackageError,
    inspect_runtime_package,
)
from ui.main_window import ECAN_REMOTE_UPLOAD_DIR, MainWindow


PACKAGE_DIR = Path(__file__).resolve().parents[2] / "7"


class _CtrlCChannel:
    def __init__(self, robot: RobotConnection) -> None:
        self.robot = robot
        self.closed = False
        self.sent: list[bytes] = []

    def sendall(self, data: bytes) -> None:
        self.sent.append(data)
        # Simulate the reader acknowledging the vendor exit.
        self.robot._running = False  # type: ignore[attr-defined]


class _Sftp:
    def __init__(self) -> None:
        self.puts: list[tuple[str, str]] = []
        self.chmods: list[tuple[str, int]] = []
        self.renames: list[tuple[str, str]] = []

    def put(self, local: str, remote: str) -> None:
        self.puts.append((local, remote))

    def chmod(self, path: str, mode: int) -> None:
        self.chmods.append((path, mode))

    def posix_rename(self, source: str, target: str) -> None:
        self.renames.append((source, target))

    def remove(self, path: str) -> None:
        raise AssertionError(f"unexpected cleanup: {path}")

    def close(self) -> None:
        pass


class _Client:
    def __init__(self, sftp: _Sftp) -> None:
        self.sftp = sftp

    def open_sftp(self) -> _Sftp:
        return self.sftp


class Runtime7Tests(unittest.TestCase):
    def test_long_running_transport_enables_ssh_keepalive(self) -> None:
        source = inspect.getsource(RobotConnection.connect)
        self.assertIn("transport.set_keepalive(15)", source)

    def test_existing_vendor_temperature_tap_is_read_only_and_pc_owned(self) -> None:
        root = Path(__file__).resolve().parents[1]
        path = root / "payload" / "cd1_process_memory_temperature.py"
        source = path.read_text(encoding="utf-8")
        self.assertIn('os.open(f"/proc/{pid}/mem", os.O_RDONLY)', source)
        self.assertIn("os.pread", source)
        self.assertIn("valid_feedback", source)
        self.assertIn("FEEDBACK_COMMAND = 0x8921", source)
        self.assertNotIn("sendto(", source)
        self.assertNotIn("socket(", source)
        self.assertNotIn("ptrace(", source)
        self.assertNotIn("subprocess", source)
        self.assertIn("cd1_process_memory_temperature.py", (
            root / "build_exe.bat"
        ).read_text(encoding="utf-8"))

    def test_connect_flow_prepares_ecan_then_syncs_runtime7(self) -> None:
        source = inspect.getsource(MainWindow._connect_robot)
        ecan_call = source.index("self.robot.ensure_ecan_runtime(")
        runtime_call = source.index("self.robot.ensure_runtime_directory_uploaded(")
        self.assertLess(ecan_call, runtime_call)
        self.assertIn("ECAN_REMOTE_UPLOAD_DIR", source)
        self.assertIn('self.sudo_edit.text()', source)
        self.assertEqual(ECAN_REMOTE_UPLOAD_DIR, "/home/user")

    def test_manual_resync_prepares_ecan_then_syncs_runtime7(self) -> None:
        source = inspect.getsource(MainWindow._deploy)
        ecan_call = source.index("self.robot.ensure_ecan_runtime(")
        runtime_call = source.index("self.robot.ensure_runtime_directory_uploaded(")
        self.assertLess(ecan_call, runtime_call)
        self.assertIn("ECAN_REMOTE_UPLOAD_DIR", source)
        self.assertIn('self.sudo_edit.text()', source)
        self.assertIn('"ecan": ecan_result', source)
        self.assertIn('"runtime": runtime_result', source)

    def test_ecan_runtime_reuses_a_complete_installed_runtime(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            package = Path(temporary) / "ecan-master.test.deb"
            package.write_bytes(b"test-deb")
            digest = hashlib.sha256(package.read_bytes()).hexdigest()
            responses = iter(
                [
                    (0, ""),
                    (0, digest + "  remote"),
                    (0, "installed"),
                    (0, ""),
                    (0, "-rw-r--r-- libecanmaster.so"),
                ]
            )
            robot = RobotConnection(Path(temporary) / "known_hosts")
            robot._run = lambda *args, **kwargs: next(responses)  # type: ignore[method-assign]
            result = robot.ensure_ecan_runtime(package, "/home/user", "ignored")
        self.assertEqual(result["status"], "installed")
        self.assertEqual(result["package"], "reused")
        self.assertEqual(result["library"], "/opt/robot/lib/libecanmaster.so")

    def test_ecan_deb_is_uploaded_even_when_runtime_is_already_installed(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            package = Path(temporary) / "ecan-master.test.deb"
            package.write_bytes(b"test-deb")
            digest = hashlib.sha256(package.read_bytes()).hexdigest()
            responses = iter(
                [
                    (0, ""),
                    (1, ""),
                    (0, digest + "  staged"),
                    (0, digest + "  final"),
                    (0, "installed"),
                    (0, ""),
                    (0, "-rw-r--r-- libecanmaster.so"),
                ]
            )
            calls: list[str] = []
            robot = RobotConnection(Path(temporary) / "known_hosts")
            sftp = _Sftp()
            robot._client = _Client(sftp)  # type: ignore[assignment]

            def run(command: str, **kwargs: object) -> tuple[int, str]:
                calls.append(command)
                return next(responses)

            robot._run = run  # type: ignore[method-assign]
            result = robot.ensure_ecan_runtime(package, "/home/user", "unused")
        self.assertEqual(result["status"], "installed")
        self.assertEqual(result["package"], "uploaded")
        self.assertEqual(len(sftp.puts), 1)
        self.assertTrue(
            sftp.puts[0][1].startswith(
                "/home/user/ecan-master.test.deb.upload."
            )
        )
        self.assertFalse(any("dpkg -i" in command for command in calls))

    def test_ecan_runtime_uploads_and_installs_only_when_missing(self) -> None:
        calls: list[tuple[str, dict[str, object]]] = []
        with tempfile.TemporaryDirectory() as temporary:
            package = Path(temporary) / "ecan-master.test.deb"
            package.write_bytes(b"test-deb")
            digest = hashlib.sha256(package.read_bytes()).hexdigest()
            responses = iter(
                [
                    (0, ""),
                    (1, ""),
                    (0, digest + "  staged"),
                    (0, digest + "  final"),
                    (0, ""),
                    (1, ""),
                    (0, "dpkg installed"),
                    (0, "-rw-r--r-- libecanmaster.so"),
                ]
            )
            robot = RobotConnection(Path(temporary) / "known_hosts")
            sftp = _Sftp()
            robot._client = _Client(sftp)  # type: ignore[assignment]

            def run(command: str, **kwargs: object) -> tuple[int, str]:
                calls.append((command, kwargs))
                return next(responses)

            robot._run = run  # type: ignore[method-assign]
            result = robot.ensure_ecan_runtime(
                package,
                "/home/user",
                "sudo-secret",
            )
        self.assertEqual(result["status"], "installed_now")
        self.assertEqual(result["package"], "uploaded")
        self.assertEqual(
            sftp.puts[0][0],
            str(package),
        )
        self.assertTrue(
            sftp.puts[0][1].startswith(
                "/home/user/ecan-master.test.deb.upload."
            )
        )
        self.assertIn(
            (
                sftp.puts[0][1],
                "/home/user/ecan-master.test.deb",
            ),
            sftp.renames,
        )
        install_calls = [call for call in calls if "dpkg -i" in call[0]]
        self.assertEqual(len(install_calls), 1)
        self.assertEqual(install_calls[0][1].get("stdin_text"), "sudo-secret\n")

    def test_real_package_defaults_are_read_from_cd1_7(self) -> None:
        package = inspect_runtime_package(PACKAGE_DIR)
        self.assertEqual(package.directory, PACKAGE_DIR.resolve())
        self.assertEqual(
            package.parameter_defaults["kp_foot"],
            float(package.values["kp_foot"]),
        )
        self.assertEqual(
            package.parameter_defaults["kd_foot"],
            float(package.values["kd_foot"]),
        )
        self.assertEqual(package.parameter_defaults["amplitude0"], 1.3)
        self.assertEqual(package.parameter_defaults["offset0"], 0.5)
        self.assertEqual(package.values["enable_legs_mask"], "0x0")
        self.assertEqual(
            sum(
                int(value)
                for name, value in package.values.items()
                if name.startswith("enable_leg") and name != "enable_legs_mask"
            ),
            0,
        )
        directions = {
            name: value
            for name, value in package.values.items()
            if name.startswith("joint_dir_leg")
        }
        self.assertEqual(len(directions), 16)
        self.assertTrue(set(directions.values()) <= {"-1", "1"})
        self.assertEqual(
            directions,
            {
                "joint_dir_leg1_hipx": "-1",
                "joint_dir_leg1_hipy": "1",
                "joint_dir_leg1_knee": "1",
                "joint_dir_leg1_foot": "1",
                "joint_dir_leg2_hipx": "-1",
                "joint_dir_leg2_hipy": "-1",
                "joint_dir_leg2_knee": "-1",
                "joint_dir_leg2_foot": "-1",
                "joint_dir_leg3_hipx": "-1",
                "joint_dir_leg3_hipy": "-1",
                "joint_dir_leg3_knee": "-1",
                "joint_dir_leg3_foot": "1",
                "joint_dir_leg4_hipx": "-1",
                "joint_dir_leg4_hipy": "1",
                "joint_dir_leg4_knee": "1",
                "joint_dir_leg4_foot": "-1",
            },
        )
        self.assertEqual(REMOTE_RUNTIME_DIR, "/home/user/7")
        self.assertEqual(MXX5_DEFAULT_PARAMETERS["kp_foot"], 50.0)
        self.assertEqual(MXX5_DEFAULT_PARAMETERS["kd_foot"], 5.0)

    def test_package_rejects_a_motion_enabled_source_ini(self) -> None:
        source = inspect_runtime_package(PACKAGE_DIR)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "swing_leg_run").write_bytes(source.binary.read_bytes())
            text = source.ini.read_text(encoding="utf-8")
            (root / "swing_leg_run.ini").write_text(
                text.replace("enable_legs_mask=0x0", "enable_legs_mask=0x1"),
                encoding="utf-8",
            )
            with self.assertRaises(RuntimePackageError):
                inspect_runtime_package(root)

    def test_stop_writes_only_literal_ctrl_c_to_owned_pty(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            robot = RobotConnection(Path(temporary) / "known_hosts")
            channel = _CtrlCChannel(robot)
            robot._run_channel = channel  # type: ignore[assignment]
            robot._running = True  # type: ignore[attr-defined]
            robot._run = lambda *args, **kwargs: self.fail(  # type: ignore[method-assign]
                "Ctrl+C stop must not open another remote command"
            )
            result = robot.stop_vendor_motion("/home/user", "ignored")
            self.assertEqual(result, "VENDOR_CTRL_C_ACKNOWLEDGED")
            self.assertEqual(channel.sent, [b"\x03"])

    def test_runtime7_start_does_not_block_on_an_untracked_vendor_process(self) -> None:
        source = inspect.getsource(RobotConnection.start_vendor_motion)
        self.assertNotIn("ensure_cd1_runtime_feedback(", source)
        self.assertIn("直接启动本次Runtime7实例", source)
        compatibility_source = inspect.getsource(
            RobotConnection.ensure_cd1_runtime_feedback
        )
        self.assertNotIn("ACTIVE_VENDOR", compatibility_source)
        self.assertNotIn("self._run(", compatibility_source)

    def test_runtime7_temperature_tap_only_copies_received_feedback(self) -> None:
        start_source = inspect.getsource(RobotConnection.start_vendor_motion)
        reader_source = inspect.getsource(RobotConnection._read_vendor_output)
        tap_source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_temperature_tap.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("LD_PRELOAD=./{TEMPERATURE_TAP_LIBRARY_NAME}", start_source)
        self.assertIn("self._append_telemetry(line)", reader_source)
        self.assertIn('extern "C" ssize_t recvfrom(', tap_source)
        self.assertIn("function(descriptor, buffer, size, flags", tap_source)
        self.assertNotIn("sendto(", tap_source)

    def test_temperature_telemetry_is_separate_from_operator_logs(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        line = "CD1_TEMPERATURE_V1 source_ns=1 " + " ".join(
            f"L{index // 4 + 1}J{index % 4 + 1}=0,0,0,30,40,1,0"
            for index in range(16)
        )
        robot._append_telemetry(line)  # type: ignore[attr-defined]
        sequence, rows = robot.telemetry_after(0)
        self.assertEqual(sequence, 1)
        self.assertEqual(rows, [line])
        self.assertEqual(robot.logs_after(0), (0, []))

    def test_directory_sync_stages_hashes_and_sets_safe_modes(self) -> None:
        package = inspect_runtime_package(PACKAGE_DIR)
        responses = iter(
            [
                (0, ""),
                (1, ""),
                (0, package.file_sha256["swing_leg_run"] + "  staged"),
                (0, package.file_sha256["swing_leg_run"] + "  final"),
                (1, ""),
                (0, package.file_sha256["swing_leg_run.ini"] + "  staged"),
                (0, package.file_sha256["swing_leg_run.ini"] + "  final"),
            ]
        )
        with tempfile.TemporaryDirectory() as temporary:
            robot = RobotConnection(Path(temporary) / "known_hosts")
            sftp = _Sftp()
            robot._client = _Client(sftp)  # type: ignore[assignment]
            robot._run = lambda *args, **kwargs: next(responses)  # type: ignore[method-assign]
            result = robot.ensure_runtime_directory_uploaded(PACKAGE_DIR)
            self.assertEqual(
                robot._runtime_parameter_defaults,  # type: ignore[attr-defined]
                dict(package.parameter_defaults),
            )
        self.assertEqual(
            result,
            {"swing_leg_run": "uploaded", "swing_leg_run.ini": "uploaded"},
        )
        self.assertEqual(len(sftp.puts), 2)
        self.assertTrue(sftp.puts[0][1].startswith("/home/user/7/swing_leg_run.upload."))
        self.assertTrue(sftp.puts[1][1].startswith("/home/user/7/swing_leg_run.ini.upload."))
        self.assertIn(("/home/user/7/swing_leg_run", 0o755), sftp.chmods)
        self.assertIn(("/home/user/7/swing_leg_run.ini", 0o644), sftp.chmods)


if __name__ == "__main__":
    unittest.main()
