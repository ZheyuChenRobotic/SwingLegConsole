from __future__ import annotations

import hashlib
import inspect
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from controller.robot import (
    MXX5_DEFAULT_PARAMETERS,
    RobotConnection,
    RobotError,
    RuntimeServiceTopology,
    SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
)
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
        self.robot._vendor_reader_done.set()  # type: ignore[attr-defined]


class _DelayedReaderChannel:
    def __init__(self, robot: RobotConnection) -> None:
        self.robot = robot
        self.closed = False
        self.ctrl_c_sent = threading.Event()

    def sendall(self, data: bytes) -> None:
        if data != b"\x03":
            raise AssertionError(f"unexpected PTY data: {data!r}")
        self.robot._running = False  # type: ignore[attr-defined]
        self.ctrl_c_sent.set()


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

    def test_stop_ack_waits_until_the_owned_reader_thread_has_fully_exited(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = _DelayedReaderChannel(robot)
        robot._run_channel = channel  # type: ignore[assignment]
        robot._running = True  # type: ignore[attr-defined]
        robot._vendor_reader_done.clear()  # type: ignore[attr-defined]
        result: list[str] = []
        failure: list[BaseException] = []

        def stop() -> None:
            try:
                result.append(robot.stop_vendor_motion("/home/user", "ignored"))
            except BaseException as exc:  # pragma: no cover - diagnostic capture
                failure.append(exc)

        worker = threading.Thread(target=stop)
        worker.start()
        self.assertTrue(channel.ctrl_c_sent.wait(1.0))
        self.assertTrue(worker.is_alive(), "stop returned before the reader thread was done")
        robot._vendor_reader_done.set()  # type: ignore[attr-defined]
        worker.join(1.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(failure, [])
        self.assertEqual(result, ["VENDOR_CTRL_C_ACKNOWLEDGED"])

    def test_runtime7_start_blocks_untracked_vendor_without_signalling_it(self) -> None:
        source = inspect.getsource(RobotConnection.start_vendor_motion)
        self.assertNotIn("ensure_cd1_runtime_feedback(", source)
        self.assertIn("topology.active_vendor_pids", source)
        self.assertIn("本程序不会抢占或发送信号", source)
        self.assertNotIn("pkill -", source)
        compatibility_source = inspect.getsource(
            RobotConnection.ensure_cd1_runtime_feedback
        )
        self.assertNotIn("ACTIVE_VENDOR", compatibility_source)
        self.assertNotIn("self._run(", compatibility_source)

    def test_runtime7_tap_reads_feedback_and_hard_fuses_selected_command_slots(self) -> None:
        start_source = inspect.getsource(RobotConnection.start_vendor_motion)
        reader_source = inspect.getsource(RobotConnection._read_vendor_output)
        tap_source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_temperature_tap.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("LD_PRELOAD=./{TEMPERATURE_TAP_LIBRARY_NAME}", start_source)
        self.assertIn("CD1_FEEDBACK_BROKER_PRIMARY=1", start_source)
        self.assertIn("self._append_telemetry(line)", reader_source)
        self.assertIn('extern "C" ssize_t recvfrom(', tap_source)
        self.assertIn("function(descriptor, buffer, size, flags", tap_source)
        self.assertIn('extern "C" ssize_t sendto(', tap_source)
        self.assertIn('std::getenv("CD1_HARD_FUSE_MASK")', tap_source)
        self.assertIn('std::getenv("CD1_FEEDBACK_BROKER_PRIMARY")', tap_source)
        self.assertIn("unit.velocity = 0.0F", tap_source)
        self.assertIn("unit.torque = 0.0F", tap_source)
        self.assertIn("unit.kp = 0", tap_source)
        self.assertIn("unit.kd = 0", tap_source)
        self.assertIn("unit.control = 1", tap_source)
        self.assertIn("CD1_HARD_FUSE_FRAME", tap_source)
        self.assertIn("CD1_HARD_FUSE_FAIL_CLOSED", tap_source)
        self.assertIn("CD1_HARD_FUSE_MASK=0x{hard_fuse_mask:04X}", start_source)
        self.assertIn("wait_for_event(self._vendor_hard_fuse_event, 12.0)", start_source)
        self.assertIn("CD1_STAGE_EXPECTED_MASK", start_source)
        self.assertIn("wait_for_event(self._stage_frame_event, 12.0)", start_source)
        self.assertIn("CD1_STAGE_FRAME", tap_source)
        self.assertIn("CD1_STAGE_HEARTBEAT", tap_source)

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

    def test_runtime7_reader_accepts_only_the_expected_hard_fuse_frame_mask(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = b"CD1_HARD_FUSE_FRAME mask=0x0040 verified=1\n"
        channel.recv_stderr_ready.return_value = False
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 0
        robot._vendor_hard_fuse_expected_mask = 0x0040  # type: ignore[attr-defined]
        robot._running = True  # type: ignore[attr-defined]
        robot._run_channel = channel  # type: ignore[assignment]

        robot._read_vendor_output(channel)  # type: ignore[attr-defined]

        self.assertTrue(robot._vendor_hard_fuse_frame_seen)  # type: ignore[attr-defined]
        self.assertTrue(robot._vendor_hard_fuse_event.is_set())  # type: ignore[attr-defined]

    def test_runtime7_start_carries_one_axis_fuse_to_ini_and_frame_filter(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        transport = Mock()
        transport.is_active.return_value = True
        transport.open_session.return_value = channel
        client = Mock()
        client.get_transport.return_value = transport
        robot._client = client  # type: ignore[assignment]
        robot._deployed_dir = REMOTE_RUNTIME_DIR  # type: ignore[attr-defined]
        robot.inspect_runtime_service_topology = Mock(  # type: ignore[method-assign]
            return_value=RuntimeServiceTopology(
                mode=SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
                motion_master_load_state="not-found",
                robot_server_load_state="not-found",
            )
        )

        class ImmediateSafetyThread:
            def __init__(self, *args: object, **kwargs: object) -> None:
                del args, kwargs

            def start(self) -> None:
                robot._vendor_hard_fuse_frame_seen = True  # type: ignore[attr-defined]
                robot._vendor_hard_fuse_event.set()  # type: ignore[attr-defined]
                robot._vendor_startup_event.set()  # type: ignore[attr-defined]

        with patch("controller.robot.threading.Thread", ImmediateSafetyThread):
            robot.start_vendor_motion(
                REMOTE_RUNTIME_DIR,
                [1, 2, 3, 4],
                "",
                vendor_parameters={"mxx5_runtime_dir": REMOTE_RUNTIME_DIR},
                joints=[1, 2, 3, 4],
                hard_fused_joints=[(2, 3)],
            )

        command = channel.exec_command.call_args.args[0]
        self.assertIn("CD1_HARD_FUSE_MASK=0x0040", command)
        self.assertIn("enable_leg2_knee 0", command)
        self.assertIn("enable_leg1_knee 1", command)
        self.assertIn("CD1_HARD_FUSE_READY mask=0x0040", command)
        self.assertEqual(robot._vendor_hard_fuse_expected_mask, 0x0040)  # type: ignore[attr-defined]
        robot._running = False  # type: ignore[attr-defined]

    def test_runtime7_stage_start_requires_exact_ini_mask_and_frame_contract(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        transport = Mock()
        transport.is_active.return_value = True
        transport.open_session.return_value = channel
        client = Mock()
        client.get_transport.return_value = transport
        robot._client = client  # type: ignore[assignment]
        robot._deployed_dir = REMOTE_RUNTIME_DIR  # type: ignore[attr-defined]
        robot.inspect_runtime_service_topology = Mock(  # type: ignore[method-assign]
            return_value=RuntimeServiceTopology(
                mode=SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
                motion_master_load_state="not-found",
                robot_server_load_state="not-found",
            )
        )

        class ImmediateStageThread:
            def __init__(self, *args: object, **kwargs: object) -> None:
                del args, kwargs

            def start(self) -> None:
                robot._vendor_test_started_seen = True  # type: ignore[attr-defined]
                robot._vendor_startup_event.set()  # type: ignore[attr-defined]
                robot._stage_last_heartbeat_monotonic = time.monotonic()  # type: ignore[attr-defined]
                robot._stage_heartbeat_frames = 1  # type: ignore[attr-defined]
                robot._stage_frame_event.set()  # type: ignore[attr-defined]

        with patch("controller.robot.threading.Thread", ImmediateStageThread):
            robot.start_vendor_motion(
                REMOTE_RUNTIME_DIR,
                [1],
                "",
                vendor_parameters={"mxx5_runtime_dir": REMOTE_RUNTIME_DIR},
                joints=[2],
                stage_expected_mask=0x0002,
            )

        command = channel.exec_command.call_args.args[0]
        self.assertIn("enable_leg1_hipy 1", command)
        self.assertIn("enable_leg1_hipx 0", command)
        self.assertIn("CD1_STAGE_EXPECTED_MASK=0x0002", command)
        self.assertIn(
            "CD1_STAGE_READY mask=0x0002 mode=process_per_stage", command
        )
        self.assertEqual(robot._stage_expected_mask, 0x0002)  # type: ignore[attr-defined]
        self.assertTrue(robot.stage_command_frame_seen)
        self.assertIsNotNone(robot.stage_command_heartbeat_age)
        robot._running = False  # type: ignore[attr-defined]

    def test_runtime7_stage_mask_mismatch_fails_before_opening_transport(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = REMOTE_RUNTIME_DIR  # type: ignore[attr-defined]
        robot._transport = Mock()  # type: ignore[method-assign]

        with self.assertRaisesRegex(RobotError, "临时INI启用项不一致"):
            robot.start_vendor_motion(
                REMOTE_RUNTIME_DIR,
                [1],
                "",
                vendor_parameters={"mxx5_runtime_dir": REMOTE_RUNTIME_DIR},
                joints=[2],
                stage_expected_mask=0x0004,
            )

        robot._transport.assert_not_called()  # type: ignore[attr-defined]

    def test_runtime7_reader_tracks_exact_stage_heartbeat_and_rejects_mismatch(self) -> None:
        for observed_mask, expect_violation in ((0x0002, False), (0x0004, True)):
            with self.subTest(observed_mask=observed_mask):
                robot = RobotConnection(Path("unused-known-hosts"))
                channel = Mock()
                channel.recv_ready.side_effect = [True, False]
                channel.recv.return_value = (
                    f"CD1_STAGE_FRAME mask=0x{observed_mask:04X} verified=1\n"
                    f"CD1_STAGE_HEARTBEAT mask=0x{observed_mask:04X} "
                    "frames=7 monotonic_ns=123\n"
                ).encode("ascii")
                channel.recv_stderr_ready.return_value = False
                channel.exit_status_ready.return_value = True
                channel.recv_exit_status.return_value = 0
                robot._stage_expected_mask = 0x0002  # type: ignore[attr-defined]
                robot._running = True  # type: ignore[attr-defined]
                robot._run_channel = channel  # type: ignore[assignment]

                robot._read_vendor_output(channel)  # type: ignore[attr-defined]

                self.assertEqual(bool(robot.stage_violation), expect_violation)
                if expect_violation:
                    channel.sendall.assert_called_with(b"\x03")
                else:
                    self.assertEqual(robot._stage_heartbeat_frames, 7)  # type: ignore[attr-defined]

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
