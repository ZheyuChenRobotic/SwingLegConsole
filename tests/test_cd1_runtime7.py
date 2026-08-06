from __future__ import annotations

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
