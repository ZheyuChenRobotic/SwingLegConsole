from __future__ import annotations

import importlib.util
import itertools
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch


SOURCE = (
    Path(__file__).resolve().parents[1]
    / "payload"
    / "cd1_raw_command_snapshot.py"
)
SPEC = importlib.util.spec_from_file_location("cd1_raw_command_snapshot", SOURCE)
assert SPEC is not None and SPEC.loader is not None
snapshot = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(snapshot)


class CommandSnapshotValidationTests(unittest.TestCase):
    @staticmethod
    def frame(
        *,
        fast_index: int | None = None,
        velocity: float | None = None,
        body_control_index: int | None = None,
        position: float = 0.1,
        torque: float = 0.0,
        kp: int = 100,
    ) -> bytes:
        frame = bytearray(snapshot.FRAME_SIZE)
        frame[12:16] = b"DRDR"
        frame[18:20] = snapshot.JOINT_COMMAND.to_bytes(2, "little")
        frame[20:22] = (snapshot.JOINT_COUNT * snapshot.UNIT.size).to_bytes(
            2, "little"
        )
        for index in range(snapshot.JOINT_COUNT):
            command_velocity = (
                float(velocity)
                if velocity is not None
                else (0.006 if index == fast_index else 0.0)
            )
            control = 60 if index % 4 == 3 else 4
            if index == body_control_index:
                control = 1
            snapshot.UNIT.pack_into(
                frame,
                snapshot.UNIT_OFFSET + index * snapshot.UNIT.size,
                0x79,
                index,
                index,
                0,
                position,
                command_velocity,
                torque,
                kp,
                5,
                control,
                0,
            )
        checksum = sum(frame[snapshot.UNIT_OFFSET :]) & 0xFFFF
        frame[22:24] = checksum.to_bytes(2, "little")
        return bytes(frame)

    def test_accepts_only_a_complete_stationary_position_hold_frame(self) -> None:
        self.assertTrue(snapshot.valid_joint_command(self.frame()))

    def test_rejects_a_moving_snapshot_before_takeover(self) -> None:
        self.assertFalse(snapshot.valid_joint_command(self.frame(fast_index=3)))

    def test_stationary_threshold_is_stricter_than_a_slow_motion_command(self) -> None:
        self.assertTrue(snapshot.valid_joint_command(self.frame(velocity=0.0009)))
        self.assertFalse(snapshot.valid_joint_command(self.frame(velocity=0.0011)))

    def test_rejects_an_unbounded_hold_feedforward(self) -> None:
        self.assertTrue(snapshot.valid_joint_command(self.frame(torque=30.0)))
        self.assertFalse(snapshot.valid_joint_command(self.frame(torque=30.1)))

    def test_command_positions_expose_all_sixteen_slots_for_stability_proof(self) -> None:
        positions = snapshot.command_positions(self.frame(position=0.25))
        self.assertEqual(len(positions), 16)
        self.assertTrue(all(value == 0.25 for value in positions))
        torques = snapshot.command_torques(self.frame(torque=0.25))
        self.assertEqual(len(torques), 16)
        self.assertTrue(all(value == 0.25 for value in torques))
        signature = snapshot.command_hold_signature(self.frame(kp=120))
        self.assertEqual(len(signature), 16)
        self.assertEqual(signature[0], (120, 5, 4))

    def test_rejects_non_hold_control_on_a_body_joint(self) -> None:
        self.assertFalse(
            snapshot.valid_joint_command(self.frame(body_control_index=5))
        )

    def test_rejects_a_checksum_mismatch(self) -> None:
        frame = bytearray(self.frame())
        frame[-1] ^= 0x01
        self.assertFalse(snapshot.valid_joint_command(bytes(frame)))

    def test_tmpfs_snapshot_creation_is_exclusive_and_root_owned(self) -> None:
        source = SOURCE.read_text(encoding="utf-8")
        self.assertIn("os.O_EXCL", source)
        self.assertIn("status.st_uid != 0", source)
        self.assertIn("status.st_gid != 0", source)
        self.assertIn("status.st_nlink != 1", source)
        self.assertIn("MINIMUM_STABLE_SECONDS = 0.20", source)
        self.assertIn("MINIMUM_STABLE_FRAMES = 5", source)
        self.assertIn("MAX_COMMAND_POSITION_DRIFT_RAD", source)
        self.assertIn("MAX_COMMAND_TORQUE_DRIFT_NM", source)
        self.assertIn("hold_signature != stable_hold_signature", source)

    def test_main_requires_a_new_stable_window_after_a_moving_candidate(self) -> None:
        class FakeSocket:
            def __init__(self, frames: list[bytes]) -> None:
                self.frames = list(frames)
                self.received = 0

            def bind(self, _address: object) -> None:
                pass

            def settimeout(self, _seconds: float) -> None:
                pass

            def recvfrom(self, _maximum: int) -> tuple[bytes, tuple[str, int, int]]:
                frame = self.frames.pop(0)
                self.received += 1
                return frame, ("eth1", 0, snapshot.PACKET_OUTGOING)

            def close(self) -> None:
                pass

        stable = self.frame()
        moving = self.frame(fast_index=3)
        fake_socket = FakeSocket([stable] * 4 + [moving] + [stable] * 5)
        clock = itertools.count(start=0.0, step=0.05)
        open_mock = Mock(return_value=7)
        write_mock = Mock(return_value=snapshot.FRAME_SIZE)
        status = SimpleNamespace(
            st_mode=snapshot.stat.S_IFREG | 0o600,
            st_size=snapshot.FRAME_SIZE,
            st_uid=0,
            st_gid=0,
            st_nlink=1,
        )
        with (
            patch.object(snapshot.socket, "AF_PACKET", 17, create=True),
            patch.object(snapshot.socket, "socket", return_value=fake_socket),
            patch.object(snapshot.time, "monotonic", side_effect=lambda: next(clock)),
            patch.object(snapshot.os, "open", open_mock),
            patch.object(snapshot.os, "write", write_mock),
            patch.object(snapshot.os, "fsync"),
            patch.object(snapshot.os, "close"),
            patch.object(snapshot.os, "stat", return_value=status),
            patch("sys.argv", ["snapshot"]),
            patch("builtins.print"),
        ):
            result = snapshot.main()

        self.assertEqual(result, 0)
        self.assertEqual(fake_socket.received, 10)
        open_mock.assert_called_once()
        write_mock.assert_called_once_with(7, stable)


if __name__ == "__main__":
    unittest.main()
