from __future__ import annotations

import unittest
from pathlib import Path

from unittest.mock import MagicMock, patch

from controller.temperature import (
    TemperatureReadError,
    parse_temperature_capture,
    read_temperature_snapshot,
)


class TemperatureParsingTests(unittest.TestCase):
    def test_parses_all_joint_temperature_rows(self) -> None:
        rows = ["TEMP_LIVE frames=4 L1J1=31.0/34.0C", "TEMP_CAPTURE_FRAMES=8"]
        for leg in range(1, 5):
            for joint in range(1, 5):
                motor = 40.00 if (leg, joint) == (4, 4) else 31.25
                driver = 41.00 if (leg, joint) == (4, 4) else 34.50
                rows.append(
                    f"TEMP_RESULT leg={leg} joint={joint} "
                    f"motor_max={motor:.2f}C driver_max={driver:.2f}C"
                )
        output = "\n".join(rows)
        snapshot = parse_temperature_capture(output, "10.21.33.106")
        self.assertEqual(snapshot.frames, 8)
        self.assertEqual(len(snapshot.joints), 16)
        self.assertEqual(snapshot.joints[(1, 1)].motor_celsius, 31.25)
        self.assertEqual(snapshot.joints[(4, 4)].driver_celsius, 41.0)

    def test_rejects_empty_feedback(self) -> None:
        with self.assertRaises(TemperatureReadError):
            parse_temperature_capture("TEMP_CAPTURE_FRAMES=0", "10.21.33.106")

    def test_rejects_partial_temperature_feedback(self) -> None:
        with self.assertRaises(TemperatureReadError):
            parse_temperature_capture(
                "TEMP_CAPTURE_FRAMES=3\n"
                "TEMP_RESULT leg=1 joint=1 motor_max=31.25C driver_max=34.50C",
                "10.21.33.103",
            )

    @patch("controller.temperature.paramiko.SSHClient")
    def test_keeps_current_connected_host_instead_of_rewriting_to_106(
        self, ssh_client: MagicMock
    ) -> None:
        client = ssh_client.return_value
        client.exec_command.return_value = (MagicMock(), MagicMock(), MagicMock())
        # The capture source check is all that is needed to verify connection
        # routing; force the remote hash path to stop before any upload.
        client.exec_command.side_effect = RuntimeError("stop after connect")
        with self.assertRaises(TemperatureReadError):
            read_temperature_snapshot(
                identity_host="10.21.33.103",
                port=22,
                username="user",
                auth_mode="password",
                password="x",
                key_path="",
                known_hosts_path=Path(__file__),
                capture_source=Path(__file__),
            )
        self.assertEqual(client.connect.call_args.kwargs["hostname"], "10.21.33.103")


if __name__ == "__main__":
    unittest.main()
