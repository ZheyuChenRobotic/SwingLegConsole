from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from controller.archive import (
    _payload_members,
    inspect_archive,
    render_ini,
    validate_parameters,
)
from controller.safety import build_smooth_position_sequence


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "resources" / "swing-leg-test-260603.zip"


class ArchiveTests(unittest.TestCase):
    def test_windows_member_separators_are_portable(self) -> None:
        class RawMemberArchive:
            @staticmethod
            def namelist() -> list[str]:
                # Python's Windows zipfile reader normalises this before a
                # test can observe it, so model the raw Linux view directly.
                return [r"vendor\swing_leg_run", r"vendor\swing_leg_run.ini"]

        members = _payload_members(RawMemberArchive())  # type: ignore[arg-type]
        self.assertEqual(members.binary, r"vendor\swing_leg_run")
        self.assertEqual(members.ini, r"vendor\swing_leg_run.ini")

    def test_archive_is_arm64_payload(self) -> None:
        info = inspect_archive(ARCHIVE)
        self.assertEqual(info["architecture"], "AArch64 / ARM64 Linux")
        self.assertEqual(
            info["binary_sha256"],
            "53387918e6d32255f01239f9477fd98230cc6153c561f3cc79acb2079f64529d",
        )
        self.assertEqual(info["defaults"]["kp"], "80.0")
        self.assertEqual(info["defaults"]["kd"], "4.0")

    def test_rendered_ini_contains_expected_values(self) -> None:
        text = render_ini(
            {
                "kp": 800,
                "kd": 40,
                "kp1": 0,
                "kd1": 0,
                "swing_freq": 0.2,
                "hipx_pos_list": "0,0.005,0,-0.005",
                "enable_legs_mask": "0x5",
            }
        )
        self.assertIn("swing_freq=0.2", text)
        self.assertIn("enable_legs_mask=0x5", text)
        self.assertIn("临时保守软件限位", text)

    def test_no_leg_is_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, "0x1 到 0xF"):
            validate_parameters(
                {
                    "kp": 800,
                    "kd": 40,
                    "kp1": 0,
                    "kd1": 0,
                    "swing_freq": 0.2,
                    "hipx_pos_list": "0,0.005",
                    "enable_legs_mask": "0x0",
                }
            )

    def test_smooth_sequence_stays_inside_provisional_limits(self) -> None:
        values = {
            "motion_center": 0,
            "motion_amplitude": 0.04,
            "soft_limit_min": -0.06,
            "soft_limit_max": 0.06,
            "max_position_step": 0.01,
            "max_target_speed": 0.08,
            "motion_seconds": 8,
        }
        sequence = build_smooth_position_sequence(values, 0.2)
        self.assertGreaterEqual(len(sequence), 24)
        self.assertGreaterEqual(min(sequence), -0.06)
        self.assertLessEqual(max(sequence), 0.06)
        cyclic_steps = [
            abs(sequence[(index + 1) % len(sequence)] - value)
            for index, value in enumerate(sequence)
        ]
        self.assertLessEqual(max(cyclic_steps), 0.01)

    def test_old_wide_position_list_is_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, "hipx_pos_list"):
            validate_parameters(
                {
                    "kp": 80,
                    "kd": 4,
                    "kp1": 0,
                    "kd1": 0,
                    "swing_freq": 0.2,
                    "hipx_pos_list": "0,-0.174,0.124",
                    "enable_legs_mask": "0x1",
                }
            )


if __name__ == "__main__":
    unittest.main()
