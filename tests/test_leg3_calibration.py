from __future__ import annotations

import tempfile
import unittest
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

from controller.leg3_calibration import (
    calibration_path,
    derive_joint_calibration,
    empty_profile,
    load_profile,
    merge_joint_calibration,
    save_profile,
)


def completed_log(joint: int, low: float, high: float) -> str:
    return "\n".join(
        (
            "LIMIT_CONTACT "
            f"leg=3 joint={joint} hit=1 position={low:.6f} "
            f"command_target={low - 1.0:.6f} velocity=0.0010 "
            "command_speed=0.1000 resistance=5.0 baseline=1.0 jump=4.0 "
            "jump_threshold=0.5 factory_torque=2.5 direction=-1 "
            "action=immediate_backoff",
            "LIMIT_REBOUND "
            f"leg=3 joint={joint} hits=1 next_direction=1",
            "LIMIT_CONTACT "
            f"leg=3 joint={joint} hit=2 position={high:.6f} "
            f"command_target={high + 1.0:.6f} velocity=0.0010 "
            "command_speed=0.1000 resistance=5.0 baseline=1.0 jump=4.0 "
            "jump_threshold=0.5 factory_torque=2.5 direction=1 "
            "action=immediate_backoff",
            "LIMIT_SCAN_RETURN "
            f"leg=3 joint={joint} hits=2 contact_targets=(-1.0,1.0) "
            "return_target=0.0 action=midpoint",
        )
    )


class Leg3CalibrationTests(unittest.TestCase):
    @staticmethod
    def _load_update_tool():
        path = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "update_leg3_calibration_from_log.py"
        )
        spec = spec_from_file_location("update_leg3_calibration_test", path)
        assert spec is not None and spec.loader is not None
        module = module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def test_derives_separate_actual_and_command_safe_ranges(self) -> None:
        item = derive_joint_calibration(
            completed_log(2, -0.8, 0.6),
            joint=2,
            source_log="leg3-j2.log",
            actual_margin=0.04,
        )
        self.assertAlmostEqual(item.safe_actual_min, -0.76)
        self.assertAlmostEqual(item.safe_actual_max, 0.56)
        self.assertLess(item.command_min, item.safe_command_min)
        self.assertLess(item.safe_command_max, item.command_max)
        self.assertNotAlmostEqual(
            item.safe_actual_max - item.safe_actual_min,
            item.safe_command_max - item.safe_command_min,
        )

    def test_rejects_single_side_or_same_direction_contacts(self) -> None:
        incomplete = completed_log(1, -0.4, 0.5).replace(
            "direction=1 action=immediate_backoff",
            "direction=-1 action=immediate_backoff",
        )
        with self.assertRaisesRegex(ValueError, "相反方向"):
            derive_joint_calibration(
                incomplete,
                joint=1,
                source_log="bad.log",
            )

    def test_rejects_missing_scan_return(self) -> None:
        incomplete = completed_log(3, -0.5, 0.5).replace(
            "LIMIT_SCAN_RETURN", "LIMIT_SCAN_NOT_COMPLETE"
        )
        with self.assertRaisesRegex(ValueError, "双侧扫描未完成"):
            derive_joint_calibration(
                incomplete,
                joint=3,
                source_log="bad.log",
            )

    def test_profile_is_complete_only_after_all_three_joints(self) -> None:
        profile = empty_profile()
        for joint in (1, 2):
            profile = merge_joint_calibration(
                profile,
                derive_joint_calibration(
                    completed_log(joint, -0.5, 0.5),
                    joint=joint,
                    source_log=f"j{joint}.log",
                ),
            )
        self.assertFalse(profile.complete)
        with self.assertRaisesRegex(ValueError, "缺少关节"):
            profile.motion_parameters()

        profile = merge_joint_calibration(
            profile,
            derive_joint_calibration(
                completed_log(3, -0.5, 0.5),
                joint=3,
                source_log="j3.log",
            ),
        )
        self.assertTrue(profile.complete)
        values = profile.motion_parameters()
        self.assertTrue(values["leg3_calibration_complete"])
        self.assertIn("leg3_j3_safe_command_max", values)

    def test_profile_round_trip_is_pc_local_and_atomic(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            profile = empty_profile()
            for joint in (1, 2, 3):
                profile = merge_joint_calibration(
                    profile,
                    derive_joint_calibration(
                        completed_log(joint, -0.5, 0.5),
                        joint=joint,
                        source_log=Path(temp_dir) / f"j{joint}.log",
                    ),
                )
            path = calibration_path(temp_dir)
            saved = save_profile(path, profile)
            loaded = load_profile(saved)
            self.assertEqual(loaded, profile)
            self.assertTrue(str(saved).startswith(str(Path(temp_dir).resolve())))
            self.assertEqual(list(saved.parent.glob("*.tmp")), [])

    def test_pc_tool_registers_only_the_requested_completed_joint(self) -> None:
        module = self._load_update_tool()
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            log = root / "leg3-j2.log"
            original = completed_log(2, -0.8, 0.6)
            log.write_text(original, encoding="utf-8")
            output = root / "data" / "leg3-calibration.json"

            saved = module.register_log(
                log,
                joint=2,
                output_path=output,
                margin=0.04,
            )

            profile = load_profile(saved)
            self.assertEqual(set(profile.joints), {2})
            self.assertFalse(profile.complete)
            self.assertEqual(log.read_text(encoding="utf-8"), original)
            source = Path(module.__file__).read_text(encoding="utf-8")
            for forbidden in ("paramiko", "ros2 ", "/SDK_MODE", "systemctl"):
                self.assertNotIn(forbidden, source)


if __name__ == "__main__":
    unittest.main()
