from __future__ import annotations

import unittest

from controller.robot import (
    RobotError,
    build_hard_fuse_mask,
    build_mxx5_joint_switches,
)


class Mxx5JointSelectionTests(unittest.TestCase):
    def test_all_off_is_a_valid_no_motion_connectivity_run(self) -> None:
        mask, switches = build_mxx5_joint_switches([], [])
        self.assertEqual(mask, 0x0)
        self.assertEqual(len(switches), 16)
        self.assertEqual(sum(switches.values()), 0)

    def test_selected_legs_cross_selected_joints(self) -> None:
        mask, switches = build_mxx5_joint_switches([3, 4], [2, 4])
        self.assertEqual(mask, 0xC)
        self.assertEqual(sum(switches.values()), 4)
        self.assertEqual(switches["enable_leg3_hipy"], 1)
        self.assertEqual(switches["enable_leg3_foot"], 1)
        self.assertEqual(switches["enable_leg4_hipy"], 1)
        self.assertEqual(switches["enable_leg4_foot"], 1)
        self.assertEqual(switches["enable_leg1_foot"], 0)

    def test_leg_only_selection_keeps_all_joint_switches_zero(self) -> None:
        mask, switches = build_mxx5_joint_switches([1, 4], [])
        self.assertEqual(mask, 0x9)
        self.assertEqual(sum(switches.values()), 0)

    def test_joint_only_selection_forces_mask_and_switches_to_zero(self) -> None:
        mask, switches = build_mxx5_joint_switches([], [1, 2, 3, 4])
        self.assertEqual(mask, 0x0)
        self.assertEqual(sum(switches.values()), 0)

    def test_leg3_joint2_maps_to_hipy_only(self) -> None:
        mask, switches = build_mxx5_joint_switches([3], [2])
        self.assertEqual(mask, 0x4)
        self.assertEqual(switches["enable_leg3_hipy"], 1)
        self.assertEqual(sum(switches.values()), 1)

    def test_leg3_knee_maps_to_joint3(self) -> None:
        mask, switches = build_mxx5_joint_switches([3], [3])
        self.assertEqual(mask, 0x4)
        self.assertEqual(switches["enable_leg3_knee"], 1)
        self.assertEqual(sum(switches.values()), 1)

    def test_legs2_and3_with_joints1_and2_enable_four_switches(self) -> None:
        mask, switches = build_mxx5_joint_switches([2, 3], [1, 2])
        self.assertEqual(mask, 0x6)
        expected = {
            "enable_leg2_hipx",
            "enable_leg2_hipy",
            "enable_leg3_hipx",
            "enable_leg3_hipy",
        }
        self.assertEqual(
            {name for name, value in switches.items() if value == 1}, expected
        )

    def test_all_legs_with_body_joints_enable_twelve_switches(self) -> None:
        mask, switches = build_mxx5_joint_switches([1, 2, 3, 4], [1, 2, 3])
        self.assertEqual(mask, 0xF)
        enabled = {name for name, value in switches.items() if value == 1}
        self.assertEqual(len(enabled), 12)
        self.assertNotIn("enable_leg1_foot", enabled)
        self.assertNotIn("enable_leg4_foot", enabled)

    def test_user_example_all_legs_with_joint2_enables_only_four_hipy(self) -> None:
        mask, switches = build_mxx5_joint_switches([1, 2, 3, 4], [2])
        self.assertEqual(mask, 0xF)
        self.assertEqual(
            {name for name, value in switches.items() if value == 1},
            {
                "enable_leg1_hipy",
                "enable_leg2_hipy",
                "enable_leg3_hipy",
                "enable_leg4_hipy",
            },
        )

    def test_one_hard_fuse_vetoes_one_axis_from_an_all_joint_request(self) -> None:
        mask, switches = build_mxx5_joint_switches(
            [1, 2, 3, 4],
            [1, 2, 3, 4],
            [(2, 3)],
        )
        self.assertEqual(mask, 0xF)
        self.assertEqual(sum(switches.values()), 15)
        self.assertEqual(switches["enable_leg2_knee"], 0)
        self.assertTrue(
            all(
                value == 1
                for name, value in switches.items()
                if name != "enable_leg2_knee"
            )
        )
        self.assertEqual(build_hard_fuse_mask([(2, 3)]), 0x0040)

    def test_hard_fuse_applies_even_when_that_axis_was_explicitly_selected(self) -> None:
        _mask, switches = build_mxx5_joint_switches(
            [2],
            [3],
            [(2, 3)],
        )
        self.assertEqual(sum(switches.values()), 0)
        self.assertEqual(switches["enable_leg2_knee"], 0)

    def test_invalid_hard_fuse_axis_is_rejected(self) -> None:
        with self.assertRaises(RobotError):
            build_mxx5_joint_switches([1], [1], [(5, 1)])


if __name__ == "__main__":
    unittest.main()
