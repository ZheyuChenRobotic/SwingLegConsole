from __future__ import annotations

import unittest

from controller.joint_display_names import (
    axis_display_name,
    compact_axis_display_name,
    humanize_runtime_text,
    humanize_temperature_log_preview,
    joint_display_name,
    leg_display_name,
)


class JointDisplayNameTests(unittest.TestCase):
    def test_all_leg_and_joint_names_match_the_operator_vocabulary(self) -> None:
        self.assertEqual(
            [leg_display_name(value) for value in range(1, 5)],
            ["左前腿", "右前腿", "左后腿", "右后腿"],
        )
        self.assertEqual(
            [joint_display_name(value) for value in range(1, 5)],
            ["侧摆关节", "髋关节", "膝关节", "轮关节"],
        )
        self.assertEqual(axis_display_name(2, 3), "右前腿 膝关节")
        self.assertEqual(compact_axis_display_name(2, 3), "右前 膝")

    def test_runtime_display_translation_preserves_protocol_variables(self) -> None:
        rendered = humanize_runtime_text(
            "腿2 J3 alarm; L4J1 offline; CD1_J23_KP=80"
        )
        self.assertIn("右前腿 膝关节 alarm", rendered)
        self.assertIn("右后腿 侧摆关节 offline", rendered)
        self.assertIn("CD1_J23_KP=80", rendered)

    def test_temperature_preview_names_rows_without_changing_other_fields(self) -> None:
        source = (
            "检测时间\t主机\t腿\t关节\t绝对角度\t相对角度\t电机温度\t驱动温度\t状态\n"
            "2026-08-08T10:00:00+08:00\trobot\t2\t3\t1\t0\t40\t41\t1"
        )
        rendered = humanize_temperature_log_preview(source)
        self.assertIn("腿部\t关节名称", rendered)
        self.assertIn("robot\t右前腿\t膝关节\t1\t0\t40\t41\t1", rendered)


if __name__ == "__main__":
    unittest.main()
