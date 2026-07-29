from __future__ import annotations

import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from controller.robot import (
    CD1_REQUIRED_SERVICES,
    CD1_RESTORE_SERVICES,
    CD1_STOP_SERVICES,
    RobotError,
    RobotConnection,
    _is_motion_start_marker,
    _remote_dir,
    build_direct_cycle_args,
    build_factory_motion_settings,
    build_sdk_motion_args,
)


class RemotePathTests(unittest.TestCase):
    def test_normal_work_directory_is_allowed(self) -> None:
        self.assertEqual(_remote_dir("/home/user/swing-leg-test/"), "/home/user/swing-leg-test")

    def test_root_directory_is_rejected(self) -> None:
        with self.assertRaises(RobotError):
            _remote_dir("/")

    def test_parent_traversal_is_rejected(self) -> None:
        with self.assertRaises(RobotError):
            _remote_dir("/home/user/../root")

    def test_shell_characters_are_rejected(self) -> None:
        with self.assertRaises(RobotError):
            _remote_dir("/home/user/test;reboot")

    def test_cd1_services_stop_and_restore_in_safe_order(self) -> None:
        self.assertEqual(
            CD1_STOP_SERVICES,
            ("motion_master.service",),
        )
        self.assertEqual(
            CD1_RESTORE_SERVICES,
            ("motion_master.service", "robot_server.service"),
        )
        self.assertEqual(
            CD1_REQUIRED_SERVICES,
            ("motion_master.service", "robot_server.service"),
        )

    def test_countdown_is_not_the_motion_start_marker(self) -> None:
        self.assertFalse(_is_motion_start_marker("5s 后测试开始... 请远离机器人！！！"))
        self.assertFalse(_is_motion_start_marker("1s 后测试开始... 请远离机器人！！！"))
        self.assertTrue(_is_motion_start_marker("测试开始！！！"))

    @staticmethod
    def _sdk_values() -> dict[str, float]:
        return {
            "motion_seconds": 5,
            "motion_amplitude": 0.01,
            "wheel_amplitude": 0.02,
            "swing_freq": 0.2,
            "kp": 80,
            "kd": 8,
            "kp1": 20,
            "kd1": 0.8,
            "torque_limit": 0.9,
            "wheel_torque_limit": 0.3,
            "velocity_limit": 0.5,
            "temperature_limit": 65,
            "position_margin": 0.03,
        }

    def test_sdk_motion_args_support_multiple_legs_and_joints(self) -> None:
        args = build_sdk_motion_args([1, 3], [1, 2, 3, 4], self._sdk_values())
        self.assertEqual(args[args.index("--legs") + 1], "1,3")
        self.assertEqual(args[args.index("--joints") + 1], "1,2,3,4")
        self.assertEqual(args[args.index("--sdk-rate") + 1], "200")

    def test_sdk_motion_args_reject_unsafe_gain(self) -> None:
        values = self._sdk_values()
        values["kp"] = 181
        with self.assertRaises(RobotError):
            build_sdk_motion_args([1], [1], values)

    def test_sdk_motion_args_accept_realistic_torque_observation_threshold(self) -> None:
        values = self._sdk_values()
        values["torque_limit"] = 3.0
        values["wheel_torque_limit"] = 2.0
        args = build_sdk_motion_args([1], [1, 4], values)
        self.assertEqual(args[args.index("--torque-limit") + 1], "3")
        self.assertEqual(args[args.index("--wheel-torque-limit") + 1], "2")

    def test_direct_cycle_args_support_body_joints_and_wheel_together(self) -> None:
        values = self._sdk_values()
        values.update(
            cycle_count=10,
            wheel_speed=0.5,
            feedback_timeout=1.5,
            tracking_error=0.01,
        )
        args = build_direct_cycle_args([1, 3], [1, 2, 4], values)
        self.assertEqual(args[0], "--cycle")
        self.assertEqual(args[args.index("--legs") + 1], "1,3")
        self.assertEqual(args[args.index("--joints") + 1], "1,2,4")
        self.assertEqual(args[args.index("--count") + 1], "10")
        self.assertEqual(args[args.index("--wheel-speed") + 1], "0.5")

    def test_direct_cycle_args_replace_a_bad_count_instead_of_rejecting_start(self) -> None:
        values = self._sdk_values()
        values["cycle_count"] = 2.5
        args = build_direct_cycle_args([1], [1], values)
        self.assertEqual(args[args.index("--count") + 1], "10")

    def test_factory_motion_uses_verified_j1_and_wheel_profiles(self) -> None:
        settings = build_factory_motion_settings(
            [1, 4], [1, 2, 3, 4], {"cycle_count": 10}
        )
        self.assertEqual(settings["legs_mask"], 0x9)
        self.assertEqual(settings["joints_mask"], 0xF)
        self.assertEqual(settings["amplitude"], 0.25)
        self.assertEqual(settings["frequency"], 0.10)
        self.assertEqual(settings["joint1_kp"], 400)
        self.assertEqual(settings["joint1_kd"], 20)
        self.assertEqual(settings["joint23_kp"], 800)
        self.assertEqual(settings["joint23_kd"], 40)
        self.assertEqual(settings["wheel_control"], 60)
        self.assertEqual(settings["wheel_speed"], 2.0)
        self.assertEqual(settings["wheel_kd"], 100)
        self.assertEqual(settings["wheel_alternate"], 1)
        self.assertEqual(settings["j1_one_sided"], 0)
        self.assertEqual(settings["limit_bounce"], 1)
        self.assertEqual(settings["limit_speed"], 0.55)
        self.assertEqual(settings["joint1_limit_speed"], 0.50)
        self.assertEqual(settings["joint1_limit_max_travel"], 1.50)
        self.assertEqual(settings["joint23_limit_max_travel"], 2.50)
        self.assertEqual(settings["limit_arm_delay"], 0.0)
        self.assertEqual(settings["use_factory_trajectory"], 0)
        self.assertEqual(settings["use_factory_j23"], 0)
        self.assertEqual(settings["j23_return_on_stall"], 1)

    def test_factory_motion_automatically_couples_joint_two_and_three(self) -> None:
        settings = build_factory_motion_settings([3], [2], {"cycle_count": 1})
        self.assertEqual(settings["legs_mask"], 0x4)
        self.assertEqual(settings["joints_mask"], 0x6)
        self.assertEqual(settings["j23_coupled"], 1)

    def test_factory_start_exports_the_verified_modes(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = "/home/user/swing-leg-test"
        channel = Mock()
        transport = Mock()
        transport.open_session.return_value = channel
        robot._transport = Mock(return_value=transport)  # type: ignore[method-assign]

        with patch("controller.robot.threading.Thread") as thread:
            robot.start_factory_motion(
                "/home/user/swing-leg-test",
                [2],
                [1, 2, 3, 4],
                {"cycle_count": 1},
                "",
            )

        command = channel.exec_command.call_args.args[0]
        self.assertIn("CD1_POSITION_AMPLITUDE=0.250", command)
        self.assertIn("CD1_POSITION_FREQUENCY=0.100", command)
        self.assertIn("CD1_BODY_KP=400", command)
        self.assertIn("CD1_BODY_KD=20", command)
        self.assertIn("CD1_J23_KP=800", command)
        self.assertIn("CD1_J23_KD=40", command)
        self.assertIn("CD1_WHEEL_SPEED=2.000", command)
        self.assertIn("CD1_WHEEL_KD=100", command)
        self.assertIn("CD1_WHEEL_ALTERNATE=1", command)
        self.assertIn("CD1_LIMIT_BOUNCE=1", command)
        self.assertIn("CD1_LIMIT_SPEED=0.550", command)
        self.assertIn("CD1_J1_LIMIT_SPEED=0.500", command)
        self.assertIn("CD1_J1_LIMIT_MAX_TRAVEL=1.500", command)
        self.assertIn("CD1_J23_LIMIT_MAX_TRAVEL=2.500", command)
        self.assertIn("CD1_LIMIT_ARM_DELAY=0.000", command)
        self.assertIn("CD1_LIMIT_APPROACH_SECONDS=30.000", command)
        self.assertIn("CD1_START_REVERSE=0", command)
        self.assertIn("CD1_J1_ONE_SIDED=0", command)
        self.assertIn("CD1_POSITION_CENTER_SHIFT=0.000", command)
        self.assertIn("CD1_USE_FACTORY_TRAJECTORY=0", command)
        self.assertIn("CD1_USE_FACTORY_J23=0", command)
        self.assertIn("CD1_J23_RETURN_ON_STALL=1", command)
        thread.return_value.start.assert_called_once_with()

    def test_deployed_isolator_recovers_a_stalled_j23_leg_to_center(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("CD1_J23_RETURN_ON_STALL", source)
        self.assertIn("J23_RECOVERY", source)
        self.assertIn("action=return_center_hold", source)
        self.assertIn("limit_bounce || use_factory_trajectory || use_factory_j23", source)

    def test_vendor_home_can_hold_the_companion_joint_for_single_axis_tests(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("CD1_HOLD_COMPANION_JOINT", source)
        self.assertIn("VENDOR_HOME_COMPANION_HOLD", source)
        self.assertIn("VENDOR_HOME_FEEDBACK", source)
        self.assertIn("CD1_FACTORY_J23_REVERSE", source)

    def test_deployed_isolator_accepts_the_sniffer_feedback_frame_shape(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        inspect = source[
            source.index("void inspect_feedback"):
            source.index("void feedback_listener")
        ]
        self.assertIn("size < kMinimumFeedbackFrameSize", inspect)
        self.assertIn("read_u16(frame + 20) < kFeedbackDataSize", inspect)
        self.assertIn("byte_sum(frame + kFeedbackDataOffset, data_size)", inspect)
        self.assertNotIn("size != kFeedbackFrameSize", inspect)

    def test_limit_scan_uses_position_ramp_and_a_software_travel_cap(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        limit_branch = source[
            source.index("} else if (limit_bounce)"):
            source.index("} else if (joint == 1)")
        ]
        self.assertIn("CD1_J1_LIMIT_MAX_TRAVEL", source)
        self.assertIn("CD1_J23_LIMIT_MAX_TRAVEL", source)
        self.assertIn("requested_position", limit_branch)
        self.assertIn("selected.control = 4;", limit_branch)
        self.assertIn("reason=software_travel_cap", limit_branch)
        self.assertIn("LIMIT_SCAN_RETURN", limit_branch)
        self.assertIn("action=passive", limit_branch)
        self.assertNotIn("action=return_center_hold", limit_branch)
        self.assertIn("LIMIT_SCAN_ARMING", source)
        self.assertIn("CD1_LIMIT_ARM_DELAY", source)

    def test_deployed_isolator_enforces_wheel_control_60(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        wheel_branch = source[source.index("if (joint == 4)"):source.index("} else if (limit_bounce)")]
        self.assertIn("selected.kp = 0;", wheel_branch)
        self.assertIn("selected.kd = static_cast<std::int16_t>(wheel_kd);", wheel_branch)
        self.assertIn("selected.control = 60;", wheel_branch)

    def test_deployed_isolator_flips_j1_on_legs_1_3_and_4(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        direction_function = source[
            source.index("int joint1_direction"):
            source.index("std::size_t primary_selected_index")
        ]
        self.assertIn("{-1, 1, -1, -1}", direction_function)
        j1_branch = source[
            source.index("} else if (joint == 1)"):
            source.index("selected.torque = 0.0F;", source.index("} else if (joint == 1)"))
        ]
        self.assertIn("joint1_direction(index)", j1_branch)
        self.assertIn("direction * 0.5 * amplitude", j1_branch)
        self.assertIn("direction * kPi * frequency", j1_branch)

    def test_prepare_controller_cleans_stale_server_before_deploy(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(return_value=(0, "ready"))  # type: ignore[method-assign]
        robot.deploy_sdk_program = Mock()  # type: ignore[method-assign]
        robot.ensure_sdk_controller = Mock()  # type: ignore[method-assign]
        payload = Path("cd1_joint_motion_test.txt")
        robot.prepare_sdk_controller(payload, "/home/user/swing-leg-test")
        cleanup_script = robot._run.call_args.args[0]  # type: ignore[union-attr]
        self.assertIn("pgrep -f", cleanup_script)
        self.assertIn("cd1_joint_motion_test.txt --server", cleanup_script)
        robot.deploy_sdk_program.assert_called_once_with(  # type: ignore[union-attr]
            payload, "/home/user/swing-leg-test"
        )
        robot.ensure_sdk_controller.assert_called_once_with(  # type: ignore[union-attr]
            "/home/user/swing-leg-test"
        )

    def test_preflight_waits_for_one_complete_10hz_feedback_frame(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(  # type: ignore[method-assign]
            side_effect=[
                (0, "aarch64"),
                (0, "ready"),
                (0, "drdds/srv/StdSrvInt32"),
                (0, "drdds/srv/StdSrvInt32"),
                (0, "ready topic=/JOINTS_DATA_10HZ joints=16"),
                (0, "ready"),
            ]
        )
        checks = robot.preflight()
        self.assertTrue(all(item["ok"] for item in checks))
        feedback_script = robot._run.call_args_list[4].args[0]  # type: ignore[union-attr]
        self.assertIn("timeout 8 ros2 topic echo /JOINTS_DATA_10HZ --once", feedback_script)
        self.assertIn('test "$count" -eq 16', feedback_script)


if __name__ == "__main__":
    unittest.main()
