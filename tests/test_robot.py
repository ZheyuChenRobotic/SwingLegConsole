from __future__ import annotations

import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from controller.robot import (
    CD1_REQUIRED_SERVICES,
    CD1_RESTORE_SERVICES,
    CD1_STOP_SERVICES,
    REMOTE_PERSISTENT_WRITES_ENABLED,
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

    def test_legacy_robot_file_staging_is_hard_disabled(self) -> None:
        self.assertFalse(REMOTE_PERSISTENT_WRITES_ENABLED)
        robot = RobotConnection(Path("unused-known-hosts"))
        with self.assertRaisesRegex(RobotError, "persistent files are read-only"):
            robot.deploy(Path("missing.zip"), "/home/user/swing-leg-test", {})
        with self.assertRaisesRegex(RobotError, "persistent files are read-only"):
            robot.deploy_sdk_program(Path("missing.txt"), "/home/user/swing-leg-test")
        with self.assertRaisesRegex(RobotError, "persistent files are read-only"):
            robot.prepare_sdk_controller(Path("missing.txt"), "/home/user/swing-leg-test")
        with self.assertRaisesRegex(RobotError, "persistent files are read-only"):
            robot.prepare_direct_cycle_controller(
                Path("missing-base.cpp"),
                Path("missing-cycle.cpp"),
                "/home/user/swing-leg-test",
            )
        with self.assertRaisesRegex(RobotError, "persistent files are read-only"):
            robot.prepare_factory_isolator_controller(
                Path("missing.zip"),
                Path("missing-isolator.cpp"),
                Path("missing-sniffer.cpp"),
                "/home/user/swing-leg-test",
            )

    def test_factory_sender_requires_its_own_live_verification_on_a_connected_robot(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        transport = Mock()
        transport.is_active.return_value = True
        client = Mock()
        client.get_transport.return_value = transport
        robot._client = client
        robot._compatibility_profile = SimpleNamespace(
            motion_allowed=True,
            selected_motion_route="factory_ecan_isolator",
            block_reason="",
        )
        robot._deployed_dir = "/home/user/swing-leg-test"
        with self.assertRaisesRegex(RobotError, "live-verification"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test", [1], [1], {}, ""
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
        self.assertEqual(settings["frequency"], 0.05)
        self.assertEqual(settings["joint1_kp"], 1000)
        self.assertEqual(settings["joint1_kd"], 50)
        self.assertEqual(settings["joint23_kp"], 1000)
        self.assertEqual(settings["joint23_kd"], 50)
        self.assertEqual(settings["wheel_control"], 4)
        self.assertEqual(settings["wheel_speed"], 0.10)
        self.assertEqual(settings["wheel_kd"], 100)
        self.assertEqual(settings["wheel_sync_enabled"], 1)
        self.assertEqual(
            [settings[f"wheel_kd_leg{leg}"] for leg in range(1, 5)],
            [300, 300, 60, 60],
        )
        self.assertEqual(settings["wheel_alternate"], 1)
        self.assertEqual(settings["wheel_position_servo_enabled"], 1)
        self.assertEqual(
            [settings[f"wheel_position_kp_leg{leg}"] for leg in range(1, 5)],
            [40, 40, 10, 10],
        )
        self.assertEqual(settings["wheel_position_kd"], 2)
        self.assertEqual(settings["wheel_position_max_error"], 0.010)

        self.assertEqual(settings["wheel_position_overspeed"], 0.75)
        self.assertEqual(settings["j1_one_sided"], 1)
        self.assertEqual(settings["limit_bounce"], 0)
        self.assertEqual(settings["limit_speed"], 0.55)
        self.assertEqual(settings["joint1_limit_speed"], 0.50)
        self.assertEqual(settings["joint1_limit_max_travel"], 1.50)
        self.assertEqual(settings["joint23_limit_max_travel"], 2.50)
        self.assertEqual(settings["limit_arm_delay"], 0.0)
        self.assertEqual(settings["use_factory_trajectory"], 0)
        self.assertEqual(settings["use_factory_j23"], 1)
        self.assertEqual(settings["j23_return_on_stall"], 1)
        self.assertEqual(settings["target_joint"], 3)
        self.assertEqual(settings["hold_selected_leg_companions"], 0)
        self.assertEqual(settings["torque_guard"], 1)
        self.assertEqual(settings["torque_guard_soft_samples"], 2)

    def test_factory_settings_preserve_visible_minimum_j4_plan_speed(self) -> None:
        settings = build_factory_motion_settings([1], [4], {"wheel_speed": 0.01})
        self.assertEqual(settings["wheel_speed"], 0.01)

    def test_factory_motion_adds_a_held_j2_beneath_a_j3_only_request(self) -> None:
        settings = build_factory_motion_settings([1], [3], {"cycle_count": 1})
        self.assertEqual(settings["legs_mask"], 0x1)
        self.assertEqual(settings["joints_mask"], 0x6)
        self.assertEqual(settings["target_joint"], 3)
        self.assertEqual(settings["hold_selected_leg_companions"], 1)
        self.assertEqual(settings["joint23_kp"], 1000)
        self.assertEqual(settings["joint23_kd"], 50)
        self.assertEqual(settings["seconds"], 20.0)
        self.assertEqual(settings["amplitude"], 0.50)
        self.assertEqual(settings["frequency"], 0.10)
        self.assertEqual(settings["start_reverse"], 1)
        self.assertEqual(settings["trajectory_blend_seconds"], 0.0)
        self.assertEqual(settings["torque_guard_soft_nm"], 14.0)
        self.assertEqual(settings["torque_guard_hard_nm"], 20.0)

    def test_factory_motion_leg1_j3_never_shortens_the_verified_run(self) -> None:
        settings = build_factory_motion_settings(
            [1], [3], {"motion_seconds": 4, "swing_freq": 0.02}
        )
        self.assertEqual(settings["seconds"], 20.0)
        self.assertEqual(settings["frequency"], 0.10)

    def test_factory_motion_uses_early_guard_for_leg3_combination(self) -> None:
        calibration = {"leg3_calibration_complete": True}
        for joint in (1, 2, 3):
            calibration.update(
                {
                    f"leg3_j{joint}_safe_actual_min": -0.50,
                    f"leg3_j{joint}_safe_actual_max": 0.50,
                    f"leg3_j{joint}_safe_command_min": -0.40,
                    f"leg3_j{joint}_safe_command_max": 0.40,
                }
            )
        settings = build_factory_motion_settings(
            [3],
            [1, 2, 3],
            {"swing_freq": 0.05, "motion_seconds": 12, **calibration},
        )
        self.assertEqual(settings["legs_mask"], 0x4)
        self.assertEqual(settings["joints_mask"], 0x7)
        self.assertEqual(settings["joint1_kp"], 1000)
        self.assertEqual(settings["joint1_kd"], 50)
        self.assertEqual(settings["joint23_kp"], 1000)
        self.assertEqual(settings["joint23_kd"], 50)
        self.assertEqual(settings["frequency"], 0.05)
        self.assertEqual(settings["amplitude"], 0.10)
        self.assertEqual(settings["trajectory_blend_seconds"], 5.0)
        self.assertEqual(settings["factory_j23_range_scale"], 0.10)
        self.assertEqual(settings["torque_guard_arm_seconds"], 0.0)
        self.assertEqual(settings["torque_guard_soft_nm"], 8.0)
        self.assertEqual(settings["torque_guard_hard_nm"], 14.0)
        self.assertEqual(settings["torque_guard_backoff_speed"], 0.06)
        self.assertEqual(settings["torque_guard_backoff_distance"], 0.04)
        self.assertEqual(settings["calibrated_safe_ranges"], 1)
        self.assertEqual(settings["j2_safe_actual_min"], -0.50)
        self.assertEqual(settings["j3_safe_command_max"], 0.40)

    def test_factory_motion_rejects_uncalibrated_leg3_combination(self) -> None:
        with self.assertRaisesRegex(RobotError, "逐轴完成双侧校准"):
            build_factory_motion_settings(
                [3], [1, 2, 3], {"swing_freq": 0.05, "motion_seconds": 12}
            )

    def test_factory_motion_rejects_a_collapsed_leg3_safe_range(self) -> None:
        calibration = {"leg3_calibration_complete": True}
        for joint in (1, 2, 3):
            calibration.update(
                {
                    f"leg3_j{joint}_safe_actual_min": -0.50,
                    f"leg3_j{joint}_safe_actual_max": 0.50,
                    f"leg3_j{joint}_safe_command_min": -0.40,
                    f"leg3_j{joint}_safe_command_max": 0.40,
                }
            )
        calibration["leg3_j2_safe_actual_max"] = -0.48
        with self.assertRaisesRegex(RobotError, "J2实际安全区宽度不足"):
            build_factory_motion_settings([3], [1, 2, 3], calibration)

    def test_factory_motion_keeps_joint_two_separate_while_mapping_is_pending(self) -> None:
        settings = build_factory_motion_settings([3], [2], {"cycle_count": 1})
        self.assertEqual(settings["legs_mask"], 0x4)
        self.assertEqual(settings["joints_mask"], 0x2)
        self.assertEqual(settings["j23_coupled"], 0)

    def test_single_wheel_keeps_the_requested_speed_and_uniform_effort(self) -> None:
        settings = build_factory_motion_settings(
            [2], [4], {"wheel_speed": 1.25, "cycle_count": 1}
        )
        self.assertEqual(settings["wheel_speed"], 1.25)
        self.assertEqual(settings["wheel_sync_enabled"], 0)

    def test_factory_start_uses_the_live_verified_isolated_j1_profile(self) -> None:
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
                [1],
                {"cycle_count": 1, "motion_seconds": 8.0},
                "",
            )

        command = channel.exec_command.call_args.args[0]
        self.assertIn("LD_PRELOAD=/home/user/swing-leg-test/libcd1_factory_joint_isolator.so", command)
        self.assertIn("CD1_LEGS_MASK=2", command)
        self.assertIn("CD1_JOINTS_MASK=1", command)
        self.assertIn("CD1_POSITION_AMPLITUDE=0.250", command)
        self.assertIn("CD1_BODY_KP=1000", command)
        self.assertIn("CD1_BODY_KD=50", command)
        self.assertIn("CD1_BODY_TORQUE_FF=0", command)
        self.assertIn("CD1_J1_ONE_SIDED=1", command)
        self.assertIn("CD1_LIMIT_BOUNCE=0", command)
        self.assertIn("MOTION_LOCK_REFUSED", command)
        self.assertIn("RESOURCE_GUARD_REFUSED", command)
        self.assertIn("/dev/shm/cd1_joint_feedback_v1", command)
        self.assertIn("CD1_REQUIRE_EXCLUSIVE_GATE=1", command)
        self.assertIn("CD1_REPLAY_HANDSHAKE_AFTER_GATE=1", command)
        self.assertIn("CD1_RAW_FEEDBACK_FALLBACK=1", command)
        self.assertIn("CD1_FEEDBACK_READY_TIMEOUT=8", command)
        self.assertIn("systemctl stop motion_master.service", command)
        self.assertIn(
            "EXCLUSIVE_CONTROL_READY motion_master=stopped",
            command,
        )
        self.assertIn(
            "EXCLUSIVE_CONTROL_RESTORED motion_master=started",
            command,
        )
        self.assertIn("NO_DEPLOY_RUNTIME_CLEAN", command)
        self.assertIn("persistent_write=0", command)
        self.assertNotIn("sed -i", command)
        self.assertNotIn(".factory_feedback.log", command)
        self.assertNotIn("kill -STOP", command)
        thread.return_value.start.assert_called_once_with()

    def test_existing_factory_selection_is_read_only_and_exact(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(  # type: ignore[method-assign]
            return_value=(
                0,
                "EXISTING_FACTORY_READY dir=/home/user/swing-leg-test "
                "persistent_write=0",
            )
        )

        result = robot.select_existing_factory_controller(
            "/home/user/swing-leg-test"
        )

        script = robot._run.call_args.args[0]  # type: ignore[union-attr]
        self.assertEqual(
            robot._deployed_dir,
            "/home/user/swing-leg-test",
        )
        self.assertIn("sha256sum", script)
        self.assertIn("enable_legs_mask=0x1", script)
        self.assertEqual(
            result["remote_dir"],
            "/home/user/swing-leg-test",
        )
        for forbidden in ("sed -i", "sftp", "mkdir", "rm -f", "mv -f"):
            self.assertNotIn(forbidden, script)

    def test_existing_factory_selection_rejects_a_changed_robot(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(return_value=(1, "hash mismatch"))  # type: ignore[method-assign]

        with self.assertRaisesRegex(RobotError, "只读原则"):
            robot.select_existing_factory_controller(
                "/home/user/swing-leg-test"
            )

        self.assertEqual(robot._deployed_dir, "")

    def test_factory_start_blocks_joint_two_until_mapping_is_repaired(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = "/home/user/swing-leg-test"
        with self.assertRaisesRegex(RobotError, "J2.*正在修复"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test",
                [1],
                [2],
                {"motion_seconds": 8.0},
                "",
            )

    def test_factory_start_accepts_verified_joint_three_and_wheel_profiles(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = "/home/user/swing-leg-test"
        channel = Mock()
        transport = Mock()
        transport.open_session.return_value = channel
        robot._transport = Mock(return_value=transport)  # type: ignore[method-assign]

        with patch("controller.robot.threading.Thread"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test",
                [1],
                [3, 4],
                {"motion_seconds": 12.0},
                "",
            )

        command = channel.exec_command.call_args.args[0]
        self.assertIn("CD1_JOINTS_MASK=14", command)
        self.assertIn("CD1_TARGET_JOINT=3", command)
        self.assertIn("CD1_HOLD_SELECTED_LEG_COMPANIONS=1", command)
        self.assertIn("CD1_USE_FACTORY_J23=1", command)
        self.assertIn("CD1_J23_KP=1000", command)
        self.assertIn("CD1_J23_KD=50", command)
        self.assertIn("CD1_TORQUE_GUARD_SOFT_NM=8.000", command)
        self.assertIn("CD1_TORQUE_GUARD_HARD_NM=14.000", command)
        self.assertIn("CD1_TORQUE_GUARD_SOFT_SAMPLES=2", command)
        self.assertIn("CD1_WHEEL_SPEED=0.100", command)
        self.assertIn("CD1_WHEEL_KD=100", command)
        self.assertIn("CD1_WHEEL_SYNC=0", command)
        self.assertIn("CD1_WHEEL_KD_LEG1=300", command)
        self.assertIn("CD1_WHEEL_KD_LEG4=60", command)
        self.assertIn("CD1_WHEEL_POSITION_SERVO=1", command)

    def test_factory_start_forwards_all_leg3_calibrated_safe_ranges(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = "/home/user/swing-leg-test"
        channel = Mock()
        transport = Mock()
        transport.open_session.return_value = channel
        robot._transport = Mock(return_value=transport)  # type: ignore[method-assign]
        calibration = {"leg3_calibration_complete": True}
        for joint in (1, 2, 3):
            calibration.update(
                {
                    f"leg3_j{joint}_safe_actual_min": -0.10 * joint,
                    f"leg3_j{joint}_safe_actual_max": 0.10 * joint,
                    f"leg3_j{joint}_safe_command_min": -0.20 * joint,
                    f"leg3_j{joint}_safe_command_max": 0.20 * joint,
                }
            )

        with patch("controller.robot.threading.Thread"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test",
                [3],
                [1, 2, 3],
                {"motion_seconds": 8.0, **calibration},
                "",
            )

        command = channel.exec_command.call_args.args[0]
        self.assertIn("CD1_LEGS_MASK=4", command)
        self.assertIn("CD1_JOINTS_MASK=7", command)
        self.assertIn("CD1_CALIBRATED_SAFE_RANGES=1", command)
        self.assertIn("CD1_J1_SAFE_ACTUAL_MIN=-0.100000", command)
        self.assertIn("CD1_J2_SAFE_COMMAND_MAX=0.400000", command)
        self.assertIn("CD1_J3_SAFE_ACTUAL_MAX=0.300000", command)
        self.assertIn("CD1_J3_SAFE_COMMAND_MIN=-0.600000", command)

    def test_factory_start_enables_same_speed_multi_wheel_profile(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = "/home/user/swing-leg-test"
        channel = Mock()
        transport = Mock()
        transport.open_session.return_value = channel
        robot._transport = Mock(return_value=transport)  # type: ignore[method-assign]

        with patch("controller.robot.threading.Thread"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test",
                [1, 2, 3, 4],
                [4],
                {"motion_seconds": 8.0, "wheel_speed": 2.0},
                "",
            )

        command = channel.exec_command.call_args.args[0]
        self.assertIn("CD1_LEGS_MASK=15", command)
        self.assertIn("CD1_JOINTS_MASK=8", command)
        self.assertIn("CD1_WHEEL_SPEED=2.000", command)
        self.assertIn("CD1_WHEEL_SYNC=1", command)
        self.assertIn("CD1_WHEEL_KD_LEG1=300", command)
        self.assertIn("CD1_WHEEL_KD_LEG2=300", command)
        self.assertIn("CD1_WHEEL_KD_LEG3=60", command)
        self.assertIn("CD1_WHEEL_KD_LEG4=60", command)
        self.assertIn("CD1_WHEEL_POSITION_SERVO=1", command)

    def test_factory_start_can_enable_feedback_limited_wheel_position_servo(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = "/home/user/swing-leg-test"
        channel = Mock()
        transport = Mock()
        transport.open_session.return_value = channel
        robot._transport = Mock(return_value=transport)  # type: ignore[method-assign]

        with patch("controller.robot.threading.Thread"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test",
                [1, 2, 3, 4],
                [4],
                {
                    "motion_seconds": 4.0,
                    "wheel_speed": 0.10,
                    "wheel_position_servo_enabled": True,
                },
                "",
            )

        command = channel.exec_command.call_args.args[0]
        self.assertIn("CD1_WHEEL_POSITION_SERVO=1", command)
        self.assertIn("CD1_WHEEL_POSITION_KP_LEG1=40", command)
        self.assertIn("CD1_WHEEL_POSITION_KP_LEG4=10", command)
        self.assertIn("CD1_WHEEL_POSITION_MAX_ERROR=0.0100", command)
        self.assertIn("CD1_WHEEL_POSITION_OVERSPEED=0.750", command)

    def test_deployed_isolator_recovers_a_stalled_j23_leg_to_center(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("CD1_J23_RETURN_ON_STALL", source)
        self.assertIn("J23_RECOVERY", source)
        self.assertIn("action=return_center_hold", source)
        listener_gate = source[
            source.index("// Start before the vendor's initialization frames"):
            source.index("// Leave the vendor's three initialization frames")
        ]
        self.assertIn("use_factory_j23", listener_gate)
        self.assertIn("start_feedback_listener();", listener_gate)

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
        duplicate_path = inspect[
            inspect.index("const bool duplicate_frame"):
            inspect.index("std::uint32_t valid_bits")
        ]
        self.assertIn("++duplicate_feedback_frames", duplicate_path)
        self.assertNotIn("return;", duplicate_path)
        self.assertIn("feedback_generations[index].fetch_add", inspect)
        listener = source[
            source.index("void feedback_listener"):
            source.index("void start_feedback_listener")
        ]
        self.assertIn("kVendorReceiveFlags", listener)
        self.assertIn("0x80000000", listener)
        self.assertNotIn("::bind(", listener)
        self.assertIn("mode=unbound_vendor_flags", listener)
        self.assertIn("ISOLATOR_FEEDBACK_STREAM_ACTIVE", listener)
        shared_listener = source[
            source.index("void shared_feedback_listener"):
            source.index("void start_feedback_listener")
        ]
        self.assertIn("/dev/shm/cd1_joint_feedback_v1", source)
        self.assertIn("__atomic_load_n", shared_listener)
        self.assertIn("ISOLATOR_FEEDBACK_SHARED_ACTIVE", shared_listener)
        self.assertIn("inspect_feedback(", shared_listener)
        starter = source[
            source.index("void start_feedback_listener"):
            source.index("void make_passive")
        ]
        self.assertIn("std::thread(shared_feedback_listener)", starter)
        self.assertIn("CD1_RAW_FEEDBACK_FALLBACK", starter)

    def test_feedback_publisher_is_single_owner_and_shared_memory_backed(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_direct_controller.cpp"
        ).read_text(encoding="utf-8")
        publisher = source[
            source.index("class SharedFeedbackPublisher"):
            source.index("void request_stop")
        ]
        self.assertIn("/dev/shm/cd1_joint_feedback_v1", source)
        self.assertIn("LOCK_EX | LOCK_NB", publisher)
        self.assertIn("MAP_SHARED", publisher)
        self.assertIn("__atomic_store_n", publisher)
        sniff = source[
            source.index("int sniff_main"):
            source.index("struct MotionOptions")
        ]
        self.assertIn("SharedFeedbackPublisher publisher", sniff)
        self.assertIn("publisher.publish(frame)", sniff)

    def test_feedback_wait_is_rate_limited_and_fails_closed_quickly(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("CD1_FEEDBACK_READY_TIMEOUT", source)
        self.assertIn("ISOLATOR_FEEDBACK_READY_TIMEOUT", source)
        self.assertIn("action=passive_interrupt", source)
        self.assertIn("next_feedback_wait_log = now + 5.0", source)
        self.assertIn("::raise(SIGINT)", source)

    def test_torque_guard_can_arm_on_the_first_fresh_feedback_frame(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn(
            'env_number("CD1_TORQUE_GUARD_ARM_SECONDS", 0.10, 0.0, 5.0)',
            source,
        )

    def test_deployed_isolator_holds_only_the_j2_j3_coupled_companion(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("is_coupled_companion", source)
        self.assertIn("primary_joint == 2 && joint == 3", source)
        self.assertIn("primary_joint == 3 && joint == 2", source)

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

    def test_limit_scan_does_not_wait_for_a_held_coupled_companion(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        completion = source[
            source.index("if (limit_bounce) {", source.index("TORQUE_LIMIT_RELEASED")):
            source.index("std::fprintf(", source.index("if (limit_bounce) {", source.index("TORQUE_LIMIT_RELEASED")))
        ]
        self.assertIn("is_held_coupled_companion", completion)
        self.assertIn("primary_joint == 2 && joint == 3", completion)
        self.assertIn("primary_joint == 3 && joint == 2", completion)
        self.assertIn("if (is_held_coupled_companion)", completion)
        self.assertIn("continue;", completion)

    def test_limit_scan_allows_only_one_target_with_optional_j23_hold(
        self,
    ) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        validity = source[
            source.index("static const bool limit_scan_selection_valid"):
            source.index("static const int body_kp")
        ]
        self.assertIn("(legs & (legs - 1)) == 0", validity)
        self.assertIn(
            "joints == 0x1 || joints == 0x2 || joints == 0x4",
            validity,
        )
        self.assertIn("one_target_with_held_companion", validity)
        self.assertIn("joints == 0x6", validity)
        self.assertIn("primary_joint == 2 || primary_joint == 3", validity)
        self.assertIn("LIMIT_SCAN_SELECTION_INVALID", source)
        self.assertIn("required=one_leg_one_moving_target", source)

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

    def test_deployed_isolator_starts_leg_three_away_from_negative_stop(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        direction_function = source[
            source.index("int joint1_direction"):
            source.index("std::size_t primary_selected_index")
        ]
        self.assertIn("{-1, 1, 1, -1}", direction_function)
        j1_branch = source[
            source.index("} else if (joint == 1)"):
            source.index("selected.torque = 0.0F;", source.index("} else if (joint == 1)"))
        ]
        self.assertIn("joint1_direction(index)", j1_branch)
        self.assertIn("direction * 0.5 * amplitude", j1_branch)
        self.assertIn("direction * kPi * frequency", j1_branch)

    def test_deployed_isolator_reverses_and_unloads_on_high_torque(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("CD1_TORQUE_GUARD_SOFT_NM", source)
        self.assertIn("CD1_TORQUE_GUARD_HARD_NM", source)
        self.assertIn("feedback_j1_vendor_j23", source)
        self.assertIn("TORQUE_LIMIT_CONTACT", source)
        self.assertIn("TORQUE_LIMIT_BACKOFF", source)
        self.assertIn("TORQUE_LIMIT_RELEASED", source)
        self.assertIn("action=same_cycle_reverse_backoff", source)
        self.assertIn("reason=torque_guard", source)
        self.assertIn("CD1_FACTORY_J23_RANGE_SCALE", source)

    def test_deployed_isolator_clamps_and_reverses_at_calibrated_safe_range(
        self,
    ) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        for required in (
            "CD1_CALIBRATED_SAFE_RANGES",
            "CD1_J1_SAFE_ACTUAL_MIN",
            "CD1_J2_SAFE_COMMAND_MAX",
            "CD1_J3_SAFE_COMMAND_MIN",
            "CALIBRATED_SAFE_RANGE_INVALID",
            "CALIBRATED_COMMAND_CLAMP",
            "CALIBRATED_SAFE_CONTACT",
            "trigger_source=%s",
            '? "calibrated_safe_boundary"',
            "contact_actual_positions",
            "contact_command_positions",
            "action=same_cycle_return_to_midpoint",
        ):
            self.assertIn(required, source)
        immediate_backoff = (
            "torque_guard_backoff_speed *\n"
            "                        std::max(0.005, backoff_elapsed)"
        )
        self.assertIn(immediate_backoff, source)

    def test_prepare_controller_is_locked_before_it_can_clean_or_deploy(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(return_value=(0, "ready"))  # type: ignore[method-assign]
        robot.deploy_sdk_program = Mock()  # type: ignore[method-assign]
        robot.ensure_sdk_controller = Mock()  # type: ignore[method-assign]
        payload = Path("cd1_joint_motion_test.txt")
        with self.assertRaisesRegex(RobotError, "persistent files are read-only"):
            robot.prepare_sdk_controller(payload, "/home/user/swing-leg-test")
        robot._run.assert_not_called()  # type: ignore[union-attr]
        robot.deploy_sdk_program.assert_not_called()  # type: ignore[union-attr]
        robot.ensure_sdk_controller.assert_not_called()  # type: ignore[union-attr]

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
