from __future__ import annotations

import inspect
import unittest
import re
import shlex
import shutil
import subprocess
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from controller.robot import (
    CD1_EXISTING_FACTORY_HASHES,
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
from controller.reference_runtime import (
    DebugTraceRecorder,
    create_fatigue_plan,
    create_limit_probe_plan,
    create_reference_segment_contracts,
    create_wheel_low_speed_plan,
)


class RemotePathTests(unittest.TestCase):
    def test_formal_log_sink_receives_every_line_beyond_preview_limit(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        durable: list[str] = []
        robot.set_log_sink(durable.append)

        for index in range(10_000):
            robot._append_log(f"line-{index}")

        _sequence, preview = robot.logs_after(0)
        self.assertEqual(len(preview), 4000)
        self.assertEqual(len(durable), 10_000)
        self.assertEqual(durable[0], "line-0")
        self.assertEqual(durable[-1], "line-9999")

    def test_telemetry_is_lossless_until_explicitly_discarded(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        for index in range(10_000):
            robot._append_telemetry(f"CD1_TEMPERATURE_V1 sample={index}")

        sequence, rows = robot.telemetry_after(0)
        self.assertEqual(sequence, 10_000)
        self.assertEqual(len(rows), 10_000)
        robot.discard_telemetry_through(sequence)
        self.assertEqual(robot.telemetry_after(sequence), (sequence, []))

    def test_limit_reversal_budget_is_scoped_to_one_fatigue_segment(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        plan = robot.build_reference_limit_probe_plan(
            [1],
            [1],
            {
                "cycle_count": 200_000,
                "fatigue_segment_cycles": 20,
            },
        )

        self.assertEqual(plan.maximum_reverse_cycles, 40)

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

    def test_reference_cleanup_stops_feedback_owner_before_service_restore(self) -> None:
        source = inspect.getsource(RobotConnection.start_factory_motion)
        sniffer_stop = source.index('"kill -INT \\"$sniff_pid\\"')
        service_restore = source.index(
            '"if systemctl start motion_master.service',
            sniffer_stop,
        )
        cleanup_slice = source[sniffer_stop:service_restore]

        self.assertIn('shlex.quote(runtime_feedback)', cleanup_slice)
        self.assertIn('shlex.quote(hold_reference)', cleanup_slice)
        self.assertLess(sniffer_stop, service_restore)

    def test_legacy_robot_file_staging_is_hard_disabled(self) -> None:
        self.assertFalse(REMOTE_PERSISTENT_WRITES_ENABLED)
        robot = RobotConnection(Path("unused-known-hosts"))
        with self.assertRaisesRegex(RobotError, "找不到厂家 ZIP 包"):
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

    def test_legacy_motion_entry_points_are_hard_disabled_before_remote_io(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(  # type: ignore[method-assign]
            side_effect=AssertionError("remote command must not be opened")
        )
        with self.assertRaisesRegex(RobotError, "official_global_sdk"):
            robot.ensure_sdk_controller("/home/user/swing-leg-test")
        with self.assertRaisesRegex(RobotError, "official_global_sdk"):
            robot.start_sdk_motion(
                "/home/user/swing-leg-test", [1], [1], {}
            )
        with self.assertRaisesRegex(RobotError, "direct_cycle route"):
            robot.start_direct_cycle_motion(
                "/home/user/swing-leg-test", [1], [1], {}, ""
            )
        with self.assertRaisesRegex(RobotError, "legacy vendor start"):
            robot.start(
                "/home/user/swing-leg-test", "", "unused", 8.0
            )
        robot._run.assert_not_called()  # type: ignore[union-attr]

    def test_disconnect_refuses_to_erase_reference_runtime_ownership(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        client = Mock()
        channel = Mock()
        robot._client = client
        robot._reference_runtime_running = True
        robot._run_channel = channel
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.0123456789abcdef0123456789abcdef.cancel"
        )

        with self.assertRaisesRegex(RobotError, "route-owned stop"):
            robot.disconnect()

        self.assertIs(robot._client, client)
        self.assertIs(robot._run_channel, channel)
        self.assertTrue(robot._reference_runtime_running)
        self.assertTrue(robot._factory_reference_cancel_path)
        client.close.assert_not_called()
        channel.close.assert_not_called()

    def test_disconnect_refuses_during_between_segment_lock_ownership(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        client = Mock()
        robot._client = client
        robot._factory_motion_lock_acquired.set()

        with self.assertRaisesRegex(RobotError, "acknowledged cleanup"):
            robot.disconnect()

        self.assertIs(robot._client, client)
        self.assertTrue(robot._factory_motion_lock_acquired.is_set())
        client.close.assert_not_called()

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
            generated_at=datetime.now(timezone.utc).isoformat(),
            route=lambda _name: SimpleNamespace(
                status="supported", verified_operations=()
            ),
        )
        robot._deployed_dir = "/home/user/swing-leg-test"
        with self.assertRaisesRegex(RobotError, "live-verification"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test", [1], [1], {}, ""
            )

    def test_public_factory_start_rejects_reference_parameter_bypass(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = "/home/user/swing-leg-test"
        with self.assertRaisesRegex(RobotError, "supervised adapter"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test",
                [1],
                [1],
                {"_reference_segment_seconds": 300.0},
                "",
            )
        self.assertFalse(robot.running)

    def test_countdown_is_not_the_motion_start_marker(self) -> None:
        self.assertFalse(_is_motion_start_marker("5s 后测试开始... 请远离机器人！！！"))
        self.assertFalse(_is_motion_start_marker("1s 后测试开始... 请远离机器人！！！"))
        self.assertTrue(_is_motion_start_marker("测试开始！！！"))
        reader_source = inspect.getsource(RobotConnection._read_vendor_output)
        countdown_block = reader_source[
            reader_source.index("if _COUNTDOWN_START_LINE.search(line):") :
            reader_source.index("if _is_motion_start_marker(line):")
        ]
        self.assertNotIn("_vendor_startup_event.set()", countdown_block)

    def test_vendor_motion_runs_until_real_terminal_ctrl_c(self) -> None:
        source = inspect.getsource(RobotConnection.start_vendor_motion)
        self.assertNotIn("timeout --signal=INT", source)
        self.assertIn(
            "stdbuf -oL -eL env LD_LIBRARY_PATH=/opt/robot/lib",
            source,
        )
        self.assertIn(
            "wait_for_event(self._vendor_startup_event, 12.0)",
            source,
        )
        self.assertIn("cancel_event is not None and cancel_event.is_set()", source)
        self.assertIn("源INI保持不变", source)
        self.assertIn('channel.get_pty(term="xterm"', source)
        self.assertNotIn("channel.shutdown_write()", source)

    def test_mxx5_leg_mask_and_all_joint_switches_are_written(self) -> None:
        source = inspect.getsource(RobotConnection.start_vendor_motion)
        self.assertIn("set_key enable_legs_mask 0x{legs_mask:X}", source)
        self.assertIn("for name, value in joint_switches.items()", source)
        self.assertIn("/tmp/cd1-runtime7.XXXXXX", source)

    def test_vendor_warning_is_logged_as_nonfatal(self) -> None:
        source = inspect.getsource(RobotConnection._read_vendor_output)
        self.assertIn("Failed to stop rl_deploy.service", source)
        self.assertIn("已知不影响厂家摆腿运行", source)

    def test_vendor_stop_is_the_gui_equivalent_of_ctrl_c(self) -> None:
        source = inspect.getsource(RobotConnection.stop_vendor_motion)
        self.assertIn('channel.sendall(b"\\x03")', source)
        self.assertNotIn("self._run(", source)
        self.assertNotIn("kill -INT", source)
        self.assertNotIn("kill -TERM", source)
        self.assertNotIn("kill -KILL", source)

    def test_vendor_start_has_no_remote_process_gate(self) -> None:
        source = inspect.getsource(RobotConnection.ensure_cd1_runtime_feedback)
        self.assertNotIn("_reclaim_stale_vendor_processes", source)
        self.assertNotIn("ACTIVE_VENDOR", source)
        self.assertNotIn("self._run(", source)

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
        self.assertEqual(settings["joint1_kp"], 80)
        self.assertEqual(settings["joint1_kd"], 4)
        self.assertEqual(settings["joint23_kp"], 80)
        self.assertEqual(settings["joint23_kd"], 4)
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

        self.assertEqual(settings["wheel_position_overspeed"], 0.15)
        self.assertEqual(settings["wheel_acceleration"], 0.03)
        self.assertEqual(settings["wheel_resistance_torque"], 2.0)
        self.assertEqual(settings["wheel_emergency_torque"], 4.0)
        self.assertEqual(settings["j1_one_sided"], 1)
        self.assertEqual(settings["limit_bounce"], 0)
        self.assertEqual(settings["limit_speed"], 0.05)
        self.assertEqual(settings["joint1_limit_speed"], 0.05)
        self.assertEqual(settings["joint1_limit_max_travel"], 0.25)
        self.assertEqual(settings["joint23_limit_max_travel"], 0.25)
        self.assertEqual(settings["limit_max_hits"], 20)
        self.assertEqual(settings["limit_torque_confirm_nm"], 3.0)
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
        self.assertEqual(settings["joint23_kp"], 80)
        self.assertEqual(settings["joint23_kd"], 4)
        self.assertEqual(settings["seconds"], 20.0)
        self.assertEqual(settings["amplitude"], 0.50)
        self.assertEqual(settings["frequency"], 0.10)
        self.assertEqual(settings["start_reverse"], 1)
        self.assertEqual(settings["trajectory_blend_seconds"], 0.0)
        self.assertEqual(settings["torque_guard_soft_nm"], 14.0)
        self.assertEqual(settings["torque_guard_hard_nm"], 20.0)

    def test_reference_j2_contract_maps_primary_hold_and_limit_settings_exactly(self) -> None:
        settings = build_factory_motion_settings(
            [2],
            [2, 3],
            {
                "_reference_primary_joint": 2,
                "_reference_hold_coupled_companion": True,
                "_reference_limit_bounce": True,
                "_reference_segment_seconds": 1234.0,
                "_reference_limit_backoff_seconds": 7.5,
                "_reference_limit_approach_seconds": 45.0,
                "_reference_limit_return_seconds": 50.0,
                "limit_speed": 0.04,
                "limit_acceleration": 0.01,
                "position_margin": 0.03,
            },
        )
        self.assertEqual(settings["legs_mask"], 0x2)
        self.assertEqual(settings["joints_mask"], 0x6)
        self.assertEqual(settings["target_joint"], 2)
        self.assertEqual(settings["hold_selected_leg_companions"], 1)
        self.assertEqual(settings["limit_bounce"], 1)
        self.assertEqual(settings["seconds"], 1234.0)
        self.assertEqual(settings["limit_speed"], 0.04)
        self.assertEqual(settings["limit_acceleration"], 0.01)
        self.assertEqual(settings["limit_backoff_distance"], 0.03)
        self.assertEqual(settings["limit_backoff_seconds"], 7.5)
        self.assertEqual(settings["limit_approach_seconds"], 45.0)
        self.assertEqual(settings["limit_return_seconds"], 50.0)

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
        self.assertEqual(settings["joint1_kp"], 80)
        self.assertEqual(settings["joint1_kd"], 4)
        self.assertEqual(settings["joint23_kp"], 80)
        self.assertEqual(settings["joint23_kd"], 4)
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
        self.assertIn("CD1_BODY_KP=80", command)
        self.assertIn("CD1_BODY_KD=4", command)
        self.assertIn("CD1_BODY_TORQUE_FF=0", command)
        self.assertIn("CD1_J1_ONE_SIDED=1", command)
        self.assertIn("CD1_LIMIT_BOUNCE=0", command)
        self.assertIn("install -m 0664 -o user -g user /dev/null", command)
        self.assertIn("exec 9< /run/lock/cd1-motion.lock", command)
        self.assertNotIn("exec 9<> /run/lock/cd1-motion.lock", command)
        self.assertIn("MOTION_LOCK_INVALID", command)
        self.assertIn("stat -c %g /run/lock/cd1-motion.lock", command)
        self.assertIn("stat -c %a /run/lock/cd1-motion.lock", command)
        self.assertIn("stat -c %h /run/lock/cd1-motion.lock", command)
        self.assertIn("MOTION_LOCK_REFUSED", command)
        self.assertIn("MOTION_LOCK_ACQUIRED", command)
        self.assertIn("EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED", command)
        self.assertGreaterEqual(
            command.count("EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED"), 2
        )
        self.assertIn("stage=pre_exec", command)
        first_guard_marker = command.index(
            "EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED"
        )
        artifact_guard = command[
            max(0, first_guard_marker - 3600): first_guard_marker + 200
        ]
        for artifact_name, artifact_digest in CD1_EXISTING_FACTORY_HASHES.items():
            self.assertIn(artifact_name, artifact_guard)
            self.assertIn(artifact_digest, artifact_guard)
        self.assertLess(
            command.index("flock -n 9"),
            command.index("EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED"),
        )
        artifact_guard_marker = command.index(
            "EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED"
        )
        self.assertLess(
            artifact_guard_marker,
            command.index(
                "systemctl stop motion_master.service",
                artifact_guard_marker,
            ),
        )
        self.assertLess(
            command.rindex("stage=pre_exec"),
            command.index("timeout --signal=INT --kill-after=4s"),
        )
        self.assertIn("set -eu", command)
        self.assertIn("trap cleanup EXIT INT TERM HUP", command)
        self.assertIn("trap - EXIT INT TERM HUP", command)
        self.assertIn("RESOURCE_GUARD_REFUSED", command)
        self.assertIn("/dev/shm/cd1_joint_feedback_v1", command)
        self.assertIn("CD1_REQUIRE_EXCLUSIVE_GATE=1", command)
        self.assertIn("stage=ready_metadata", command)
        self.assertIn("stage=go_create", command)
        self.assertIn("stage=go_metadata", command)
        self.assertNotIn("touch /tmp/cd1_factory_isolator.go", command)
        self.assertIn("CD1_REPLAY_HANDSHAKE_AFTER_GATE=1", command)
        self.assertIn("CD1_RAW_FEEDBACK_FALLBACK=1", command)
        self.assertIn("CD1_FEEDBACK_READY_TIMEOUT=8", command)
        self.assertIn("CD1_REFERENCE_RUNTIME=0", command)
        self.assertRegex(command, r"CD1_REFERENCE_RUN_ID=[0-9a-f]{32}")
        self.assertIn("CD1_FIXTURE_MODE=0", command)
        self.assertIn("CD1_FIXTURE_ACKNOWLEDGED=0", command)
        self.assertIn("CD1_OBSERVE_ONLY=0", command)
        self.assertIn("CD1_TREAT_CONTROL60_AS_ACTIVE=0", command)
        self.assertIn("CD1_BYPASS_VENDOR_GAIN_GATE=0", command)
        self.assertIn("CD1_USE_VENDOR_HOME_SEQUENCE=0", command)
        self.assertIn("CD1_VENDOR_HOME_REVERSE=0", command)
        self.assertIn("CD1_HOLD_COMPANION_JOINT=0", command)
        self.assertIn("CD1_FACTORY_J23_REVERSE=0", command)
        self.assertIn("CD1_DRY_RUN=0", command)
        self.assertIn("CD1_ACTIVE_COMMAND_BURST=1", command)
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
        self.assertIn("NO_DEPLOY_RUNTIME_DIRTY", command)
        self.assertIn("EXCLUSIVE_CONTROL_RESTORE_FAILED", command)
        self.assertIn("final_rc=$cleanup_rc", command)
        self.assertIn("remove_owned_reference_file", command)
        self.assertIn("REFERENCE_RUNNER_REFUSED reason=pid_write", command)
        self.assertRegex(
            command,
            r"REFERENCE_RUNNER_READY pid=\$factory_pid "
            r"run_id=[0-9a-f]{32}",
        )
        self.assertIn("factory_rc=50", command)
        self.assertIn("persistent_write=0", command)
        self.assertNotIn("sed -i", command)
        self.assertNotIn(".factory_feedback.log", command)
        self.assertNotIn("kill -STOP", command)
        thread.return_value.start.assert_called_once_with()

        # Parse both quoting layers, then ask a real POSIX shell to validate
        # the generated root script without executing it or opening SSH.
        shell = shutil.which("sh")
        if shell:
            outer = shlex.split(command)
            self.assertEqual(outer[:2], ["sh", "-lc"])
            privileged = shlex.split(outer[2])
            self.assertEqual(privileged[-2], "-c")
            syntax = subprocess.run(
                [shell, "-n"],
                input=privileged[-1],
                text=True,
                capture_output=True,
                timeout=10,
                check=False,
            )
            self.assertEqual(syntax.returncode, 0, syntax.stderr)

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

    def test_factory_output_reader_publishes_complete_segment_evidence(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        sniff_rows = b"".join(
            (
                f"SNIFF_RESULT leg={leg} joint={joint} "
                f"range={0.321 if (leg, joint) == (1, 1) else 0.001:.6f} "
                f"torque_abs_max={4.5 if (leg, joint) == (1, 1) else 0.5:.6f}\n"
            ).encode("ascii")
            for leg in range(1, 5)
            for joint in range(1, 5)
        )
        channel.recv.return_value = (
            b"MOTION_LOCK_ACQUIRED owner=this_factory_segment\n"
            b"EXCLUSIVE_CONTROL_READY motion_master=paused\n"
            b"ISOLATED_MOTION_BEGIN elapsed=0.000\n"
            + sniff_rows
            + b"LIMIT_CONTACT leg=1 joint=1 hit=1\n"
            + b"LIMIT_BACKOFF_CONFIRMED leg=1 joint=1 side=1\n"
            b"LIMIT_CONTACT leg=1 joint=1 hit=2\n"
            b"LIMIT_SCAN_COMPLETE leg=1 joint=1 hits=2\n"
            b"ISOLATED_MOTION_END elapsed=2.000\n"
            b"EXCLUSIVE_CONTROL_RESTORED motion_master=continued\n"
        )
        channel.recv_stderr_ready.side_effect = [False, False]
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 0
        robot._run_channel = channel
        robot._factory_run_done.clear()

        with tempfile.TemporaryDirectory() as folder:
            trace = DebugTraceRecorder(Path(folder), "factory-output")
            robot._read_factory_output(
                channel,
                {(1, 1)},
                True,
                trace=trace,
            )
            trace_text = trace.path.read_text(encoding="utf-8")

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertEqual(result.exit_code, 0)
        self.assertTrue(result.reached_motion)
        self.assertTrue(result.reached_end)
        self.assertTrue(result.exclusive_ok)
        self.assertFalse(result.feedback_lost)
        self.assertEqual(result.target_position_range_rad, 0.321)
        self.assertEqual(result.target_peak_torque_nm, 4.5)
        self.assertEqual(result.target_min_position_range_rad, 0.321)
        self.assertTrue(result.target_feedback_complete)
        self.assertEqual(result.unselected_max_position_range_rad, 0.001)
        self.assertEqual(len(result.joint_motion_stats), 16)
        self.assertEqual(result.sniffer_result_line_count, 16)
        self.assertEqual(result.sniffer_duplicate_slot_count, 0)
        self.assertEqual(result.limit_contact_count, 2)
        self.assertEqual(result.limit_backoff_confirmed_count, 1)
        self.assertEqual(result.limit_scan_complete_hits, 2)
        self.assertIn("target_range_rad=0.321", result.output_summary)
        self.assertIn("target_peak_torque_nm=4.5", result.output_summary)
        self.assertIn("sniffer_slots=16/16", result.output_summary)
        self.assertIn("LIMIT_BACKOFF_CONFIRMED", result.markers)
        self.assertIn("LIMIT_SCAN_COMPLETE", result.markers)
        self.assertIn("MOTION_LOCK_ACQUIRED", result.markers)
        self.assertIn('"event": "factory.output"', trace_text)
        self.assertIn("MOTION_LOCK_ACQUIRED", trace_text)
        self.assertTrue(robot._factory_run_done.is_set())
        self.assertFalse(robot.running)
        channel.close.assert_called_once_with()

    def test_reference_cleanup_never_uses_broad_stop_without_its_lock(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot.stop = Mock(return_value="broad stop")  # type: ignore[method-assign]
        self.assertIn(
            "remote_cleanup=0",
            robot.stop_reference_factory_segment(
                "/home/user/swing-leg-test", ""
            ),
        )
        robot.stop.assert_not_called()  # type: ignore[union-attr]

    def test_factory_output_reader_fails_closed_on_an_unbounded_line(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.return_value = True
        channel.recv.return_value = b"x" * (64 * 1024 + 1)
        robot._run_channel = channel
        robot._running = True
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.0123456789abcdef0123456789abcdef.cancel"
        )
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, True)

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertEqual(result.exit_code, -1)
        _sequence, logs = robot.logs_after(0)
        self.assertTrue(
            any("output line exceeded the PC safety bound" in line for line in logs)
        )
        self.assertTrue(robot._factory_run_done.is_set())
        self.assertTrue(robot.factory_segment_active)
        self.assertTrue(robot._factory_reference_cancel_path.endswith(".cancel"))

    def test_factory_output_reader_ignores_embedded_sniffer_text(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"diagnostic SNIFF_RESULT leg=1 joint=1 range=0.2 "
            b"torque_abs_max=1.0\n"
        )
        channel.recv_stderr_ready.return_value = False
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 1
        robot._run_channel = channel
        robot._running = True
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, False)

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertEqual(result.sniffer_result_line_count, 0)
        self.assertEqual(result.joint_motion_stats, ())

    def test_factory_output_reader_ignores_embedded_ownership_markers(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"diagnostic expected ISOLATED_MOTION_BEGIN\n"
            b"diagnostic expected ISOLATED_MOTION_END\n"
            b"diagnostic expected EXCLUSIVE_CONTROL_READY "
            b"motion_master=stopped\n"
            b"diagnostic expected EXCLUSIVE_CONTROL_RESTORED "
            b"motion_master=started\n"
        )
        channel.recv_stderr_ready.return_value = False
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 0
        robot._run_channel = channel
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, True)

        result = robot._factory_run_result
        self.assertFalse(result.reached_motion)
        self.assertFalse(result.reached_end)
        self.assertFalse(result.exclusive_ok)

    def test_reference_cleanup_uses_only_the_unique_runner_after_its_lock_marker(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._running = True
        robot._run_channel = Mock()
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.0123456789abcdef0123456789abcdef.cancel"
        )
        robot._factory_motion_lock_acquired.set()
        acknowledgement = (
            "REFERENCE_CANCEL_ACKNOWLEDGED cleanup=route_owned "
            "broad_process_cleanup=0"
        )
        robot._run = Mock(return_value=(0, acknowledgement))  # type: ignore[method-assign]
        robot.stop = Mock(return_value="broad cleanup")  # type: ignore[method-assign]
        self.assertEqual(
            robot.stop_reference_factory_segment(
                "/home/user/swing-leg-test", "pw"
            ),
            acknowledgement,
        )
        robot.stop.assert_not_called()  # type: ignore[union-attr]
        cancel_script = robot._run.call_args.args[0]  # type: ignore[union-attr]
        self.assertNotIn("touch -- /tmp/cd1_factory_reference.", cancel_script)
        self.assertIn("set -C", cancel_script)
        self.assertIn("stat -c %a", cancel_script)
        self.assertIn(".runner", cancel_script)
        self.assertIn("REFERENCE_CANCEL_ESCALATED", cancel_script)
        self.assertIn("REFERENCE_CANCEL_ACK stage=postflight_already_clean", cancel_script)
        self.assertIn("kill -INT \"$runner_pid\"", cancel_script)
        self.assertIn(
            "CD1_REFERENCE_RUN_ID=0123456789abcdef0123456789abcdef",
            cancel_script,
        )
        self.assertLess(
            cancel_script.index(
                "CD1_REFERENCE_RUN_ID=0123456789abcdef0123456789abcdef"
            ),
            cancel_script.index("kill -INT \"$runner_pid\""),
        )
        self.assertNotIn("for pid in $(pgrep", cancel_script)
        self.assertNotIn("kill -TERM \"$(pgrep", cancel_script)
        self.assertIn('test "0" = 1', cancel_script)
        self.assertFalse(robot.factory_segment_active)

    def test_postflight_fallback_requires_observed_runner_identity(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._running = True
        robot._run_channel = Mock()
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.0123456789abcdef0123456789abcdef.cancel"
        )
        robot._factory_runner_identity_observed.set()
        acknowledgement = (
            "REFERENCE_CANCEL_ACKNOWLEDGED cleanup=route_owned "
            "broad_process_cleanup=0"
        )
        robot._run = Mock(return_value=(0, acknowledgement))  # type: ignore[method-assign]

        robot.stop_reference_factory_segment(
            "/home/user/swing-leg-test", ""
        )

        cancel_script = robot._run.call_args.args[0]  # type: ignore[union-attr]
        self.assertIn('test "1" = 1', cancel_script)
        self.assertIn(
            "REFERENCE_CANCEL_ACK stage=postflight_already_clean",
            cancel_script,
        )
        self.assertFalse(robot._factory_runner_identity_observed.is_set())

    def test_reference_cleanup_before_lock_uses_only_its_unique_cancel_token(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._running = True
        robot._run_channel = Mock()
        robot._factory_run_done.clear()
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.abcdef0123456789abcdef0123456789.cancel"
        )

        acknowledgement = (
            "REFERENCE_CANCEL_ACKNOWLEDGED cleanup=route_owned "
            "broad_process_cleanup=0"
        )
        robot._run = Mock(return_value=(0, acknowledgement))  # type: ignore[method-assign]
        robot.stop = Mock(return_value="broad stop")  # type: ignore[method-assign]

        result = robot.stop_reference_factory_segment(
            "/home/user/swing-leg-test", ""
        )

        self.assertIn("broad_process_cleanup=0", result)
        cancel_script = robot._run.call_args.args[0]  # type: ignore[union-attr]
        self.assertNotIn("touch -- /tmp/cd1_factory_reference.", cancel_script)
        self.assertIn("REFERENCE_CANCEL_REFUSED reason=metadata", cancel_script)
        robot.stop.assert_not_called()  # type: ignore[union-attr]

    def test_reference_cleanup_pending_keeps_local_ownership_and_never_kills_by_name(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._running = True
        robot._run_channel = Mock()
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.0123456789abcdef0123456789abcdef.cancel"
        )
        robot._run = Mock(  # type: ignore[method-assign]
            return_value=(
                52,
                "REFERENCE_CANCEL_PENDING cleanup=not_acknowledged",
            )
        )
        robot.stop = Mock(return_value="broad cleanup")  # type: ignore[method-assign]

        with self.assertRaisesRegex(RobotError, "not acknowledged"):
            robot.stop_reference_factory_segment(
                "/home/user/swing-leg-test", ""
            )

        script = robot._run.call_args.args[0]  # type: ignore[union-attr]
        self.assertNotIn("for pid in $(pgrep", script)
        self.assertNotIn("kill -TERM \"$(pgrep", script)
        self.assertTrue(robot.factory_segment_active)
        robot.stop.assert_not_called()  # type: ignore[union-attr]

    def test_reference_cleanup_rejects_acknowledgement_text_inside_an_error(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._running = True
        robot._run_channel = Mock()
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.0123456789abcdef0123456789abcdef.cancel"
        )
        robot._run = Mock(  # type: ignore[method-assign]
            return_value=(
                0,
                "ERROR expected=REFERENCE_CANCEL_ACKNOWLEDGED "
                "cleanup=route_owned broad_process_cleanup=0",
            )
        )

        with self.assertRaisesRegex(RobotError, "not acknowledged"):
            robot.stop_reference_factory_segment(
                "/home/user/swing-leg-test", ""
            )

        self.assertTrue(robot.factory_segment_active)

    def test_reference_cleanup_refuses_an_untrusted_cancel_inode(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._running = True
        robot._run_channel = Mock()
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.0123456789abcdef0123456789abcdef.cancel"
        )
        robot._run = Mock(  # type: ignore[method-assign]
            return_value=(
                53,
                "REFERENCE_CANCEL_REFUSED reason=metadata",
            )
        )

        with self.assertRaisesRegex(RobotError, "not acknowledged"):
            robot.stop_reference_factory_segment(
                "/home/user/swing-leg-test", ""
            )

        self.assertTrue(robot.factory_segment_active)
        script = robot._run.call_args.args[0]  # type: ignore[union-attr]
        self.assertIn("test ! -L", script)
        self.assertIn("stat -c %h", script)

    def test_lock_marker_survives_a_pc_trace_write_failure_for_owned_cancel(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.return_value = True
        channel.recv.return_value = (
            b"MOTION_LOCK_ACQUIRED owner=this_factory_segment\n"
        )
        channel.recv_stderr_ready.return_value = False
        robot._run_channel = channel
        robot._running = True
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.abcdef0123456789abcdef0123456789.cancel"
        )
        trace = Mock()
        trace.record.side_effect = OSError("disk full")

        robot._read_factory_output(
            channel,
            {(1, 1)},
            True,
            trace=trace,
        )

        self.assertTrue(robot._factory_motion_lock_acquired.is_set())
        self.assertTrue(robot.factory_segment_active)
        self.assertEqual(robot._factory_run_result.exit_code, -1)

    def test_runner_identity_marker_survives_trace_failure_for_safe_fallback(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.return_value = True
        channel.recv.return_value = (
            b"REFERENCE_RUNNER_READY pid=1234 "
            b"run_id=abcdef0123456789abcdef0123456789\n"
        )
        channel.recv_stderr_ready.return_value = False
        robot._run_channel = channel
        robot._running = True
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.abcdef0123456789abcdef0123456789.cancel"
        )
        trace = Mock()
        trace.record.side_effect = OSError("disk full")

        robot._read_factory_output(
            channel,
            {(1, 1)},
            True,
            trace=trace,
        )

        self.assertTrue(robot._factory_runner_identity_observed.is_set())
        self.assertTrue(robot.factory_segment_active)
        self.assertEqual(robot._factory_run_result.exit_code, -1)

    def test_runner_identity_marker_must_match_the_owned_cancel_token(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.return_value = True
        channel.recv.return_value = (
            b"REFERENCE_RUNNER_READY pid=1234 "
            b"run_id=00000000000000000000000000000000\n"
        )
        channel.recv_stderr_ready.return_value = False
        robot._run_channel = channel
        robot._running = True
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.abcdef0123456789abcdef0123456789.cancel"
        )
        trace = Mock()
        trace.record.side_effect = OSError("disk full")

        robot._read_factory_output(
            channel,
            {(1, 1)},
            True,
            trace=trace,
        )

        self.assertFalse(robot._factory_runner_identity_observed.is_set())
        self.assertTrue(robot.factory_segment_active)
        self.assertEqual(robot._factory_run_result.exit_code, -1)

    def test_factory_channel_close_failure_keeps_exact_cancel_ownership(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.return_value = False
        channel.recv_stderr_ready.return_value = False
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 0
        channel.close.side_effect = OSError("local channel close failed")
        robot._run_channel = channel
        robot._running = True
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.0123456789abcdef0123456789abcdef.cancel"
        )
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, True)

        self.assertEqual(robot._factory_run_result.exit_code, -1)
        self.assertTrue(robot.factory_segment_active)
        self.assertTrue(robot._factory_reference_cancel_path.endswith(".cancel"))
        self.assertTrue(robot._factory_run_done.is_set())

    def test_adapter_exception_retries_only_exact_route_owned_cleanup(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._reference_runtime_running = True
        robot._reference_runtime_done.clear()
        robot._running = True
        robot._run_channel = Mock()
        robot._factory_reference_cancel_path = (
            "/tmp/cd1_factory_reference.0123456789abcdef0123456789abcdef.cancel"
        )
        robot._run = Mock(  # type: ignore[method-assign]
            return_value=(
                0,
                "REFERENCE_CANCEL_ACKNOWLEDGED cleanup=route_owned "
                "broad_process_cleanup=0",
            )
        )
        adapter = Mock()
        adapter.start.side_effect = OSError("adapter log failure")

        robot._run_reference_runtime_adapter(
            adapter=adapter,
            remote_dir="/home/user/swing-leg-test",
            fatigue_plan=Mock(),
            limit_plan=None,
            wheel_plan=None,
            operation_schedule=(),
            parameters={},
            sudo_password="",
            trace=Mock(),
        )

        self.assertIn("adapter log failure", robot.reference_runtime_error)
        self.assertIn("exact_cleanup=", robot.reference_runtime_error)
        self.assertFalse(robot.running)
        self.assertTrue(robot._reference_runtime_done.is_set())
        cleanup_script = robot._run.call_args.args[0]  # type: ignore[union-attr]
        self.assertIn("broad_process_cleanup=0", cleanup_script)

    def test_pc_awake_guard_failure_blocks_before_adapter_remote_io(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._reference_runtime_running = True
        robot._reference_runtime_done.clear()
        adapter = Mock()
        trace = Mock()

        with patch("controller.robot.PcAwakeGuard") as guard_type:
            guard_type.return_value.acquire.side_effect = OSError(
                "power request unavailable"
            )
            guard_type.return_value.release.return_value = "not_active"
            robot._run_reference_runtime_adapter(
                adapter=adapter,
                remote_dir="/home/user/swing-leg-test",
                fatigue_plan=Mock(),
                limit_plan=None,
                wheel_plan=None,
                operation_schedule=(),
                parameters={},
                sudo_password="",
                trace=trace,
            )

        adapter.start.assert_not_called()
        self.assertIn("power request unavailable", robot.reference_runtime_error)
        self.assertFalse(robot.running)
        self.assertTrue(robot._reference_runtime_done.is_set())

    def test_active_segment_aborts_immediately_on_overtemperature(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._factory_run_done.clear()
        robot.update_reference_temperature(66.0)

        with self.assertRaisesRegex(
            RobotError, "active_segment_temperature_limit_exceeded"
        ):
            robot.wait_reference_factory_segment(
                deadline_monotonic=time.monotonic() + 30.0,
                cancel_requested=lambda: False,
                temperature_limit_celsius=65.0,
            )

    def test_active_segment_aborts_when_temperature_stream_is_stale(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._factory_run_done.clear()
        robot.update_reference_temperature(
            40.0,
            observed_monotonic=time.monotonic() - 6.0,
        )

        with self.assertRaisesRegex(
            RobotError, "active_segment_temperature_unavailable_or_stale"
        ):
            robot.wait_reference_factory_segment(
                deadline_monotonic=time.monotonic() + 30.0,
                cancel_requested=lambda: False,
                temperature_limit_celsius=65.0,
            )

    def test_exec_failure_is_still_owned_and_public_stop_uses_exact_token(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._deployed_dir = "/home/user/swing-leg-test"
        channel = Mock()
        channel.exec_command.side_effect = OSError("exec transport failed")
        transport = Mock()
        transport.open_session.return_value = channel
        robot._transport = Mock(return_value=transport)  # type: ignore[method-assign]

        with self.assertRaisesRegex(OSError, "exec transport failed"):
            robot.start_factory_motion(
                "/home/user/swing-leg-test",
                [1],
                [1],
                {"cycle_count": 1, "motion_seconds": 8.0},
                "",
            )

        self.assertTrue(robot.factory_segment_active)
        self.assertRegex(
            robot._factory_reference_cancel_path,
            r"^/tmp/cd1_factory_reference\.[0-9a-f]{32}\.cancel$",
        )
        robot._run = Mock(  # type: ignore[method-assign]
            return_value=(
                0,
                "REFERENCE_CANCEL_ACKNOWLEDGED cleanup=route_owned "
                "broad_process_cleanup=0",
            )
        )

        result = robot.stop("/home/user/swing-leg-test", "")

        self.assertIn("broad_process_cleanup=0", result)
        self.assertFalse(robot.factory_segment_active)
        self.assertEqual(robot._factory_reference_cancel_path, "")

    def test_public_stop_routes_active_reference_runtime_through_lock_guard(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._reference_runtime_running = True
        robot.stop_reference_factory_segment = Mock(  # type: ignore[method-assign]
            return_value="guarded"
        )
        self.assertEqual(
            robot.stop("/home/user/swing-leg-test", ""),
            "guarded",
        )
        robot.stop_reference_factory_segment.assert_called_once_with(  # type: ignore[union-attr]
            "/home/user/swing-leg-test", ""
        )

    def test_public_stop_without_owned_segment_refuses_without_remote_io(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        robot._run = Mock(  # type: ignore[method-assign]
            side_effect=AssertionError("unowned stop must perform zero remote I/O")
        )

        with self.assertRaisesRegex(RobotError, "broad process-name cleanup"):
            robot.stop("/home/user/swing-leg-test", "")

        robot._run.assert_not_called()  # type: ignore[union-attr]

    def test_factory_output_reader_rejects_an_unverified_service_restore(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"EXCLUSIVE_CONTROL_READY motion_master=stopped\n"
            b"ISOLATED_MOTION_BEGIN elapsed=0.000\n"
            b"ISOLATED_MOTION_END elapsed=2.000\n"
            b"EXCLUSIVE_CONTROL_RESTORED motion_master=started\n"
            b"EXCLUSIVE_CONTROL_RESTORE_FAILED motion_master=inactive\n"
            b"NO_DEPLOY_RUNTIME_DIRTY rc=0 cleanup_rc=45\n"
        )
        channel.recv_stderr_ready.side_effect = [False, False]
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 0
        robot._run_channel = channel
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, True)

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertFalse(result.exclusive_ok)
        self.assertIn("EXCLUSIVE_CONTROL_RESTORE_FAILED", result.markers)
        self.assertIn("NO_DEPLOY_RUNTIME_DIRTY", result.markers)
        self.assertTrue(robot._factory_run_done.is_set())

    def test_factory_output_reader_rejects_handshake_replay_failure(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"EXCLUSIVE_CONTROL_READY motion_master=stopped\n"
            b"EXCLUSIVE_HANDSHAKE_REPLAY_FAILED reason=sendto "
            b"active_frame=passive errno=5\n"
            b"ISOLATED_MOTION_BEGIN elapsed=0.000\n"
            b"ISOLATED_MOTION_END elapsed=2.000\n"
            b"EXCLUSIVE_CONTROL_RESTORED motion_master=started\n"
            b"NO_DEPLOY_RUNTIME_CLEAN rc=0 cleanup_rc=0 persistent_write=0\n"
        )
        channel.recv_stderr_ready.side_effect = [False, False]
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 0
        robot._run_channel = channel
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, True)

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertFalse(result.exclusive_ok)
        self.assertIn("EXCLUSIVE_HANDSHAKE_REPLAY_FAILED", result.markers)

    def test_factory_output_reader_rejects_a_corrupt_command_frame(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"EXCLUSIVE_CONTROL_READY motion_master=stopped\n"
            b"COMMAND_FRAME_CHECKSUM_FAIL_CLOSED "
            b"passive_frame_sent=1 signal=SIGINT\n"
            b"EXCLUSIVE_CONTROL_RESTORED motion_master=started\n"
            b"NO_DEPLOY_RUNTIME_CLEAN rc=130 cleanup_rc=0 persistent_write=0\n"
        )
        channel.recv_stderr_ready.side_effect = [False, False]
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 130
        robot._run_channel = channel
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, True)

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertFalse(result.exclusive_ok)
        self.assertIn("COMMAND_FRAME_CHECKSUM_FAIL_CLOSED", result.markers)

    def test_factory_output_reader_rejects_a_fixture_refusal(self) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"TEST_ENVIRONMENT_REFUSED reference_mode=1 mode=0 "
            b"acknowledged=0 joints_mask=1 "
            b"action=interrupt_before_active_frame\n"
            b"NO_DEPLOY_RUNTIME_CLEAN rc=130 cleanup_rc=0 persistent_write=0\n"
        )
        channel.recv_stderr_ready.side_effect = [False, False]
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 130
        robot._run_channel = channel
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, True)

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertFalse(result.exclusive_ok)
        self.assertFalse(result.reached_motion)
        self.assertIn("TEST_ENVIRONMENT_REFUSED", result.markers)

    def test_factory_output_reader_rejects_an_artifact_change_under_lock(
        self,
    ) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED "
            b"reason=hash_or_inode_changed persistent_write=0\n"
        )
        channel.recv_stderr_ready.side_effect = [False, False]
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 25
        robot._run_channel = channel
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, True)

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertFalse(result.exclusive_ok)
        self.assertIn(
            "EXISTING_FACTORY_ARTIFACT_GUARD_REFUSED", result.markers
        )

    def test_factory_output_reader_rejects_a_reference_safety_interrupt(
        self,
    ) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"EXCLUSIVE_CONTROL_READY motion_master=stopped\n"
            b"TORQUE_GUARD_FEEDBACK_LOST age=0.751 timeout=0.750\n"
            b"REFERENCE_SAFETY_INTERRUPT passive_frame_sent=1 "
            b"dry_run=0 signal=SIGINT\n"
            b"EXCLUSIVE_CONTROL_RESTORED motion_master=started\n"
            b"NO_DEPLOY_RUNTIME_CLEAN rc=130 cleanup_rc=0 persistent_write=0\n"
        )
        channel.recv_stderr_ready.side_effect = [False, False]
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 130
        robot._run_channel = channel
        robot._factory_run_done.clear()

        robot._read_factory_output(channel, {(1, 1)}, True)

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertFalse(result.exclusive_ok)
        self.assertTrue(result.feedback_lost)
        self.assertIn("REFERENCE_SAFETY_INTERRUPT", result.markers)

    def test_factory_output_reader_classifies_reference_completion_send_failure(
        self,
    ) -> None:
        robot = RobotConnection(Path("unused-known-hosts"))
        channel = Mock()
        channel.recv_ready.side_effect = [True, False]
        channel.recv.return_value = (
            b"EXCLUSIVE_CONTROL_READY motion_master=stopped\n"
            b"ISOLATED_MOTION_BEGIN elapsed=0.000\n"
            b"ISOLATED_MOTION_END elapsed=2.000\n"
            b"REFERENCE_NORMAL_COMPLETION_FAILED passive_frame_sent=0 "
            b"errno=5 signal=SIGINT\n"
            b"EXCLUSIVE_CONTROL_RESTORED motion_master=started\n"
        )
        channel.recv_stderr_ready.side_effect = [False, False]
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = 0
        robot._run_channel = channel

        robot._read_factory_output(channel, {(1, 1)}, True)

        result = robot._factory_run_result
        self.assertIsNotNone(result)
        self.assertFalse(result.exclusive_ok)
        self.assertIn("REFERENCE_NORMAL_COMPLETION_FAILED", result.markers)

    def test_factory_output_reader_classifies_wheel_feedback_failures(self) -> None:
        markers = (
            b"WHEEL_GROUP_FEEDBACK_LOST leg=1 age=0.3 limit=0.2\n",
            b"WHEEL_GROUP_FEEDBACK_MISSING leg=1 waited=2.0 limit=2.0\n",
            b"WHEEL_POSITION_GUARD_TRIP leg=1 "
            b"reason=feedback_missing_or_stale age=0.3 limit=0.2\n",
        )
        for marker in markers:
            with self.subTest(marker=marker):
                robot = RobotConnection(Path("unused-known-hosts"))
                channel = Mock()
                channel.recv_ready.side_effect = [True, False]
                channel.recv.return_value = marker
                channel.recv_stderr_ready.side_effect = [False, False]
                channel.exit_status_ready.return_value = True
                channel.recv_exit_status.return_value = 1
                robot._run_channel = channel

                robot._read_factory_output(channel, {(1, 4)}, False)

                result = robot._factory_run_result
                self.assertIsNotNone(result)
                self.assertTrue(result.feedback_lost)

    def test_reference_contract_values_reach_the_factory_environment_without_drift(self) -> None:
        archive = (
            Path(__file__).resolve().parents[1]
            / "resources"
            / "swing-leg-test-260603.zip"
        )

        dispatched_commands: list[str] = []

        def dispatched_environment(
            contract, raw_parameters: dict[str, object] | None = None
        ) -> tuple[dict[str, str], str]:
            robot = RobotConnection(Path("unused-known-hosts"))
            robot._deployed_dir = "/home/user/swing-leg-test"
            robot._reference_runtime_running = True
            channel = Mock()
            transport = Mock()
            transport.open_session.return_value = channel
            robot._transport = Mock(return_value=transport)  # type: ignore[method-assign]
            with tempfile.TemporaryDirectory() as folder, patch(
                "controller.robot.threading.Thread"
            ):
                robot.start_reference_factory_segment(
                    contract,
                    raw_parameters or {},
                    remote_dir="/home/user/swing-leg-test",
                    sudo_password="",
                    trace=DebugTraceRecorder(Path(folder), "contract-dispatch"),
                )
            command = channel.exec_command.call_args.args[0]
            dispatched_commands.append(command)
            return (
                dict(
                    re.findall(
                        r"\b(CD1_[A-Z0-9_]+)=([0-9.+-]+)", command
                    )
                ),
                command,
            )

        body_fatigue = create_fatigue_plan(
            archive,
            legs=[1],
            joints=[2],
            cycle_count=1,
            cycle_seconds=8,
            route_motion_allowed=True,
            route_name="factory_ecan_isolator",
            fatigue_route_verified=True,
            test_environment_mode="body_joint_fixture",
            test_environment_acknowledged=True,
        )
        limit = create_limit_probe_plan(
            legs=[1],
            joints=[2],
            approach_speed=0.04,
            approach_acceleration=0.01,
            maximum_travel=0.30,
            torque_confirm_nm=2.5,
            torque_rise_nm=0.30,
            stall_speed=0.02,
            tracking_error=0.02,
            backoff_distance=0.03,
            feedback_timeout_seconds=0.80,
            emergency_torque_nm=4.5,
            maximum_reverse_cycles=2,
            route_motion_allowed=True,
            route_name="factory_ecan_isolator",
            limit_route_verified=True,
        )
        body_contract = create_reference_segment_contracts(
            body_fatigue,
            limit,
            None,
            segment_index=1,
            requested_cycles=1,
        )[0]

        wheel_fatigue = create_fatigue_plan(
            archive,
            legs=[1, 2],
            joints=[4],
            cycle_count=1,
            cycle_seconds=8,
            route_motion_allowed=True,
            route_name="factory_ecan_isolator",
            fatigue_route_verified=True,
            test_environment_mode="wheel_fixture",
            test_environment_acknowledged=True,
        )
        wheel = create_wheel_low_speed_plan(
            legs=[1, 2],
            target_speed_rad_s=0.07,
            acceleration_rad_s2=0.02,
            maximum_position_lead_rad=0.03,
            feedback_timeout_seconds=0.80,
            resistance_torque_nm=2.5,
            emergency_torque_nm=4.5,
            stall_speed_rad_s=0.02,
            overspeed_limit_rad_s=0.14,
            stop_speed_threshold_rad_s=0.004,
            stop_confirmation_seconds=0.70,
            contact_confirmation_samples=4,
            route_motion_allowed=True,
            route_name="factory_ecan_isolator",
            wheel_route_verified=True,
        )
        wheel_contract = create_reference_segment_contracts(
            wheel_fatigue,
            None,
            wheel,
            segment_index=1,
            requested_cycles=1,
        )[0]

        for contract in (body_contract, wheel_contract):
            raw_parameters = (
                {
                    "wheel_position_kp_leg1": 999,
                    "wheel_position_kd": 99,
                    "wheel_pulse_enabled": True,
                }
                if contract.target.kind == "wheel_low_speed_cycle"
                else {"emergency_torque_limit": 40.0}
            )
            dispatched, command = dispatched_environment(
                contract, raw_parameters
            )
            for key, expected in contract.environment:
                with self.subTest(kind=contract.target.kind, key=key):
                    self.assertIn(key, dispatched)
                    self.assertAlmostEqual(
                        float(dispatched[key]), float(expected), places=6
                    )
            if contract.target.kind == "wheel_low_speed_cycle":
                self.assertIn("CD1_WHEEL_POSITION_KP_LEG1=40", command)
                self.assertIn("CD1_WHEEL_POSITION_KD=2", command)
                self.assertIn("CD1_WHEEL_PULSE=0", command)
                self.assertNotIn("CD1_WHEEL_POSITION_KP_LEG1=999", command)
        self.assertEqual(len(dispatched_commands), 2)
        for command in dispatched_commands:
            self.assertIn("set -eu", command)
            self.assertIn("MOTION_COMMAND_SNAPSHOT_SOURCE", command)
            self.assertIn("MOTION_COMMAND_SNAPSHOT_OK", command)
            self.assertIn("CD1_HOLD_UNSELECTED_JOINTS=1", command)
            self.assertIn("CD1_RAW_FEEDBACK_FALLBACK=0", command)
            self.assertIn("SHARED_FEEDBACK_METADATA_OK", command)
            self.assertIn("stat -c %s /dev/shm/cd1_joint_feedback_v1", command)
            self.assertIn("bytes=2072", command)
            self.assertIn("/dev/shm/cd1_motion_master_command_v1", command)
            self.assertLess(
                command.index("MOTION_COMMAND_SNAPSHOT_SOURCE"),
                command.index("systemctl stop motion_master.service"),
            )
            self.assertLess(
                command.index("stage=ready_timeout"),
                command.index("MOTION_COMMAND_SNAPSHOT_SOURCE"),
            )
            self.assertIn("REFERENCE_CANCELLED stage=command_snapshot", command)
            shell = shutil.which("sh")
            if shell:
                outer = shlex.split(command)
                self.assertEqual(outer[:2], ["sh", "-lc"])
                privileged = shlex.split(outer[2])
                self.assertEqual(privileged[-2], "-c")
                syntax = subprocess.run(
                    [shell, "-n"],
                    input=privileged[-1],
                    text=True,
                    capture_output=True,
                    timeout=10,
                    check=False,
                )
                self.assertEqual(syntax.returncode, 0, syntax.stderr)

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
        self.assertIn("CD1_J23_KP=80", command)
        self.assertIn("CD1_J23_KD=4", command)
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
        self.assertIn("CD1_WHEEL_POSITION_OVERSPEED=0.150", command)
        self.assertIn("CD1_WHEEL_ACCELERATION=0.030", command)
        self.assertIn("CD1_WHEEL_RESISTANCE_TORQUE=2.000", command)
        self.assertIn("CD1_WHEEL_EMERGENCY_TORQUE=4.000", command)
        self.assertIn("CD1_WHEEL_STOP_CONFIRM_SECONDS=0.600", command)

    def test_factory_limit_command_forwards_acceleration_and_feedback_proven_return(self) -> None:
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
                [1],
                {
                    "motion_seconds": 4.0,
                    "limit_speed": 0.05,
                    "limit_acceleration": 0.02,
                    "position_margin": 0.03,
                    "limit_settle_seconds": 0.30,
                },
                "",
            )

        command = channel.exec_command.call_args.args[0]
        self.assertIn("CD1_LIMIT_ACCELERATION=0.020", command)
        self.assertIn("CD1_LIMIT_BACKOFF_DISTANCE=0.0300", command)
        self.assertIn("CD1_LIMIT_BACKOFF_SECONDS=3.400", command)
        self.assertIn("CD1_LIMIT_RETURN_SECONDS=7.800", command)

    def test_reference_isolator_reverses_early_obstacles_without_counting_a_limit(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        obstacle = source[
            source.index("const double command_travel_from_center"):
            source.index("const std::size_t contact_side")
        ]
        self.assertIn("minimum_limit_travel", obstacle)
        self.assertIn("actual_travel_from_center", obstacle)
        self.assertIn("OBSTACLE_REVERSE", obstacle)
        self.assertIn("limit_hit_consumed=0", obstacle)
        self.assertNotIn("++state.limit_hits", obstacle)
        self.assertIn("OBSTACLE_BACKOFF_CONFIRMED", source)

    def test_reference_isolator_commands_exact_bounded_backoff_distance(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        limit_branch = source[
            source.index("} else if (limit_bounce)"):
            source.index("} else if (joint == 1)")
        ]
        command_branch = limit_branch[
            limit_branch.index("} else if (state.phase == LimitPhase::backoff)"):
            limit_branch.index("selected.position = static_cast<float>")
        ]
        self.assertIn("state.backoff_target = std::clamp", limit_branch)
        self.assertIn("limit_backoff_distance", limit_branch)
        self.assertIn(
            "feedback_position_in_command_coordinates", limit_branch
        )
        self.assertIn(
            "mapped_actual_position =\n"
            "                        feedback_position_in_command_coordinates",
            limit_branch,
        )
        self.assertIn(
            "state.command_position -\n"
            "                                feedback_position_in_command_coordinates",
            limit_branch,
        )
        self.assertNotIn(
            "std::abs(\n"
            "                        actual_position - state.return_target)",
            limit_branch,
        )
        self.assertNotIn(
            "state.command_position - actual_position);", limit_branch
        )
        self.assertIn("schedule_backoff_target(mapped_contact_command)", limit_branch)
        self.assertIn("hold_feedback_centers[index]", limit_branch)
        self.assertIn("command_distance / commanded_speed", limit_branch)
        self.assertIn(
            "phase_elapsed >= state.backoff_wait_seconds", limit_branch
        )
        self.assertIn(
            "state.backoff_target - state.command_position", command_branch
        )
        self.assertIn("state.command_position = state.backoff_target", command_branch)
        self.assertIn("target_velocity = 0.0", command_branch)
        self.assertIn("backoff_command_reached", limit_branch)
        self.assertIn("backoff_target=%.5f", limit_branch)

    def test_reference_isolator_exclusive_gate_uses_secure_marker_inodes(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        gate = source[
            source.index("bool secure_root_marker_fd"):
            source.index("std::uint16_t byte_sum")
        ]
        self.assertIn("O_CREAT | O_EXCL | O_NOFOLLOW", gate)
        self.assertIn("metadata.st_uid == 0", gate)
        self.assertIn("metadata.st_gid == 0", gate)
        self.assertIn("metadata.st_nlink == 1", gate)
        self.assertIn("(metadata.st_mode & 0777) == 0600", gate)
        self.assertIn("O_RDONLY | O_NOFOLLOW | O_CLOEXEC", gate)
        self.assertIn("stage=go_marker_metadata", gate)
        self.assertNotIn("::access(kExclusiveGoPath", gate)

    def test_reference_isolator_latches_handshake_replay_failure_passive(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        sender = source[source.index('extern "C" ssize_t sendto'):]
        self.assertIn("exclusive_handshake_replay_failed", sender)
        self.assertIn("EXCLUSIVE_HANDSHAKE_REPLAY_ABORT", sender)
        self.assertIn("Keep every later frame passive", sender)
        self.assertLess(
            sender.index("passive_frame_sent=%d"),
            sender.index("::raise(SIGINT);", sender.index("passive_frame_sent=%d")),
        )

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

    def test_reference_isolator_refuses_an_unacknowledged_or_mismatched_fixture(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        policy = source[
            source.index("int reference_runtime_mode"):
            source.index("bool is_selected")
        ]
        self.assertIn("CD1_REFERENCE_RUNTIME", policy)
        self.assertIn("int reference_runtime_mode()", policy)
        self.assertIn(
            'env_integer_strict("CD1_REFERENCE_RUNTIME", -1, 0, 1)',
            policy,
        )
        self.assertIn("if (reference_mode != 1)", policy)
        self.assertIn("CD1_FIXTURE_MODE", policy)
        self.assertIn("CD1_FIXTURE_ACKNOWLEDGED", policy)
        self.assertIn("env_integer_strict", policy)
        self.assertIn("case 1:  // body_joint_fixture", policy)
        self.assertIn("return has_body && !has_wheel", policy)
        self.assertIn("case 2:  // wheel_fixture", policy)
        self.assertIn("return has_wheel && !has_body", policy)
        self.assertIn(
            'env_integer_strict("CD1_LEGS_MASK", 0, 1, 15)', source
        )
        self.assertIn(
            'env_integer_strict("CD1_JOINTS_MASK", 0, 1, 15)', source
        )
        sender = source[source.index('extern "C" ssize_t sendto'):]
        self.assertIn("TEST_ENVIRONMENT_REFUSED", sender)
        self.assertIn("action=interrupt_before_active_frame", sender)
        self.assertIn("TEST_ENVIRONMENT_ACCEPTED", sender)
        self.assertLess(
            sender.index("TEST_ENVIRONMENT_REFUSED"),
            sender.index("rewrite_active_frame(rewritten.data())"),
        )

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
        generation_update = inspect[
            inspect.index("feedback_generations[index].fetch_add") - 80:
            inspect.index("feedback_generations[index].fetch_add") + 140
        ]
        self.assertIn("if (!duplicate_frame)", generation_update)
        self.assertIn("feedback_last_joint_at[index].store", inspect)
        self.assertIn("feedback_bits_fresh", source)
        self.assertIn("oldest_feedback_at", source)
        self.assertIn(
            "selected_bits, now, torque_guard_feedback_timeout", source
        )
        self.assertIn(
            "guarded_bits, now, torque_guard_feedback_timeout", source
        )
        self.assertIn(
            "selected_wheel_bits, now, wheel_position_feedback_timeout", source
        )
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
        self.assertIn("O_RDONLY | O_CLOEXEC | O_NOFOLLOW", shared_listener)
        self.assertIn("metadata.st_uid == 0", shared_listener)
        self.assertIn("metadata.st_gid == 0", shared_listener)
        self.assertIn("metadata.st_nlink == 1", shared_listener)
        self.assertIn("(metadata.st_mode & 0777) == 0600", shared_listener)
        self.assertIn("metadata_result == 0 ? 0 : errno", shared_listener)
        starter = source[
            source.index("void start_feedback_listener"):
            source.index("void make_passive")
        ]
        self.assertIn("std::thread(shared_feedback_listener)", starter)
        self.assertIn("CD1_RAW_FEEDBACK_FALLBACK", starter)

    def test_reference_isolator_signals_only_after_a_final_passive_frame(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        send_hook = source[source.index('extern "C" ssize_t sendto'):]
        self.assertIn("normal_completion_pending", source)
        self.assertIn("WHEEL_GROUP_RELEASE_CONFIRMED", source)
        self.assertIn("reason=all_body_limits_complete", source)
        self.assertLess(
            send_hook.index("result = function("),
            send_hook.index("REFERENCE_NORMAL_COMPLETION_SIGNAL"),
        )
        self.assertIn("passive_frame_sent=1 signal=SIGINT", send_hook)
        self.assertIn("::raise(SIGINT)", send_hook)

    def test_reference_safety_failures_latch_passive_before_interrupt(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        rewrite = source[
            source.index("void rewrite_active_frame"):
            source.index("}  // namespace")
        ]
        send_hook = source[source.index('extern "C" ssize_t sendto'):]
        safety_signal = send_hook[
            send_hook.index("if (reference_safety_interrupt_pending.exchange"):
            send_hook.index("if (normal_completion_pending.exchange")
        ]

        self.assertNotIn("::raise(SIGINT)", rewrite)
        self.assertIn("reference_safety_interrupt_latched", rewrite)
        self.assertIn("request_reference_safety_interrupt()", rewrite)
        for failure_marker in (
            "ISOLATOR_FEEDBACK_READY_TIMEOUT",
            "TORQUE_GUARD_FEEDBACK_LOST",
            "UNSELECTED_HOLD_GUARD_TRIP",
            "WHEEL_POSITION_GUARD_TRIP",
            "WHEEL_EMERGENCY_TORQUE",
            "WHEEL_GROUP_FEEDBACK_LOST",
            "LIMIT_SCAN_ABORT",
            "REFERENCE_RUNTIME_DEADLINE_EXHAUSTED",
        ):
            self.assertIn(failure_marker, rewrite)
        first_common_send = send_hook.index(
            "result = function(",
            send_hook.index("ssize_t result = dry_run"),
        )
        self.assertLess(
            first_common_send,
            send_hook.index(
                "REFERENCE_SAFETY_INTERRUPT",
                send_hook.index("if (reference_safety_interrupt_pending.exchange"),
            ),
        )
        self.assertIn("passive_frame_sent=%d", safety_signal)
        self.assertIn("::raise(SIGINT)", safety_signal)

    def test_wheel_position_servo_maps_feedback_without_an_absolute_step(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        wheel_branch = source[
            source.index("static bool wheel_position_initialized"):
            source.index("} else if (limit_bounce)")
        ]
        self.assertIn(
            "wheel_position_command_centers[leg] = centers[wheel_index]",
            wheel_branch,
        )
        self.assertIn(
            "wheel_position_feedback_centers[leg] = raw_feedback",
            wheel_branch,
        )
        self.assertIn(
            "wheel_position_targets[leg] = centers[wheel_index]",
            wheel_branch,
        )
        self.assertIn("position_step > kPi", wheel_branch)
        self.assertIn("position_step -= 2.0 * kPi", wheel_branch)
        self.assertIn("wheel_position_mapped_feedback[leg]", wheel_branch)
        self.assertIn(
            "WHEEL_POSITION_FEEDBACK_DISCONTINUITY", wheel_branch
        )
        self.assertIn(
            "mapped_actual_position - wheel_position_max_error",
            wheel_branch,
        )
        self.assertNotIn(
            "wheel_position_targets[leg] = static_cast<double>(\n"
            "                    feedback_positions",
            wheel_branch,
        )

    def test_unselected_hold_snapshot_is_sanitized_and_guarded(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        loader = source[
            source.index("bool load_hold_reference"):
            source.index("void inspect_feedback")
        ]
        self.assertIn("std::abs(static_cast<double>(unit.velocity)) > 0.001", loader)
        self.assertIn("snapshot_age <= 5.0", loader)
        self.assertIn("unit.control != 4U", loader)
        self.assertIn("unit.control == 60U && index % 4U == 3U", loader)
        self.assertIn("unit.velocity = 0.0F", loader)
        self.assertIn("unit.torque = 0.0F", loader)
        self.assertIn("CD1_HOLD_UNSELECTED_JOINTS", source)
        self.assertIn("UNSELECTED_HOLD_REFERENCE_READY", source)
        self.assertIn("UNSELECTED_HOLD_GUARD_TRIP", source)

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
        self.assertIn("CD1_LIMIT_TORQUE_CONFIRM_NM", source)
        self.assertIn("CD1_LIMIT_TORQUE_RISE_NM", source)
        self.assertIn("CD1_LIMIT_TRACKING_ERROR", source)
        self.assertIn("contact_candidate_hold", limit_branch)
        self.assertIn("both_contact_sides_not_proven", limit_branch)
        self.assertIn("CD1_LIMIT_ACCELERATION", source)
        self.assertIn("CD1_LIMIT_BACKOFF_DISTANCE", source)
        self.assertIn("LIMIT_BACKOFF_CONFIRMED", limit_branch)
        self.assertIn("reason=backoff_not_confirmed", limit_branch)
        self.assertIn("reason=midpoint_feedback_confirmed", limit_branch)
        self.assertIn("reason=limit_return_unconfirmed", limit_branch)
        self.assertIn(
            'env_integer("CD1_LIMIT_MAX_HITS", 2, 2, 200000)', source
        )
        self.assertIn(
            'env_number("CD1_J1_LIMIT_MAX_TRAVEL", 0.70, 0.005, 1.50)',
            source,
        )
        self.assertIn(
            'env_number("CD1_J23_LIMIT_MAX_TRAVEL", 1.20, 0.005, 1.50)',
            source,
        )
        self.assertIn(
            'env_number("CD1_LIMIT_STALL_VELOCITY", 0.06, 0.001, 0.10)',
            source,
        )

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

    def test_isolator_never_passes_through_a_control60_only_active_frame(
        self,
    ) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        detection = source[
            source.index("bool has_active_control = false;"):
            source.index("// Start before the vendor's initialization frames")
        ]
        self.assertIn("units[index].control == 4", detection)
        self.assertIn("units[index].control == 60", detection)
        self.assertNotIn("treat_control60_as_active", detection)

    def test_isolator_latches_a_bad_command_checksum_before_send(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        validation = source.index("if (!joint_command_checksum_valid(original))")
        rewrite = source.index("rewrite_active_frame(rewritten.data())")
        real_send = source.index("result = function(", rewrite)

        self.assertLess(validation, rewrite)
        self.assertLess(validation, real_send)
        checksum_branch = source[validation:rewrite]
        self.assertIn("COMMAND_FRAME_CHECKSUM_FAIL_CLOSED", checksum_branch)
        self.assertIn("invalid_joint_command_latched.store", checksum_branch)
        self.assertIn("make_passive(units[index])", checksum_branch)
        self.assertIn("passive_frame_sent=%d", checksum_branch)
        self.assertIn("return passive_result", checksum_branch)
        latched_passive = source[
            source.index(
                "if (invalid_joint_command_latched.load",
                validation,
            ):rewrite
        ]
        self.assertIn("make_passive(units[index])", latched_passive)
        self.assertIn("return function(", latched_passive)
        self.assertIn(
            "exclusive_handshake_replay_failed.load",
            source[rewrite:real_send],
        )

    def test_wheel_obstacle_path_zeroes_the_group_before_reversing(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_factory_joint_isolator.cpp"
        ).read_text(encoding="utf-8")
        group = source[
            source.index("// J4 uses one coordinated group state"):
            source.index("        const int joint =", source.index("// J4 uses one coordinated group state"))
        ]
        self.assertIn("wheel_resistance_samples", group)
        self.assertIn("WHEEL_RESISTANCE_CANDIDATE", group)
        self.assertIn("WHEEL_GROUP_STOP_REQUEST", group)
        self.assertIn("action=zero_all", group)
        self.assertIn("wheel_stop_confirmed", group)
        self.assertIn("WHEEL_GROUP_REVERSE", group)
        self.assertLess(
            group.index("WHEEL_GROUP_STOP_REQUEST"),
            group.index("WHEEL_GROUP_REVERSE"),
        )
        self.assertIn("WHEEL_EMERGENCY_TORQUE", group)
        self.assertIn("WHEEL_GROUP_FEEDBACK_WAIT", group)
        self.assertIn("WHEEL_GROUP_FEEDBACK_MISSING", group)
        self.assertIn("WHEEL_GROUP_FEEDBACK_LOST", group)
        self.assertIn('env_number("CD1_WHEEL_SPEED", 1.0, 0.01, 3.0)', source)
        self.assertIn(
            'env_number("CD1_WHEEL_POSITION_OVERSPEED", 0.15, 0.02, 0.50)',
            source,
        )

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
