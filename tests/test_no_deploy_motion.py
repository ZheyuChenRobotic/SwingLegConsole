from __future__ import annotations

import unittest
from argparse import Namespace
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path


class ExistingFactoryNoDeployTests(unittest.TestCase):
    @staticmethod
    def _load_factory_module():
        path = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        )
        spec = spec_from_file_location("live_existing_factory_no_deploy_test", path)
        assert spec is not None and spec.loader is not None
        module = module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    @staticmethod
    def _factory_args(**overrides):
        values = {
            "seconds": 10.0,
            "feedback_mode": "raw",
            "profile": "smoke",
            "exclusive_mode": "shared",
            "limit_speed": 0.10,
            "max_travel": 0.80,
            "approach_seconds": 8.0,
            "torque_soft": 18.0,
            "torque_hard": 25.0,
            "trajectory_blend_seconds": 2.0,
            "active_command_burst": 1,
        }
        values.update(overrides)
        return Namespace(**values)

    def test_robot_persistent_directory_is_not_modified(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        for forbidden in (
            "sftp.put",
            "g++ ",
            "sed -i",
            "mkdir -p",
            "mv -f",
            "rm -rf",
            ".write_text(",
        ):
            self.assertNotIn(forbidden, source)
        self.assertIn("/home/user/swing-leg-test", source)
        self.assertIn("EXPECTED_HASHES", source)
        self.assertIn("enable_legs_mask=0x1", source)

    def test_only_runtime_feedback_snapshot_is_removed(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn("/run/lock/cd1-motion.lock", source)
        self.assertIn("exec 9< {shlex.quote(RUNTIME_LOCK)}", source)
        self.assertNotIn("exec 9<> {shlex.quote(RUNTIME_LOCK)}", source)
        self.assertIn("MOTION_LOCK_INVALID", source)
        self.assertIn("if test -e", source)
        self.assertIn("/dev/shm/cd1_joint_feedback_v1", source)
        self.assertIn("NO_DEPLOY_RUNTIME_CLEAN", source)
        self.assertIn("sudo -S -p '' sh -c", source)
        self.assertNotIn("systemctl restart", source)
        self.assertIn("systemctl stop motion_master.service", source)
        self.assertIn("systemctl start motion_master.service", source)

    def test_leg_one_j1_limit_profile_is_feedback_guarded(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        for required in (
            "CD1_LEGS_MASK={legs_mask}",
            "CD1_JOINTS_MASK={joints_mask}",
            "CD1_USE_FEEDBACK_CENTER=",
            "CD1_BODY_KP=1000",
            "CD1_BODY_KD=50",
            "CD1_BODY_TORQUE_FF=0",
            "profile == \"smoke\"",
            "CD1_J1_ONE_SIDED=1",
            "CD1_POSITION_AMPLITUDE={position_amplitude:.3f}",
            "CD1_LIMIT_BOUNCE=1",
            "CD1_LIMIT_CONTACT_FRAMES=3",
            "CD1_TORQUE_GUARD=1",
            "CD1_TORQUE_GUARD_FEEDBACK_TIMEOUT=0.75",
            "CD1_REQUIRE_EXCLUSIVE_GATE=1",
            "CD1_REPLAY_HANDSHAKE_AFTER_GATE={replay_handshake}",
            "EXCLUSIVE_CONTROL_READY motion_master=stopped",
            "EXCLUSIVE_CONTROL_RESTORED motion_master=started",
        ):
            self.assertIn(required, source)
        self.assertIn(
            "raw_feedback_fallback = 0 if bridge_enabled else 1",
            source,
        )
        self.assertIn(
            "CD1_RAW_FEEDBACK_FALLBACK={raw_feedback_fallback}",
            source,
        )
        self.assertIn("chown 0:0", source)
        self.assertIn("ROS_FEEDBACK_HANDOFF_OWNER owner=root", source)
        self.assertIn("ROS_FEEDBACK_BRIDGE_RUNTIME_CLEAN owner=root", source)

    def test_dry_run_is_exact_hash_bound_and_never_reuses_move_whitelist(self) -> None:
        module = self._load_factory_module()
        self.assertIn("swing_leg_run.ini", module.S10_26_DRY_RUN_ONLY_HASHES)
        self.assertNotEqual(
            module.S10_26_DRY_RUN_ONLY_HASHES,
            module.EXPECTED_HASHES,
        )
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn('choices=("preflight", "dry-run", "move")', source)
        self.assertIn("dry_run_identity_preflight", source)
        self.assertIn("dry_run_postflight", source)
        self.assertIn("NO_DEPLOY_DRY_RUN_OK outbound_ecan=blocked", source)
        self.assertIn("LIVE_LEGACY_DRY_RUN_ENABLED = False", source)
        self.assertIn("NO_DEPLOY_DRY_RUN_REFUSED", source)
        self.assertIn("LIVE_FACTORY_MOVE_ENABLED = False", source)
        self.assertIn("NO_DEPLOY_MOVE_REFUSED", source)

    def test_dry_run_explicitly_suppresses_all_outbound_ecan_frames(self) -> None:
        module = self._load_factory_module()
        dry_script = module.build_motion_script(self._factory_args(dry_run=True))
        normal_script = module.build_motion_script(self._factory_args())
        self.assertIn("CD1_DRY_RUN=1", dry_script)
        self.assertIn("CD1_DRY_RUN=0", normal_script)
        self.assertIn("CD1_REQUIRE_EXCLUSIVE_GATE=1", dry_script)
        self.assertIn("NO_DEPLOY_RUNTIME_CLEAN", dry_script)
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn("PC_MOTION_MUTEX_ACQUIRED", source)
        self.assertIn("PC_MOTION_MUTEX_RELEASED", source)
        self.assertIn('if args.stage != "preflight":', source)

    def test_leg_three_j1_script_selects_only_leg_three_j1(self) -> None:
        module = self._load_factory_module()
        script = module.build_motion_script(
            self._factory_args(
                leg=3,
                target_joint=1,
                joints_mask=0x1,
                position_amplitude=0.08,
                position_frequency=0.05,
            )
        )
        self.assertIn("CD1_ISOLATE_LEG=3 CD1_LEGS_MASK=4", script)
        self.assertIn(
            "CD1_ISOLATE_JOINT=1 CD1_TARGET_JOINT=1 CD1_JOINTS_MASK=1",
            script,
        )
        self.assertIn("CD1_POSITION_AMPLITUDE=0.080", script)
        self.assertIn("CD1_POSITION_FREQUENCY=0.050", script)
        self.assertNotIn("CD1_ISOLATE_LEG=1 CD1_LEGS_MASK=1", script)

    def test_factory_selection_rejects_j4_and_multiple_legs(self) -> None:
        module = self._load_factory_module()
        with self.assertRaisesRegex(ValueError, "J1/J2/J3"):
            module.build_motion_script(
                self._factory_args(
                    leg=3,
                    target_joint=1,
                    joints_mask=0x9,
                )
            )
        with self.assertRaisesRegex(ValueError, "J4 is forbidden"):
            module.build_motion_script(
                self._factory_args(
                    leg=3,
                    target_joint=4,
                )
            )

    def test_ros_bridge_exposes_leg_three_small_motion_arguments(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_ros_feedback_bridge_no_deploy.py"
        ).read_text(encoding="utf-8")
        for required in (
            '"--leg"',
            '"--target-joint"',
            '"--joints-mask"',
            '"--position-amplitude"',
            '"--position-frequency"',
            '"--active-command-burst"',
            '"--minimum-target-range"',
            '"--feedback-owner"',
            '"--exclusive-mode"',
            "leg=args.leg",
            "target_joint=args.target_joint",
            "joints_mask=joints_mask",
            "evaluate_leg3_isolation(",
            "maximum_target_torque=args.torque_hard",
            "NEW_DOG_LEG{args.leg}_J{args.target_joint}_RESULT",
            "Global\\\\Codex_CD1_Official_SDK_Motion",
            "PC_MOTION_MUTEX_ACQUIRED",
            "PC_MOTION_MUTEX_RELEASED",
            "BRIDGE_SHM_SNAPSHOT skipped=move",
            "ROS_FEEDBACK_BRIDGE_RUNTIME_CLEAN owner=root",
            "ROS_FEEDBACK_BRIDGE_ROOT_CLEAN",
            "sudo -S -p '' sh -c",
            "ros_bridge_direct",
            "ROS_FEEDBACK_STREAM_DIRECT_ACTIVE source=streamed_writer",
            "ISOLATOR_FEEDBACK_SHARED_ACTIVE valid=0xffff",
            "feedback_owner={args.feedback_owner}",
        ):
            self.assertIn(required, source)
        self.assertNotIn("/SDK_MODE", source)
        self.assertNotIn("/JOINTS_CMD", source)

    def test_ros_feedback_source_logs_low_rate_leg_three_coordination_samples(
        self,
    ) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_ros_feedback_udp_source.py"
        ).read_text(encoding="utf-8")
        self.assertIn("ROS_FEEDBACK_SAMPLE", source)
        self.assertIn("now - self.last_leg3_sample_log >= 0.25", source)
        for joint in range(1, 5):
            self.assertIn(f"j{joint}_position=", source)
            self.assertIn(f"j{joint}_torque=", source)

    def test_direct_writer_mode_never_hands_off_to_raw_sniffer(self) -> None:
        module = self._load_factory_module()
        script = module.build_motion_script(
            self._factory_args(
                feedback_mode="ros_bridge_direct",
                leg=3,
                target_joint=1,
                joints_mask=0x1,
                position_amplitude=0.08,
                position_frequency=0.05,
            )
        )
        self.assertIn(
            "ROS_FEEDBACK_STREAM_DIRECT_ACTIVE source=streamed_writer",
            script,
        )
        self.assertIn("CD1_RAW_FEEDBACK_FALLBACK=0", script)
        self.assertNotIn(
            f"touch {module.BRIDGE_HANDOFF}",
            script,
        )
        self.assertNotIn(
            f"{module.REMOTE_SNIFFER} --sniff",
            script,
        )

    def test_gain_gate_bypass_is_only_available_for_direct_writer_j1(self) -> None:
        module = self._load_factory_module()
        direct = module.build_motion_script(
            self._factory_args(
                feedback_mode="ros_bridge_direct",
                leg=3,
                target_joint=1,
                joints_mask=0x1,
                position_amplitude=0.08,
                position_frequency=0.05,
                bypass_vendor_gain_gate=True,
            )
        )
        self.assertIn("CD1_BYPASS_VENDOR_GAIN_GATE=1", direct)
        with self.assertRaisesRegex(ValueError, "direct-writer smoke J1"):
            module.build_motion_script(
                self._factory_args(
                    feedback_mode="ros_bridge",
                    leg=3,
                    target_joint=1,
                    joints_mask=0x1,
                    bypass_vendor_gain_gate=True,
                )
            )

    def test_vendor_command_center_is_a_pause_only_j1_diagnostic(self) -> None:
        module = self._load_factory_module()
        direct = module.build_motion_script(
            self._factory_args(
                feedback_mode="ros_bridge_direct",
                exclusive_mode="pause",
                leg=1,
                target_joint=1,
                joints_mask=0x1,
                bypass_vendor_gain_gate=True,
                use_vendor_command_center=True,
            )
        )
        self.assertIn("CD1_USE_FEEDBACK_CENTER=0", direct)
        with self.assertRaisesRegex(ValueError, "vendor command center"):
            module.build_motion_script(
                self._factory_args(
                    feedback_mode="ros_bridge_direct",
                    exclusive_mode="shared",
                    leg=1,
                    target_joint=1,
                    joints_mask=0x1,
                    bypass_vendor_gain_gate=True,
                    use_vendor_command_center=True,
                )
            )

    def test_factory_trajectory_preserves_only_the_selected_vendor_j1(self) -> None:
        module = self._load_factory_module()
        direct = module.build_motion_script(
            self._factory_args(
                feedback_mode="ros_bridge_direct",
                exclusive_mode="pause",
                leg=1,
                target_joint=1,
                joints_mask=0x1,
                use_factory_trajectory=True,
            )
        )
        self.assertIn("CD1_USE_FACTORY_TRAJECTORY=1", direct)
        self.assertIn("CD1_LEGS_MASK=1", direct)
        self.assertIn("CD1_JOINTS_MASK=1", direct)

    def test_smoke_profile_can_reduce_trajectory_blend_without_changing_selection(
        self,
    ) -> None:
        module = self._load_factory_module()
        script = module.build_motion_script(
            self._factory_args(
                feedback_mode="ros_bridge_direct",
                leg=1,
                target_joint=1,
                joints_mask=0x1,
                position_amplitude=0.12,
                position_frequency=0.10,
                trajectory_blend_seconds=0.0,
            )
        )
        self.assertIn("CD1_TRAJECTORY_BLEND_SECONDS=0.000", script)
        self.assertIn("CD1_LEGS_MASK=1", script)
        self.assertIn("CD1_JOINTS_MASK=1", script)
        self.assertIn("CD1_J23_KP=1000 CD1_J23_KD=50", script)

    def test_large_diagnostic_amplitude_is_bounded_at_one_radian(self) -> None:
        module = self._load_factory_module()
        script = module.build_motion_script(
            self._factory_args(
                feedback_mode="ros_bridge_direct",
                leg=1,
                target_joint=2,
                joints_mask=0x2,
                position_amplitude=1.0,
                position_frequency=0.10,
            )
        )
        self.assertIn("CD1_POSITION_AMPLITUDE=1.000", script)
        with self.assertRaisesRegex(ValueError, "1.00 rad"):
            module.build_motion_script(
                self._factory_args(position_amplitude=1.01)
            )

    def test_j2_can_move_while_j3_holds_its_relative_angle(self) -> None:
        module = self._load_factory_module()
        script = module.build_motion_script(
            self._factory_args(
                feedback_mode="ros_bridge_direct",
                leg=1,
                target_joint=2,
                joints_mask=0x6,
                position_amplitude=1.0,
                position_frequency=0.10,
                hold_coupled_companion=True,
            )
        )
        self.assertIn("CD1_ISOLATE_JOINT=2", script)
        self.assertIn("CD1_JOINTS_MASK=6", script)
        self.assertIn("CD1_HOLD_SELECTED_LEG_COMPANIONS=1", script)

    def test_j2_can_reproduce_the_historically_successful_reverse_direction(
        self,
    ) -> None:
        module = self._load_factory_module()
        script = module.build_motion_script(
            self._factory_args(
                feedback_mode="ros_bridge_direct",
                leg=1,
                target_joint=2,
                joints_mask=0x2,
                position_amplitude=1.0,
                position_frequency=0.10,
                start_reverse=True,
            )
        )
        self.assertIn("CD1_START_REVERSE=1", script)
        self.assertIn("CD1_JOINTS_MASK=2", script)
        self.assertIn("CD1_HOLD_SELECTED_LEG_COMPANIONS=0", script)

    def test_companion_hold_rejects_a_single_slot_mask(self) -> None:
        module = self._load_factory_module()
        with self.assertRaisesRegex(ValueError, "joints_mask 0x6"):
            module.build_motion_script(
                self._factory_args(
                    leg=1,
                    target_joint=2,
                    joints_mask=0x2,
                    hold_coupled_companion=True,
                )
            )

    def test_limit_profile_has_one_moving_target_only(self) -> None:
        module = self._load_factory_module()
        j1 = module.build_motion_script(
            self._factory_args(
                profile="limit",
                leg=3,
                target_joint=1,
                joints_mask=0x1,
            )
        )
        self.assertIn("CD1_LIMIT_BOUNCE=1", j1)
        self.assertIn("CD1_LEGS_MASK=4", j1)
        self.assertIn("CD1_JOINTS_MASK=1", j1)

        held_j3 = module.build_motion_script(
            self._factory_args(
                profile="limit",
                leg=3,
                target_joint=3,
                joints_mask=0x6,
                hold_coupled_companion=True,
            )
        )
        self.assertIn("CD1_TARGET_JOINT=3 CD1_JOINTS_MASK=6", held_j3)
        self.assertIn("CD1_HOLD_SELECTED_LEG_COMPANIONS=1", held_j3)
        self.assertIn("CD1_LIMIT_BOUNCE=1", held_j3)

        with self.assertRaisesRegex(ValueError, "one moving target only"):
            module.build_motion_script(
                self._factory_args(
                    profile="limit",
                    leg=3,
                    target_joint=1,
                    joints_mask=0x3,
                )
            )
        with self.assertRaisesRegex(ValueError, "one moving target only"):
            module.build_motion_script(
                self._factory_args(
                    profile="limit",
                    leg=3,
                    target_joint=2,
                    joints_mask=0x6,
                    hold_coupled_companion=False,
                )
            )

    def test_active_command_burst_is_bounded_and_forwarded(self) -> None:
        module = self._load_factory_module()
        script = module.build_motion_script(
            self._factory_args(
                feedback_mode="ros_bridge_direct",
                leg=3,
                target_joint=1,
                joints_mask=0x1,
                position_amplitude=0.08,
                position_frequency=0.05,
                active_command_burst=2,
            )
        )
        self.assertIn("CD1_ACTIVE_COMMAND_BURST=2", script)
        with self.assertRaisesRegex(ValueError, "active_command_burst"):
            module.build_motion_script(
                self._factory_args(
                    leg=3,
                    target_joint=1,
                    joints_mask=0x1,
                    active_command_burst=3,
                )
            )

    def test_ros_bridge_can_request_supervised_pause_without_stop_mode(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_ros_feedback_bridge_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn('choices=("shared", "pause")', source)
        self.assertIn("exclusive_mode=args.exclusive_mode", source)
        self.assertIn("if not 4.0 <= args.seconds <= 30.0", source)
        self.assertNotIn("move requires at least 8 seconds", source)
        self.assertIn("source.finish(args.seconds + 15.0)", source)
        self.assertIn("--watch-leg {args.leg}", source)
        self.assertIn("--watch-joint {args.target_joint}", source)
        self.assertIn('"--profile"', source)
        self.assertIn("profile=args.profile", source)
        self.assertIn('"--limit-speed"', source)
        self.assertIn("limit_speed=args.limit_speed", source)
        self.assertIn("validate_body_profile_selection(", source)

    def test_feedback_process_check_verifies_the_executable(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn("readlink -f /proc/$candidate/exe", source)
        self.assertIn("sniffer_busy", source)
        self.assertIn("/tmp/cd1_factory_isolator.ready", source)
        self.assertIn("/tmp/cd1_factory_isolator.go", source)
        self.assertIn("--exclusive-mode", source)
        self.assertIn('choices=("shared", "pause", "stop")', source)
        self.assertIn("SHARED_CONTROL_READY motion_master=active", source)
        self.assertIn("CD1_REPLAY_HANDSHAKE_AFTER_GATE={replay_handshake}", source)

    def test_rejected_preflight_has_read_only_diagnostics(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn("DIAG_SERVICES", source)
        self.assertIn("DIAG_RUNTIME", source)
        self.assertIn("DIAG_RESOURCES", source)
        self.assertIn("DIAG_HASHES", source)
        self.assertIn("journalctl -b -u motion_master.service", source)
        self.assertIn("All critical errors resolved", source)
        self.assertIn("CD1_BYPASS_VENDOR_GAIN_GATE", source)

    def test_resource_gate_uses_cross_model_cpu_headroom(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn("cpu_idle=$(vmstat 1 2", source)
        self.assertIn("idle >= 25.0", source)
        self.assertIn("available_mb", source)

    def test_feedback_preflight_adapts_between_ros_and_raw_bus(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn("ROS_FEEDBACK_PREFLIGHT_UNAVAILABLE", source)
        self.assertIn("FEEDBACK_PREFLIGHT_OK source=raw_bus joints=16", source)
        self.assertIn("RAW_FEEDBACK_RUNTIME_CLEAN", source)
        self.assertIn("FEEDBACK_PREFLIGHT_DEFERRED", source)
        self.assertIn("source=guarded_vendor_init active_frames=blocked", source)

    def test_runtime_recovery_changes_no_persistent_robot_file(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "recover_cd1_runtime_feedback.py"
        ).read_text(encoding="utf-8")
        self.assertIn("systemctl restart motion_master.service", source)
        self.assertIn("/run/lock/cd1-motion.lock", source)
        self.assertIn('"--execute"', source)
        self.assertIn("refusing runtime restart without --execute", source)
        for forbidden in ("sftp", "sed -i", "rm -rf", "g++ ", "mv -f"):
            self.assertNotIn(forbidden, source)

    def test_joint_test_state_inspection_is_strictly_read_only(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "inspect_joint_test_state_no_deploy.py"
        ).read_text(encoding="utf-8")
        for required in (
            "JOINT_TEST_ROS_INTERFACES",
            "MOTION_MASTER_JOINT_TEST_SYMBOLS",
            "POLICY_JOINT_TEST_SYMBOLS",
            "JOINT_TEST_CONFIG_REFERENCES",
        ):
            self.assertIn(required, source)
        for forbidden in (
            "ros2 topic pub",
            "ros2 service call",
            "systemctl ",
            "rm -",
            "mv ",
            "g++ ",
            "sftp",
        ):
            self.assertNotIn(forbidden, source)

    def test_discovered_wifi_entry_can_replace_hardcoded_internal_host(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_existing_factory_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn("--identity-host", source)
        self.assertIn("connect_identity_host(args.identity_host)", source)

    def test_sdk_fallback_is_streamed_and_not_uploaded(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "tools"
            / "live_streamed_sdk_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn("python3 -u -", source)
        self.assertIn("stdin_text=source", source)
        self.assertIn("STREAMED_SDK_ACCEPTED", source)
        self.assertIn("Publisher count:", source)
        for forbidden in ("sftp", "sed -i", "mkdir -p", "mv -f", "rm -rf"):
            self.assertNotIn(forbidden, source)


if __name__ == "__main__":
    unittest.main()
