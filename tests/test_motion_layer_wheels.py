from __future__ import annotations

import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CONTROLLER = ROOT / "payload" / "cd1_motion_layer_wheel_controller.py"
LAUNCHER = ROOT / "tools" / "live_motion_layer_wheel_test.py"


class MotionLayerWheelTests(unittest.TestCase):
    def test_controller_has_no_global_sdk_execution_path(self) -> None:
        controller = CONTROLLER.read_text(encoding="utf-8")
        launcher = LAUNCHER.read_text(encoding="utf-8")
        self.assertIn("/STEER", controller)
        self.assertIn("/GAIT", controller)
        self.assertIn("/MOTION_STATE", controller)
        for forbidden in (
            "/MOTION_SDK_MODE",
            '"/SDK_MODE"',
            '"/JOINTS_CMD"',
            "StdSrvInt32",
            "call_motion_sdk",
            "external-service",
        ):
            self.assertNotIn(forbidden, controller)
            self.assertNotIn(forbidden, launcher)

    def test_all_unverified_motion_stages_are_locked(self) -> None:
        source = LAUNCHER.read_text(encoding="utf-8")
        self.assertIn("LIVE_MOVE_ENABLED = False", source)
        self.assertIn("LIVE_TOPIC_PROBE_ENABLED = False", source)
        self.assertIn("LIVE_ZERO_HOLD_ENABLED = False", source)
        self.assertIn("LIVE_CART_PROBE_ENABLED = False", source)
        self.assertIn("LIVE_CARGO_ENTRY_PROBE_ENABLED = False", source)
        self.assertIn("LIVE_CARGO_PROBE_ENABLED = False", source)
        self.assertIn("official_global_sdk_unsafe_on_s10_pro029", source)
        self.assertIn("no_verified_motion_route", source)
        self.assertIn("shared_motion_lock_not_released", source)
        self.assertIn(
            "state16_proven_not_a_controller_on_s10_pro029",
            source,
        )
        self.assertIn(
            "requires_per_round_shared_motion_authorization",
            source,
        )
        self.assertIn(
            "cargo_zero_entry_exit_not_yet_live_validated",
            source,
        )
        self.assertIn("Global\\\\Codex_CD1_Official_SDK_Motion", source)
        self.assertIn('RUNTIME_LOCK = "/run/lock/cd1-motion.lock"', source)
        self.assertIn("flock -n 9", source)
        self.assertIn("MOTION_LOCK_ACQUIRED host=103", source)
        self.assertIn("MOTION_LOCK_RELEASED host=103", source)

    def test_no_robot_file_deployment(self) -> None:
        source = LAUNCHER.read_text(encoding="utf-8")
        self.assertIn("stdin_text=source", source)
        self.assertIn("python3 -u -", source)
        for forbidden in (
            "sftp",
            "mkdir -p",
            "sed -i",
            "rm -rf",
            "systemctl restart",
        ):
            self.assertNotIn(forbidden, source)

    def test_cpu_and_memory_are_checked_before_motion(self) -> None:
        source = LAUNCHER.read_text(encoding="utf-8")
        self.assertIn("cpu_idle=$cpu_idle", source)
        self.assertIn("available_mb=$available", source)
        self.assertIn("int(idle) >= 25", source)
        self.assertIn("int(available) >= 2048", source)
        self.assertIn("--initial-feedback-timeout 15", source)

    def test_pseudo_motion_and_body_motion_are_guarded(self) -> None:
        source = CONTROLLER.read_text(encoding="utf-8")
        for required in (
            "reason=body_deviation",
            "reason=body_torque",
            "reason=wheel_overspeed",
            "reason=wheel_desync",
            "reason=insufficient_four_wheel_travel",
            "MOTION_LAYER_HIGH_LEVEL_ONLY",
            "gait_publish_enabled=",
            "MOTION_LAYER_FOUR_WHEEL_FEEDBACK_CONFIRMED",
            "MOTION_LAYER_SPEED_METRICS",
            "MOTION_LAYER_STABLE_TARGET_SPEED_CONFIRMED",
            "MOTION_LAYER_STOP_METRICS",
            "MOTION_LAYER_RELEASE_ZERO_METRICS",
            "MOTION_LAYER_ZERO_STOP_CONFIRMED",
            "MOTION_LAYER_FEEDBACK_STABILITY",
            "MOTION_LAYER_AXIS_RESULT",
            "gait_publish_count=",
            "steer_publish_count=",
            "MOTION_LAYER_COMMAND_PEERS_READY",
            "MOTION_LAYER_ACTIVE_FEEDBACK_PREFLIGHT",
            "CART_MODE_ENTRY_REFUSED",
            "CART_MODE_ENTRY_CONFIRMED",
            "CART_MODE_ENTRY_UNCONFIRMED",
            "CART_MODE_ENTRY_UNSTABLE",
            "CART_MODE_EXIT_CONFIRMED",
            "CART_MODE_EXIT_UNVERIFIED",
            "MOTION_LAYER_RELEASE_RESULT",
            "if not release_ok:",
            "reason=cart_mode_lost",
            "reason=cargo_mode_lost",
            "motion_state_publish_count=",
            "required_initial_state",
            "entry_wheel_overspeed",
            "MOTION_LAYER_RELEASE_ZERO_UNVERIFIED",
            "self.steer_publish_count > 0",
            "motion_sdk_call_count=",
            "sdk_mode_publish_count=0",
            "joints_cmd_publish_count=0",
            "nav_cmd_publish_count=0",
            "reason=body_axis_excursion",
            "fast_drop_estimate",
            "slow_drop_estimate",
            "TARGET_SPEED_MISMATCH",
            "TARGET_SPEED_DESYNC",
            "TARGET_SPEED_UNSTABLE",
            "STOP_UNVERIFIED",
            "MOTION_LAYER_RESULT",
            "wheel_ranges=",
            "CARGO_MODE_ENTRY_REFUSED",
            "CARGO_MODE_ENTRY_CONFIRMED",
            "CARGO_MODE_ENTRY_UNCONFIRMED",
            "CARGO_MODE_ENTRY_UNSTABLE",
            "CARGO_MODE_EXIT_CONFIRMED",
            "CARGO_MODE_EXIT_UNVERIFIED",
            "CARGO_ZERO_ENTRY_PROBE_CONFIRMED",
            "CARGO_ENTRY_AXIS_RESULT",
            "CARGO_EXIT_AXIS_RESULT",
            "entry_body_deviation",
            "entry_body_overspeed",
        ):
            self.assertIn(required, source)

    def test_topic_probe_is_high_level_only(self) -> None:
        controller = CONTROLLER.read_text(encoding="utf-8")
        launcher = LAUNCHER.read_text(encoding="utf-8")
        self.assertIn("motion_sdk_calls=0", controller)
        self.assertIn("sdk_mode_publish_count=0", controller)
        self.assertIn("joints_cmd_publish_count=0", controller)
        self.assertIn(
            'if args.stage == "topic-probe" or args.stage in CARGO_STAGES:',
            controller,
        )
        self.assertIn(
            "self.gait_publisher is None or gait_peers >= 1",
            controller,
        )
        self.assertIn('args.stage == "cart-probe"', launcher)
        self.assertIn("max_x_velocity = 0.001", launcher)
        self.assertIn("--required-initial-state 0 --cart-state 0x10", launcher)
        self.assertIn("--stand-state 1 --rl-state 17 --cargo-gait 0x5004", launcher)
        self.assertIn("--cargo-exit-state 4", launcher)
        self.assertIn(
            "'0x5004' if args.stage in "
            "('cargo-entry-probe', 'cargo-probe', 'move')",
            launcher,
        )


if __name__ == "__main__":
    unittest.main()
