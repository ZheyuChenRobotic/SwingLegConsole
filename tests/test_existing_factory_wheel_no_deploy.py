from __future__ import annotations

import unittest
from argparse import Namespace
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def load_module(name: str, relative: str):
    path = ROOT / relative
    spec = spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ExistingFactoryWheelNoDeployTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.factory = load_module(
            "existing_factory_for_wheel_tests",
            "tools/live_existing_factory_no_deploy.py",
        )
        cls.wheel = load_module(
            "existing_factory_wheel_no_deploy_tests",
            "tools/live_existing_factory_wheel_no_deploy.py",
        )

    @staticmethod
    def wheel_args(**overrides) -> Namespace:
        values = {
            "allow_wheel": True,
            "leg": 1,
            "legs_mask": 0x1,
            "target_joint": 4,
            "joints_mask": 0x8,
            "seconds": 4.0,
            "profile": "smoke",
            "feedback_mode": "raw",
            "exclusive_mode": "shared",
            "position_amplitude": 0.02,
            "position_frequency": 0.02,
            "trajectory_blend_seconds": 0.0,
            "active_command_burst": 1,
            "bypass_vendor_gain_gate": False,
            "hold_coupled_companion": False,
            "start_reverse": False,
            "torque_soft": 18.0,
            "torque_hard": 25.0,
            "wheel_speed": 0.05,
            "wheel_position_kp_leg1": 10,
            "wheel_position_kp_leg2": 10,
            "wheel_position_kp_leg3": 10,
            "wheel_position_kp_leg4": 10,
            "wheel_position_kd": 1,
            "wheel_position_max_error": 0.005,
            "wheel_position_overspeed": 0.15,
            "wheel_position_feedback_timeout": 0.20,
        }
        values.update(overrides)
        return Namespace(**values)

    def test_live_move_is_hard_locked_and_pc_mutex_is_required(self) -> None:
        source = (
            ROOT / "tools/live_existing_factory_wheel_no_deploy.py"
        ).read_text(encoding="utf-8")
        self.assertIn("LIVE_WHEEL_MOVE_ENABLED = False", source)
        self.assertIn("Global\\\\Codex_CD1_Official_SDK_Motion", source)
        self.assertIn("PC_MOTION_MUTEX_ACQUIRED", source)
        self.assertIn("PC_MOTION_MUTEX_RELEASED", source)
        self.assertIn("WHEEL_NO_DEPLOY_MOVE_REFUSED", source)

    def test_launcher_never_deploys_or_calls_global_sdk(self) -> None:
        source = (
            ROOT / "tools/live_existing_factory_wheel_no_deploy.py"
        ).read_text(encoding="utf-8")
        for forbidden in (
            "sftp.put",
            "g++ ",
            "mkdir -p",
            "sed -i",
            "mv -f",
            "/SDK_MODE",
            "/MOTION_SDK_MODE",
            "/JOINTS_CMD",
            "/NAV_CMD",
            "/MOTION_STATE",
            "/STEER",
            "/GAIT",
        ):
            self.assertNotIn(forbidden, source)
        self.assertIn("EXPECTED_HASHES", source)
        self.assertIn("persistent_hashes=4/4", source)
        self.assertIn("robot_files_changed=0", source)

    def test_single_wheel_script_selects_only_one_j4(self) -> None:
        script = self.factory.build_motion_script(self.wheel_args())
        self.assertIn("CD1_ISOLATE_LEG=1 CD1_LEGS_MASK=1", script)
        self.assertIn(
            "CD1_ISOLATE_JOINT=4 CD1_TARGET_JOINT=4 CD1_JOINTS_MASK=8",
            script,
        )
        self.assertIn("CD1_PRESERVE_UNSELECTED_CONTROL_CODES=0", script)
        self.assertIn("CD1_WHEEL_POSITION_SERVO=1", script)
        self.assertIn("CD1_WHEEL_ALTERNATE=0", script)
        self.assertIn("CD1_WHEEL_SPEED=0.050", script)
        self.assertIn("CD1_WHEEL_POSITION_KP_LEG1=10", script)
        self.assertIn("CD1_WHEEL_POSITION_KD=1", script)
        self.assertIn("CD1_WHEEL_POSITION_MAX_ERROR=0.0050", script)
        self.assertIn("CD1_WHEEL_POSITION_OVERSPEED=0.150", script)
        self.assertIn("CD1_WHEEL_POSITION_FEEDBACK_TIMEOUT=0.200", script)
        self.assertIn("exec 9< /run/lock/cd1-motion.lock", script)
        self.assertNotIn("exec 9<> /run/lock/cd1-motion.lock", script)

    def test_body_route_still_rejects_j4_without_explicit_wheel_capability(self) -> None:
        args = self.wheel_args(allow_wheel=False)
        with self.assertRaisesRegex(ValueError, "J4 is forbidden"):
            self.factory.build_motion_script(args)

    def test_wheel_route_rejects_body_joint_or_mixed_joint_mask(self) -> None:
        with self.assertRaisesRegex(ValueError, "only J4"):
            self.factory.build_motion_script(
                self.wheel_args(target_joint=1, joints_mask=0x1)
            )
        with self.assertRaisesRegex(ValueError, "only J4"):
            self.factory.build_motion_script(self.wheel_args(joints_mask=0x9))

    @staticmethod
    def sniff_line(
        leg: int,
        joint: int,
        travel: float,
        torque: float = 0.1,
        velocity: float = 0.06,
    ) -> str:
        return (
            f"SNIFF_RESULT leg={leg} joint={joint} min=0.000000 "
            f"max={travel:.6f} range={travel:.6f} "
            f"torque_abs_max={torque:.6f} velocity_abs_max={velocity:.6f} "
            f"velocity_signed_avg=0.050000 velocity_abs_avg=0.050000 "
            "velocity_abs_avg_under10=0.050000 velocity_outliers_gt10=0/20"
        )

    def valid_output(self) -> str:
        lines = [
            "ISOLATED_MOTION_BEGIN legs_mask=1 joints_mask=8",
            "WHEEL_POSITION_PROFILE target_speed=0.050",
            "ISOLATOR_ARMED feedback_mask=0xffff other_joints=passive",
            "WHEEL_POSITION_SAMPLE elapsed=0.250 leg=1",
            "ISOLATED_MOTION_END legs_mask=1 joints_mask=8",
            "NO_DEPLOY_RUNTIME_CLEAN rc=124",
        ]
        for leg in range(1, 5):
            for joint in range(1, 5):
                travel = 0.080 if (leg, joint) == (1, 4) else 0.001
                lines.append(self.sniff_line(leg, joint, travel))
        return "\n".join(lines)

    def test_single_wheel_verdict_requires_motion_and_sixteen_axis_isolation(self) -> None:
        passed, summary = self.wheel.evaluate_single_wheel(
            self.valid_output(),
            leg=1,
            minimum_travel=0.02,
            body_limit=0.01,
            other_wheel_limit=0.01,
            torque_limit=5.0,
            overspeed_limit=0.15,
        )
        self.assertTrue(passed, summary)
        self.assertIn("axes=16/16", summary)
        self.assertIn("reasons=none", summary)

    def test_single_wheel_verdict_rejects_body_pseudo_isolation_and_overspeed(self) -> None:
        bad = self.valid_output().replace(
            self.sniff_line(2, 1, 0.001),
            self.sniff_line(2, 1, 0.020),
        ).replace(
            self.sniff_line(1, 4, 0.080),
            self.sniff_line(1, 4, 0.080, velocity=0.25),
        )
        passed, summary = self.wheel.evaluate_single_wheel(
            bad,
            leg=1,
            minimum_travel=0.02,
            body_limit=0.01,
            other_wheel_limit=0.01,
            torque_limit=5.0,
            overspeed_limit=0.15,
        )
        self.assertFalse(passed)
        self.assertIn("body_range=0.020000>0.010000", summary)
        self.assertIn("target_velocity=0.250000>0.150000", summary)


if __name__ == "__main__":
    unittest.main()
