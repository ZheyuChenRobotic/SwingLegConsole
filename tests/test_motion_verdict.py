from __future__ import annotations

import unittest

from controller.motion_verdict import evaluate_leg3_isolation


def make_log(
    ranges: dict[tuple[int, int], float],
    *,
    torques: dict[tuple[int, int], float] | None = None,
    extra: str = "",
) -> str:
    torques = torques or {}
    lines = ["ISOLATED_MOTION_BEGIN"]
    for leg in range(1, 5):
        for joint in range(1, 5):
            key = (leg, joint)
            lines.append(
                "SNIFF_RESULT "
                f"leg={leg} joint={joint} min=0 max={ranges.get(key, 0.001):.6f} "
                f"range={ranges.get(key, 0.001):.6f} "
                f"torque_abs_max={torques.get(key, 1.0):.6f}"
            )
    if extra:
        lines.append(extra)
    lines.append("NO_DEPLOY_RUNTIME_CLEAN rc=0")
    return "\n".join(lines)


class MotionVerdictTests(unittest.TestCase):
    def test_accepts_true_leg3_j1_isolation(self) -> None:
        verdict = evaluate_leg3_isolation(
            make_log({(3, 1): 0.080}),
            targets=(1,),
            minimum_target_range=0.050,
        )
        self.assertTrue(verdict.passed, verdict.reason)

    def test_rejects_target_without_motion(self) -> None:
        verdict = evaluate_leg3_isolation(
            make_log({(3, 1): 0.004}),
            targets=(1,),
            minimum_target_range=0.050,
        )
        self.assertFalse(verdict.passed)
        self.assertIn("target_no_motion", verdict.reason)

    def test_rejects_other_body_joint_pseudo_motion(self) -> None:
        verdict = evaluate_leg3_isolation(
            make_log({(3, 1): 0.080, (1, 1): 0.030}),
            targets=(1,),
            minimum_target_range=0.050,
        )
        self.assertFalse(verdict.passed)
        self.assertIn("multi_joint_pseudo_motion", verdict.reason)

    def test_rejects_any_j4_motion(self) -> None:
        verdict = evaluate_leg3_isolation(
            make_log({(3, 1): 0.080, (4, 4): 0.020}),
            targets=(1,),
            minimum_target_range=0.050,
        )
        self.assertFalse(verdict.passed)
        self.assertIn("j4_motion", verdict.reason)

    def test_accepts_coupled_leg3_j2_j3_only_when_both_move(self) -> None:
        verdict = evaluate_leg3_isolation(
            make_log({(3, 2): 0.060, (3, 3): 0.070}),
            targets=(2, 3),
            minimum_target_range=0.050,
        )
        self.assertTrue(verdict.passed, verdict.reason)

    def test_accepts_leg3_three_joint_combination_only_when_all_move(self) -> None:
        verdict = evaluate_leg3_isolation(
            make_log({(3, 1): 0.060, (3, 2): 0.070, (3, 3): 0.080}),
            targets=(1, 2, 3),
            minimum_target_range=0.050,
        )
        self.assertTrue(verdict.passed, verdict.reason)

        missing_j2 = evaluate_leg3_isolation(
            make_log({(3, 1): 0.060, (3, 2): 0.004, (3, 3): 0.080}),
            targets=(1, 2, 3),
            minimum_target_range=0.050,
        )
        self.assertFalse(missing_j2.passed)
        self.assertIn("leg=3 joint=2", missing_j2.reason)

    def test_contact_requires_confirmed_backoff(self) -> None:
        verdict = evaluate_leg3_isolation(
            make_log({(3, 1): 0.080}, extra="TORQUE_LIMIT_CONTACT"),
            targets=(1,),
            minimum_target_range=0.050,
            allow_contact_backoff=True,
        )
        self.assertFalse(verdict.passed)
        self.assertEqual("contact_without_confirmed_backoff", verdict.reason)


if __name__ == "__main__":
    unittest.main()
