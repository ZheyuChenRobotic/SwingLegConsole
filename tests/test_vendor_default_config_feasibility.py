from __future__ import annotations

import unittest
from unittest.mock import patch

from tools.live_vendor_default_config_feasibility import (
    FeasibilityPlan,
    companion_feedback_script,
    ensure_runtime_lock_script,
    identity_preflight_script,
    invocation_script,
    main,
    postflight_script,
)


class VendorDefaultConfigFeasibilityTests(unittest.TestCase):
    def test_default_is_explicitly_non_motion(self) -> None:
        with patch("tools.live_vendor_default_config_feasibility.connect") as connect:
            self.assertEqual(main([]), 2)
        connect.assert_not_called()

    def test_preflight_is_hash_bound_low_gain_and_no_persistent_write(self) -> None:
        script = identity_preflight_script(FeasibilityPlan())
        self.assertIn("53387918e6d32255", script)
        self.assertIn("369432a67e02e136", script)
        self.assertIn("kp", script)
        self.assertIn("swing_freq", script)
        self.assertIn("mask", script)
        for forbidden in (
            "systemctl stop",
            "systemctl restart",
            "mkdir",
            "touch ",
            "rm -",
            "mv ",
            "LD_PRELOAD",
        ):
            self.assertNotIn(forbidden, script)

    def test_invocation_passes_zero_runner_arguments_and_no_preload(self) -> None:
        script = invocation_script(FeasibilityPlan(seconds=12))
        self.assertIn("sudo -S -p '' ./swing_leg_run", script)
        self.assertIn("argv_count=0", script)
        self.assertIn("timeout --signal=INT --kill-after=3s 12s", script)
        self.assertNotIn("LD_PRELOAD", script)
        self.assertNotIn("systemctl", script)
        self.assertNotIn("swing_leg_run.ini", script)

    def test_missing_lock_recovery_only_creates_the_reboot_volatile_lock(self) -> None:
        script = ensure_runtime_lock_script()
        self.assertIn("/run/lock/cd1-motion.lock", script)
        self.assertIn("install -m 0664 -o user -g user /dev/null", script)
        self.assertIn("test ! -L", script)
        self.assertNotIn("swing-leg-test", script)
        self.assertNotIn("rm -", script)
        self.assertNotIn("systemctl", script)

    def test_companion_and_postflight_never_publish_or_restart(self) -> None:
        for script in (companion_feedback_script(), postflight_script()):
            self.assertNotIn("ros2 topic pub", script)
            self.assertNotIn("ros2 service call", script)
            self.assertNotIn("systemctl stop", script)
            self.assertNotIn("systemctl restart", script)

    def test_whole_leg_acknowledgement_is_required_before_connection(self) -> None:
        with patch("tools.live_vendor_default_config_feasibility.connect") as connect:
            self.assertEqual(main(["--execute"]), 2)
        connect.assert_not_called()

    def test_recorded_critical_failure_hard_locks_repeat_execution(self) -> None:
        with patch("tools.live_vendor_default_config_feasibility.connect") as connect:
            self.assertEqual(
                main(["--execute", "--acknowledge-whole-leg"]),
                2,
            )
        connect.assert_not_called()


if __name__ == "__main__":
    unittest.main()
