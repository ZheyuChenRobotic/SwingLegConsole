from __future__ import annotations

import unittest
from unittest.mock import patch

from tools import run_verified_leg1_j3_baseline as baseline


class VerifiedLeg1J3BaselineTests(unittest.TestCase):
    def test_default_refuses_motion(self) -> None:
        with patch.object(baseline, "run_bridge") as run_bridge:
            code = baseline.main([])
        self.assertEqual(code, 2)
        run_bridge.assert_not_called()

    def test_execute_uses_the_frozen_accepted_profile(self) -> None:
        with patch.object(baseline, "run_bridge", return_value=0) as run_bridge:
            code = baseline.main(
                ["--execute", "--identity-host", "10.21.41.1"]
            )
        self.assertEqual(code, 0)
        arguments = run_bridge.call_args.args[0]
        self.assertEqual(arguments[arguments.index("--seconds") + 1], "20")
        self.assertEqual(arguments[arguments.index("--leg") + 1], "1")
        self.assertEqual(arguments[arguments.index("--target-joint") + 1], "3")
        self.assertEqual(arguments[arguments.index("--joints-mask") + 1], "0x6")
        self.assertEqual(
            arguments[arguments.index("--position-amplitude") + 1], "0.50"
        )
        self.assertEqual(
            arguments[arguments.index("--position-frequency") + 1], "0.10"
        )
        self.assertIn("--hold-coupled-companion", arguments)
        self.assertIn("--start-reverse", arguments)
        self.assertEqual(
            arguments[arguments.index("--feedback-owner") + 1],
            "streamed-writer",
        )
        self.assertEqual(
            arguments[arguments.index("--exclusive-mode") + 1], "pause"
        )
        self.assertEqual(arguments[arguments.index("--torque-soft") + 1], "14")
        self.assertEqual(arguments[arguments.index("--torque-hard") + 1], "20")


if __name__ == "__main__":
    unittest.main()
