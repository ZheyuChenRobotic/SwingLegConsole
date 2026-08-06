from __future__ import annotations

import unittest
from pathlib import Path

from tools.live_existing_factory_no_deploy import (
    BRIDGE_HANDOFF,
    BRIDGE_RELEASED,
    RUNTIME_FEEDBACK,
)
from tools.live_feedback_handoff_probe_no_deploy import build_handoff_probe_script


ROOT = Path(__file__).resolve().parents[1]


class FeedbackHandoffProbeTests(unittest.TestCase):
    def test_probe_holds_shared_lock_and_requires_real_handoff(self) -> None:
        script = build_handoff_probe_script(4.0)
        self.assertIn("/run/lock/cd1-motion.lock", script)
        self.assertIn("HANDOFF_PROBE_LOCK_ACQUIRED", script)
        self.assertIn("ROS_FEEDBACK_WRITER", (ROOT / "payload/cd1_ros_feedback_shm_writer.py").read_text(encoding="utf-8"))
        self.assertIn("old_sequence", script)
        self.assertIn("new_sequence", script)
        self.assertIn("sequence_stalled", script)
        self.assertIn("result_count", script)
        self.assertIn("incomplete_16_axis_results", script)
        self.assertIn("readlink -f /proc/$candidate/exe", script)
        self.assertIn("stage=sniffer_busy", script)
        self.assertIn("/proc/sys/fs/protected_regular", script)
        self.assertIn("chown 0:0", script)
        self.assertIn("before_owner", script)
        self.assertIn("after_owner", script)

    def test_probe_never_starts_a_motion_sender(self) -> None:
        source = (ROOT / "tools/live_feedback_handoff_probe_no_deploy.py").read_text(
            encoding="utf-8"
        )
        forbidden = (
            "swing_leg_run",
            "/SDK_MODE",
            "/MOTION_SDK_MODE",
            "/JOINTS_CMD",
            "/NAV_CMD",
            "ros2 topic pub",
            "AutoSetHome",
        )
        for marker in forbidden:
            with self.subTest(marker=marker):
                if marker == "swing_leg_run":
                    self.assertIn("pgrep -x swing_leg_run", source)
                    self.assertNotIn("REMOTE_FACTORY", source)
                else:
                    self.assertNotIn(marker, source)
        self.assertIn("command_publish=0", source)
        self.assertIn("sdk_call=0", source)
        self.assertIn("vendor_motion=0", source)

    def test_probe_cleans_all_runtime_objects(self) -> None:
        source = (ROOT / "tools/live_feedback_handoff_probe_no_deploy.py").read_text(
            encoding="utf-8"
        )
        self.assertIn("HANDOFF_PROBE_RUNTIME_CLEAN", source)
        self.assertIn("HANDOFF_PROBE_ROOT_FINAL_CLEAN", source)
        self.assertIn("sudo -S -p '' sh -c", source)
        self.assertEqual(RUNTIME_FEEDBACK, "/dev/shm/cd1_joint_feedback_v1")
        self.assertEqual(BRIDGE_HANDOFF, "/tmp/cd1_ros_feedback_bridge.handoff")
        self.assertEqual(BRIDGE_RELEASED, "/tmp/cd1_ros_feedback_bridge.released")


if __name__ == "__main__":
    unittest.main()
