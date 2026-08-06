from __future__ import annotations

import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CONTROLLER = ROOT / "payload" / "cd1_four_wheel_memory_controller.py"
LAUNCHER = ROOT / "tools" / "live_streamed_four_wheel_slow.py"


class StreamedFourWheelTests(unittest.TestCase):
    def test_official_sdk_node_and_stdin_only(self) -> None:
        source = LAUNCHER.read_text(encoding="utf-8")
        self.assertIn('str(settings["host"])', source)
        self.assertIn('str(settings["identity_host"])', source)
        self.assertIn("identity_preflight", source)
        self.assertIn("sdk_preflight", source)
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

    def test_read_only_stage_has_no_command_publisher_or_service_clients(
        self,
    ) -> None:
        source = CONTROLLER.read_text(encoding="utf-8")
        self.assertIn("if not args.read_only:", source)
        self.assertIn("READ_ONLY_OK command_topics_published=0", source)
        self.assertIn("sdk_calls=0", source)
        self.assertIn("reported_data_id=", source)

    def test_sdk_takeover_holds_body_and_all_wheels(self) -> None:
        source = CONTROLLER.read_text(encoding="utf-8")
        self.assertIn("self.args.hold_kp", source)
        self.assertIn("self.args.hold_kd", source)
        self.assertIn("self.args.wheel_hold_kp", source)
        self.assertIn("self.args.wheel_hold_kd", source)
        self.assertIn("--wheel-hold-kp", source)
        self.assertIn("--wheel-hold-kd", source)
        self.assertNotIn(
            "if index % 4 == 3:\n"
            "                joint.control_word = 0",
            source,
        )

    def test_motion_requires_pc_mutex_and_single_existing_publisher(
        self,
    ) -> None:
        source = LAUNCHER.read_text(encoding="utf-8")
        self.assertIn("Global\\\\Codex_CD1_Official_SDK_Motion", source)
        self.assertIn("acquire_motion_mutex()", source)
        self.assertIn("LIVE_MOVE_ENABLED = False", source)
        self.assertNotIn("/tmp/cd1-sdk-motion.lock", source)
        self.assertNotIn("flock -n", source)
        self.assertIn('test \\"$publishers\\" = 1', source)
        self.assertIn("SDK_PROCESS_CONFLICT", source)


if __name__ == "__main__":
    unittest.main()
