from __future__ import annotations

import json
import tempfile
import threading
import unittest
from pathlib import Path

from controller.runtime_debug import (
    RuntimeDebugError,
    RuntimeDebugRecorder,
    _rotate_fatal_debug_if_oversized,
)


class RuntimeDebugTests(unittest.TestCase):
    def test_native_fatal_stack_log_is_rotated_to_one_bounded_previous_file(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            active = root / "fatal_debug.log"
            previous = root / "fatal_debug.previous.log"
            active.write_bytes(b"a" * 1025)
            previous.write_bytes(b"old")

            self.assertTrue(
                _rotate_fatal_debug_if_oversized(
                    active,
                    previous,
                    maximum_bytes=1024,
                )
            )
            self.assertFalse(active.exists())
            self.assertEqual(previous.stat().st_size, 1025)

    def test_runtime_log_redacts_nested_and_inline_credentials(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = RuntimeDebugRecorder(Path(folder), maximum_bytes=4096)
            path = recorder.record(
                "worker.exception",
                password="plain-secret",
                nested={"token": "abc"},
                command="connect --password=hunter2 --mode readonly",
            )
            row = json.loads(path.read_text(encoding="utf-8").strip())
        self.assertEqual(row["data"]["password"], "[REDACTED]")
        self.assertEqual(row["data"]["nested"]["token"], "[REDACTED]")
        self.assertNotIn("hunter2", row["data"]["command"])

    def test_runtime_log_is_thread_safe_and_sequence_is_unique(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = RuntimeDebugRecorder(Path(folder), maximum_bytes=64 * 1024)
            threads = [
                threading.Thread(
                    target=lambda worker=index: [
                        recorder.record("thread.sample", worker=worker, item=item)
                        for item in range(20)
                    ]
                )
                for index in range(4)
            ]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
            rows = [
                json.loads(line)
                for line in recorder.path.read_text(encoding="utf-8").splitlines()
            ]
        self.assertEqual(len(rows), 80)
        self.assertEqual(sorted(row["sequence"] for row in rows), list(range(1, 81)))

    def test_runtime_log_rotates_and_rejects_bad_event_names(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = RuntimeDebugRecorder(Path(folder), maximum_bytes=1024)
            for index in range(20):
                recorder.record("large.sample", index=index, payload="x" * 180)
            self.assertTrue(recorder.path.is_file())
            self.assertTrue(recorder.previous_path.is_file())
            with self.assertRaisesRegex(RuntimeDebugError, "event name"):
                recorder.record("Bad Event")

    def test_one_oversized_runtime_event_is_truncated_to_the_file_bound(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            recorder = RuntimeDebugRecorder(Path(folder), maximum_bytes=1024)
            recorder.record(
                "worker.output",
                output="调试" * 20_000,
                password="must-not-survive",
            )
            row = json.loads(recorder.path.read_text(encoding="utf-8"))
            size = recorder.path.stat().st_size
        self.assertLessEqual(size, 1024)
        self.assertTrue(row["data"]["record_truncated"])
        self.assertGreater(row["data"]["original_record_utf8_bytes"], 1024)
        self.assertNotIn("must-not-survive", json.dumps(row, ensure_ascii=False))

    def test_runtime_log_resumes_sequence_after_application_restart(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            first = RuntimeDebugRecorder(Path(folder), maximum_bytes=4096)
            first.record("application.start")
            resumed = RuntimeDebugRecorder(Path(folder), maximum_bytes=4096)
            resumed.record("application.restart")
            rows = [
                json.loads(line)
                for line in resumed.path.read_text(encoding="utf-8").splitlines()
            ]
        self.assertEqual([row["sequence"] for row in rows], [1, 2])

    def test_runtime_log_rejects_non_integer_capacity(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(RuntimeDebugError, "integer"):
                RuntimeDebugRecorder(Path(folder), maximum_bytes=True)


if __name__ == "__main__":
    unittest.main()
