from __future__ import annotations

import tempfile
import unittest
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path

from controller.joint_feedback import (
    JointSessionTracker,
    parse_joint_feedback_cdr_payload,
)
from controller.temperature_session_log import (
    TEMPERATURE_LOG_FORMAT,
    TemperatureSessionLog,
    read_temperature_log_preview,
    read_temperature_log_series,
    scan_temperature_logs,
)
from tests.test_joint_feedback import cdr_payload


class TemperatureSessionLogTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temp_dir = tempfile.TemporaryDirectory()
        self.log_dir = Path(self.temp_dir.name) / "logs" / "temperature_angle"
        raw = parse_joint_feedback_cdr_payload(cdr_payload(), "10.21.33.103", 1)
        self.snapshot = replace(
            JointSessionTracker().update(raw),
            captured_at=datetime(2026, 8, 7, 14, 5, 6, 789000, tzinfo=timezone.utc),
        )

    def tearDown(self) -> None:
        self.temp_dir.cleanup()

    def test_one_connection_creates_text_immediately_and_records_every_two_seconds(self) -> None:
        session = TemperatureSessionLog(self.log_dir)
        path = session.start(
            "10.21.33.103",
            started_at=datetime(2026, 8, 7, 14, 0, tzinfo=timezone.utc),
        )
        self.assertTrue(path.is_file())
        initial = path.read_text(encoding="utf-8")
        self.assertIn(f"# format={TEMPERATURE_LOG_FORMAT}", initial)
        self.assertIn("# sample_rate_hz=5", initial)
        self.assertIn("# log_interval_seconds=2", initial)
        self.assertNotIn("# included_axes=", initial)

        self.assertTrue(session.record_if_due(self.snapshot, now_monotonic=100.0))
        self.assertFalse(session.record_if_due(self.snapshot, now_monotonic=101.999))
        self.assertTrue(session.record_if_due(self.snapshot, now_monotonic=102.0))
        session.close(
            "user_disconnect",
            ended_at=datetime(2026, 8, 7, 15, 0, tzinfo=timezone.utc),
        )

        text = path.read_text(encoding="utf-8")
        data_rows = [line for line in text.splitlines() if line[:4].isdigit()]
        self.assertEqual(len(data_rows), 32)
        self.assertTrue(all(len(line.split("\t")) == 9 for line in data_rows))
        self.assertTrue(all("2026-08-07" in line for line in data_rows))
        self.assertIn("# close_reason=user_disconnect", text)
        self.assertIn("# snapshots=2", text)

        entries = scan_temperature_logs(self.log_dir)
        self.assertEqual(len(entries), 1)
        self.assertTrue(entries[0].is_complete)
        self.assertEqual(entries[0].snapshots, 2)
        self.assertEqual(entries[0].control_host, "10.21.33.103")
        series = read_temperature_log_series(path)
        self.assertEqual(series.log_interval_seconds, 2.0)
        self.assertEqual(len(series.series), 32)
        self.assertEqual(series.point_count, 64)
        self.assertTrue(all(len(points) == 2 for points in series.series.values()))
        self.assertEqual(series.malformed_rows, 0)

    def test_new_connection_uses_a_new_file_and_scanner_ignores_foreign_text(self) -> None:
        first = TemperatureSessionLog(self.log_dir)
        first_path = first.start("robot")
        first.close("disconnect")
        second = TemperatureSessionLog(self.log_dir)
        second_path = second.start("robot")
        second.close("disconnect")
        (self.log_dir / "notes.txt").write_text("not a session", encoding="utf-8")

        self.assertNotEqual(first_path, second_path)
        self.assertEqual(len(scan_temperature_logs(self.log_dir)), 2)

    def test_ten_seconds_produces_six_batches_at_two_second_interval(self) -> None:
        session = TemperatureSessionLog(self.log_dir)
        path = session.start("offline-timing")
        recorded_at = [
            second
            for second in range(11)
            if session.record_if_due(
                self.snapshot,
                now_monotonic=float(second),
            )
        ]
        session.close("complete")

        self.assertEqual(recorded_at, [0, 2, 4, 6, 8, 10])
        self.assertEqual(session.snapshots, 6)
        series = read_temperature_log_series(path)
        self.assertEqual(series.log_interval_seconds, 2.0)
        self.assertEqual(series.point_count, 32 * 6)

    def test_run_specific_log_writes_only_enabled_axes(self) -> None:
        session = TemperatureSessionLog(
            self.log_dir,
            included_axes=((1, 2), (3, 4)),
        )
        path = session.start("robot")
        self.assertTrue(session.record_if_due(self.snapshot, now_monotonic=1.0))
        session.close("complete")

        text = path.read_text(encoding="utf-8")
        self.assertIn("# included_axes=L1J2,L3J4", text)
        rows = [line.split("\t") for line in text.splitlines() if line[:4].isdigit()]
        self.assertEqual(len(rows), 2)
        self.assertEqual({(int(row[2]), int(row[3])) for row in rows}, {(1, 2), (3, 4)})
        series = read_temperature_log_series(path)
        self.assertEqual(
            {
                (leg, joint)
                for (leg, joint, _kind), points in series.series.items()
                if points
            },
            {(1, 2), (3, 4)},
        )

    def test_preview_is_bounded_and_keeps_header_and_latest_footer(self) -> None:
        session = TemperatureSessionLog(self.log_dir)
        path = session.start("robot")
        for index in range(100):
            session.record_if_due(self.snapshot, now_monotonic=index * 2.0)
        session.close("disconnect")

        preview = read_temperature_log_preview(path, max_bytes=4096)
        self.assertIn(TEMPERATURE_LOG_FORMAT, preview)
        self.assertIn("中间", preview)
        self.assertIn("# close_reason=disconnect", preview)
        self.assertLess(len(preview.encode("utf-8")), 5000)


if __name__ == "__main__":
    unittest.main()
