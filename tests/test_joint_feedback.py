from __future__ import annotations

import math
import struct
import unittest

from controller.joint_feedback import (
    JointFeedbackReadError,
    JointFeedbackStreamClient,
    JointSessionTracker,
    parse_joint_feedback_cdr_payload,
    parse_joint_feedback_rtps_packet,
    parse_raw_joint_feedback_frame,
    parse_temperature_tap_line,
)
from tools.live_joint_feedback import (
    StreamStatistics,
    current_process_memory_bytes,
    snapshot_record,
)


def cdr_payload(
    *,
    byte_order: str = "<",
    representation: bytes = b"\x00\x01\x00\x00",
    frame_id: int = 777,
    seconds: int = 123,
    nanoseconds: int = 456_000_000,
) -> bytes:
    payload = bytearray(468)
    payload[:4] = representation
    struct.pack_into(
        byte_order + "QiI",
        payload,
        4,
        frame_id,
        seconds,
        nanoseconds,
    )
    for index in range(16):
        offset = 20 + index * 28
        payload[offset : offset + 4] = f"{index:04X}".encode("ascii")
        struct.pack_into(
            byte_order + "HHfffff",
            payload,
            offset + 4,
            100 + index,
            1,
            index + 0.125,
            -(index + 0.25),
            index + 0.375,
            30.0 + index / 10,
            40.0 + index / 10,
        )
    return bytes(payload)


def rtps_packet(payload: bytes | None = None) -> bytes:
    cdr = payload or cdr_payload()
    rtps_header = b"RTPS" + bytes(range(16))
    data_content = (
        struct.pack("<HH", 0, 16)
        + b"\x00\x00\x00\x00"
        + b"\x00\x00\x01\x02"
        + struct.pack("<q", 1)
        + cdr
    )
    data_header = bytes((0x15, 0x05)) + len(data_content).to_bytes(2, "little")
    return bytes(14) + rtps_header + data_header + data_content


def raw_frame() -> bytes:
    frame = bytearray(452)
    frame[12:16] = b"DRDR"
    frame[16] = 91
    frame[18:20] = (0x8921).to_bytes(2, "little")
    frame[20:22] = (424).to_bytes(2, "little")
    unit = struct.Struct("<BBBBfffhhHH")
    for index in range(16):
        unit.pack_into(
            frame,
            64 + index * unit.size,
            0x79,
            index // 4,
            index % 4 + 2,
            0,
            index + 0.5,
            -(index + 0.75),
            index + 1.25,
            3000 + index,
            4000 + index,
            1,
            200 + index,
        )
    frame[22:24] = (
        sum(frame[24 : 24 + 424]) & 0xFFFF
    ).to_bytes(2, "little")
    return bytes(frame)


class JointFeedbackParsingTests(unittest.TestCase):
    def test_temperature_tap_accepts_complete_zero_status_joint(self) -> None:
        fields = []
        for index in range(16):
            leg, joint = index // 4 + 1, index % 4 + 1
            status = 0 if index == 5 else 1
            fields.append(
                f"L{leg}J{joint}="
                f"{index / 10:.1f},0,0,{30 + index / 10:.1f},"
                f"{40 + index / 10:.1f},{status},{100 + index}"
            )
        snapshot = parse_temperature_tap_line(
            "CD1_TEMPERATURE_V1 source_ns=123456789 " + " ".join(fields),
            "10.21.33.103",
            7,
        )
        self.assertEqual(len(snapshot.joints), 16)
        self.assertFalse(snapshot.all_status_ok)
        self.assertEqual(snapshot.joints[(2, 2)].status_word, 0)
        self.assertEqual(snapshot.joints[(2, 2)].velocity_rad_s, 0.0)
        self.assertEqual(snapshot.source_timestamp_ns, 123456789)

    def test_temperature_tap_rejects_partial_or_implausible_data(self) -> None:
        with self.assertRaises(JointFeedbackReadError):
            parse_temperature_tap_line(
                "CD1_TEMPERATURE_V1 source_ns=1 L1J1=0,0,0,30,40,1,1",
                "host",
                1,
            )

    def test_cdr_preserves_all_reported_joint_fields_exactly(self) -> None:
        snapshot = parse_joint_feedback_cdr_payload(
            cdr_payload(),
            "10.21.33.106",
            8,
        )
        self.assertEqual(len(snapshot.joints), 16)
        self.assertEqual(snapshot.source_frame_id, 777)
        self.assertEqual(snapshot.source_timestamp_ns, 123_456_000_000)
        self.assertTrue(snapshot.all_status_ok)
        reading = snapshot.joints[(3, 2)]
        self.assertEqual(reading.name, "0009")
        self.assertEqual(reading.data_id, 109)
        self.assertEqual(reading.status_word, 1)
        self.assertAlmostEqual(reading.position_rad, 9.125)
        self.assertAlmostEqual(reading.measured_torque_nm, -9.25)
        self.assertAlmostEqual(reading.velocity_rad_s, 9.375)
        self.assertAlmostEqual(reading.motor_celsius, 30.9, places=5)
        self.assertAlmostEqual(reading.driver_celsius, 40.9, places=5)
        self.assertAlmostEqual(reading.torque_magnitude_nm, 9.25)

    def test_big_endian_cdr_is_supported(self) -> None:
        snapshot = parse_joint_feedback_cdr_payload(
            cdr_payload(
                byte_order=">",
                representation=b"\x00\x00\x00\x00",
                frame_id=9,
            ),
            "robot.local",
            1,
        )
        self.assertEqual(snapshot.source_frame_id, 9)
        self.assertAlmostEqual(
            snapshot.joints[(4, 4)].velocity_rad_s,
            15.375,
        )

    def test_cdr_rejects_partial_nonfinite_and_bad_nanoseconds(self) -> None:
        with self.assertRaises(JointFeedbackReadError):
            parse_joint_feedback_cdr_payload(b"\x00\x01", "host", 1)
        nonfinite = bytearray(cdr_payload())
        struct.pack_into("<f", nonfinite, 20 + 8, math.nan)
        with self.assertRaises(JointFeedbackReadError):
            parse_joint_feedback_cdr_payload(bytes(nonfinite), "host", 1)
        bad_time = bytearray(cdr_payload())
        struct.pack_into("<I", bad_time, 16, 1_000_000_000)
        with self.assertRaises(JointFeedbackReadError):
            parse_joint_feedback_cdr_payload(bytes(bad_time), "host", 1)

    def test_rtps_parser_finds_one_complete_joint_sample(self) -> None:
        snapshot = parse_joint_feedback_rtps_packet(
            rtps_packet(),
            "10.21.33.106",
            3,
        )
        self.assertIsNotNone(snapshot)
        assert snapshot is not None
        self.assertEqual(len(snapshot.joints), 16)
        self.assertAlmostEqual(
            snapshot.joints[(1, 4)].measured_torque_nm,
            -3.25,
        )

    def test_raw_parser_checks_checksum_and_field_order(self) -> None:
        frame = raw_frame()
        snapshot = parse_raw_joint_feedback_frame(
            frame,
            "10.21.33.103",
            4,
        )
        self.assertIsNotNone(snapshot)
        assert snapshot is not None
        self.assertEqual(snapshot.source_frame_id, 91)
        self.assertIsNone(snapshot.source_timestamp_ns)
        reading = snapshot.joints[(4, 4)]
        self.assertEqual(reading.name, "C3M5")
        self.assertEqual(reading.data_id, 215)
        self.assertEqual(reading.status_word, 1)
        self.assertAlmostEqual(reading.position_rad, 15.5)
        self.assertAlmostEqual(reading.velocity_rad_s, -15.75)
        self.assertAlmostEqual(reading.measured_torque_nm, 16.25)
        damaged = bytearray(frame)
        damaged[100] ^= 0x10
        self.assertIsNone(
            parse_raw_joint_feedback_frame(bytes(damaged), "host", 5)
        )

    def test_session_tracker_reports_raw_deltas_without_smoothing(self) -> None:
        first = parse_joint_feedback_cdr_payload(
            cdr_payload(frame_id=1, seconds=100),
            "host",
            1,
        )
        changed_payload = bytearray(
            cdr_payload(frame_id=2, seconds=100, nanoseconds=556_000_000)
        )
        struct.pack_into("<f", changed_payload, 20 + 8, 1.625)
        struct.pack_into("<f", changed_payload, 20 + 12, -2.75)
        second = parse_joint_feedback_cdr_payload(
            bytes(changed_payload),
            "host",
            2,
        )
        tracker = JointSessionTracker()
        baseline = tracker.update(first)
        changed = tracker.update(second)
        self.assertEqual(
            baseline.joints[(1, 1)].displacement_from_start_rad,
            0.0,
        )
        self.assertAlmostEqual(
            changed.joints[(1, 1)].displacement_from_start_rad,
            1.5,
        )
        self.assertAlmostEqual(
            changed.joints[(1, 1)].torque_change_from_start_nm,
            -2.5,
        )
        self.assertAlmostEqual(changed.elapsed_source_seconds or 0.0, 0.1)

    def test_stream_subclass_reuses_transport_but_decodes_full_feedback(self) -> None:
        stream = JointFeedbackStreamClient(
            identity_host="10.21.33.106",
            port=22,
            username="user",
            auth_mode="password",
            password="x",
            key_path="",
            known_hosts_path=__import__("pathlib").Path(__file__),
            sudo_password="s",
            source_identity_host="10.21.33.103",
            sample_interval=0.095,
        )
        self.assertEqual(stream.sample_interval, 0.095)
        self.assertEqual(stream._trigger_qos_reliability(), "reliable")
        rtps = stream._parse_stream_packet(
            rtps_packet(),
            "10.21.33.106",
            2,
            "rtps",
        )
        raw = stream._parse_stream_packet(
            raw_frame(),
            "10.21.33.103",
            3,
            "ecan",
        )
        self.assertIsNotNone(rtps)
        self.assertIsNotNone(raw)
        assert rtps is not None
        self.assertAlmostEqual(
            rtps.joints[(2, 3)].position_rad,
            6.125,
        )

    def test_json_record_contains_all_16_backend_rows_and_units(self) -> None:
        tracker = JointSessionTracker()
        tracked = tracker.update(
            parse_joint_feedback_cdr_payload(cdr_payload(), "host", 1)
        )
        record = snapshot_record(tracked)
        self.assertEqual(record["joint_count"], 16)
        self.assertTrue(record["all_status_ok"])
        rows = record["joints"]
        assert isinstance(rows, list)
        self.assertEqual(len(rows), 16)
        self.assertIn("position_rad", rows[0])
        self.assertIn("velocity_rad_s", rows[0])
        self.assertIn("measured_torque_nm", rows[0])
        self.assertIn("displacement_from_start_rad", rows[0])
        self.assertIn("torque_change_from_start_nm", rows[0])

    def test_statistics_memory_is_bounded(self) -> None:
        stats = StreamStatistics()
        tracker = JointSessionTracker()
        for index in range(5000):
            snapshot = parse_joint_feedback_cdr_payload(
                cdr_payload(
                    frame_id=index,
                    seconds=100 + index // 10,
                    nanoseconds=(index % 10) * 100_000_000,
                ),
                "host",
                index + 1,
            )
            stats.add(tracker.update(snapshot))
        self.assertEqual(stats.samples, 5000)
        self.assertEqual(len(stats.source_gaps_seconds), 4096)
        self.assertEqual(len(stats.minimum_positions), 16)
        self.assertEqual(stats.source_time_regressions, 0)
        self.assertEqual(stats.source_gap_events, 0)

    def test_statistics_reports_a_real_source_gap(self) -> None:
        stats = StreamStatistics()
        tracker = JointSessionTracker()
        first = parse_joint_feedback_cdr_payload(
            cdr_payload(seconds=10, nanoseconds=0),
            "host",
            1,
        )
        second = parse_joint_feedback_cdr_payload(
            cdr_payload(seconds=10, nanoseconds=400_000_000),
            "host",
            2,
        )
        stats.add(tracker.update(first))
        stats.add(tracker.update(second))
        self.assertEqual(stats.source_gap_events, 1)
        self.assertEqual(stats.source_stall_events, 1)
        self.assertEqual(stats.estimated_missed_source_frames, 3)

    def test_windows_resource_probe_is_dependency_free(self) -> None:
        memory = current_process_memory_bytes()
        if memory is not None:
            self.assertGreater(memory[0], 0)
            self.assertGreater(memory[1], 0)


if __name__ == "__main__":
    unittest.main()
