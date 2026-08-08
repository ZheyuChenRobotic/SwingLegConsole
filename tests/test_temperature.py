from __future__ import annotations

import unittest
import struct
from datetime import datetime, timezone
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from unittest.mock import MagicMock, patch

from controller.temperature import (
    JointTemperature,
    TemperatureReadError,
    TemperatureSnapshot,
    TemperatureStreamClient,
    _PcapStreamDecoder,
    _SnapshotRateLimiter,
    append_temperature_history,
    parse_temperature_capture,
    parse_temperature_cdr_payload,
    parse_temperature_csv_line,
    parse_raw_temperature_frame,
    parse_process_temperature_line,
    parse_temperature_rtps_packet,
    parse_temperature_snapshot_line,
    read_temperature_snapshot,
)


class TemperatureParsingTests(unittest.TestCase):
    def test_source_timestamp_limiter_keeps_five_hz_when_packets_arrive_in_bursts(self) -> None:
        limiter = _SnapshotRateLimiter(0.2)
        emitted = []
        for index in range(10):
            snapshot = SimpleNamespace(
                source_timestamp_ns=1_000_000_000 + index * 100_000_000
            )
            if limiter.should_emit(snapshot, arrival=2.0 + index * 0.01):
                emitted.append(index)
        self.assertEqual(emitted, [0, 2, 4, 6, 8])

    def test_source_timestamp_limiter_keeps_jittered_five_hz_samples(self) -> None:
        limiter = _SnapshotRateLimiter(0.2)
        emitted = []
        source_ns = 1_000_000_000
        for index, delta_ns in enumerate(
            (0, 190_000_000, 205_000_000, 180_000_000, 220_000_000)
        ):
            source_ns += delta_ns
            snapshot = SimpleNamespace(source_timestamp_ns=source_ns)
            if limiter.should_emit(snapshot, arrival=4.0 + index * 0.03):
                emitted.append(index)
        self.assertEqual(emitted, [0, 1, 2, 3, 4])

    def test_arrival_limiter_handles_legacy_snapshot_without_source_timestamp(self) -> None:
        limiter = _SnapshotRateLimiter(0.2)
        snapshot = SimpleNamespace()
        emitted = [
            arrival
            for arrival in (0.0, 0.01, 0.02, 0.21, 0.22, 0.41)
            if limiter.should_emit(snapshot, arrival)
        ]
        self.assertEqual(emitted, [0.0, 0.21, 0.41])

    def test_process_memory_line_accepts_all_16_temperatures(self) -> None:
        fields = []
        for index in range(16):
            leg, joint = index // 4 + 1, index % 4 + 1
            fields.append(
                f"L{leg}J{joint}=0,0,0,{30 + index / 10:.1f},"
                f"{40 + index / 10:.1f},0,{index}"
            )
        snapshot = parse_process_temperature_line(
            "CD1_TEMPERATURE_V1 source_ns=123 " + " ".join(fields),
            "10.21.33.103",
            4,
        )
        self.assertEqual(len(snapshot.joints), 16)
        self.assertEqual(snapshot.frames, 4)
        self.assertAlmostEqual(snapshot.joints[(4, 4)].motor_celsius, 31.5)
        self.assertAlmostEqual(snapshot.joints[(4, 4)].driver_celsius, 41.5)

    def test_process_memory_tap_is_opt_in_and_precedes_network_fallbacks(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "payload"
            / "cd1_process_memory_temperature.py"
        )
        stream = TemperatureStreamClient(
            identity_host="10.21.33.106",
            fallback_hosts=("10.21.33.103",),
            port=22,
            username="user",
            auth_mode="password",
            password="x",
            key_path="",
            known_hosts_path=Path(__file__),
            sudo_password="s",
            source_identity_host="10.21.33.103",
            process_tap_source_path=source,
        )
        self.assertEqual(
            [(profile.host, profile.mode) for profile in stream._profiles],
            [
                ("10.21.33.103", "process"),
                ("10.21.33.106", "rtps"),
                ("10.21.33.103", "ecan"),
            ],
        )

    @staticmethod
    def _csv_line() -> str:
        fields = ["657000", "692", "951342627"]
        for index in range(16):
            fields.extend(
                [
                    str(48 + index),
                    "0",
                    "0",
                    "0",
                    str(1650 - index),
                    "1",
                    f"{index / 10:.3f}",
                    "0.0",
                    "0.0",
                    f"{28.0 + index / 10:.2f}",
                    f"{40.0 + index / 10:.2f}",
                ]
            )
        return ",".join(fields)

    @staticmethod
    def _cdr_payload() -> bytes:
        payload = bytearray(468)
        payload[:4] = b"\x00\x01\x00\x00"
        struct.pack_into("<QiI", payload, 4, 657000, 692, 951342627)
        for index in range(16):
            offset = 20 + index * 28
            payload[offset : offset + 4] = f"{index:04X}".encode("ascii")
            struct.pack_into(
                "<HHfffff",
                payload,
                offset + 4,
                index + 1,
                0,
                float(index),
                0.0,
                0.0,
                28.0 + index / 10,
                40.0 + index / 10,
            )
        return bytes(payload)

    @classmethod
    def _rtps_packet(cls) -> bytes:
        cdr = cls._cdr_payload()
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

    @classmethod
    def _pcap_stream(cls) -> bytes:
        packet = cls._rtps_packet()
        global_header = b"\xd4\xc3\xb2\xa1" + struct.pack(
            "<HHIIII", 2, 4, 0, 0, 65535, 1
        )
        record_header = struct.pack("<IIII", 1, 0, len(packet), len(packet))
        return global_header + record_header + packet

    def test_parses_all_joint_temperature_rows(self) -> None:
        rows = ["TEMP_LIVE frames=4 L1J1=31.0/34.0C", "TEMP_CAPTURE_FRAMES=8"]
        for leg in range(1, 5):
            for joint in range(1, 5):
                motor = 40.00 if (leg, joint) == (4, 4) else 31.25
                driver = 41.00 if (leg, joint) == (4, 4) else 34.50
                rows.append(
                    f"TEMP_RESULT leg={leg} joint={joint} "
                    f"motor_max={motor:.2f}C driver_max={driver:.2f}C"
                )
        output = "\n".join(rows)
        snapshot = parse_temperature_capture(output, "10.21.33.106")
        self.assertEqual(snapshot.frames, 8)
        self.assertEqual(len(snapshot.joints), 16)
        self.assertEqual(snapshot.joints[(1, 1)].motor_celsius, 31.25)
        self.assertEqual(snapshot.joints[(4, 4)].driver_celsius, 41.0)

    def test_rejects_empty_feedback(self) -> None:
        with self.assertRaises(TemperatureReadError):
            parse_temperature_capture("TEMP_CAPTURE_FRAMES=0", "10.21.33.106")

    def test_rejects_partial_temperature_feedback(self) -> None:
        with self.assertRaises(TemperatureReadError):
            parse_temperature_capture(
                "TEMP_CAPTURE_FRAMES=3\n"
                "TEMP_RESULT leg=1 joint=1 motor_max=31.25C driver_max=34.50C",
                "10.21.33.103",
            )

    def test_parses_one_complete_realtime_snapshot(self) -> None:
        values = []
        for leg in range(1, 5):
            for joint in range(1, 5):
                values.append(
                    f"L{leg}J{joint}={30 + leg + joint / 10:.2f}/"
                    f"{40 + leg + joint / 10:.2f}C"
                )
        snapshot = parse_temperature_snapshot_line(
            "TEMP_SNAPSHOT frames=123 " + " ".join(values),
            "10.21.33.103",
        )
        self.assertEqual(snapshot.frames, 123)
        self.assertEqual(len(snapshot.joints), 16)
        self.assertEqual(snapshot.joints[(1, 1)].motor_celsius, 31.1)
        self.assertEqual(snapshot.joints[(4, 4)].driver_celsius, 44.4)

    def test_realtime_snapshot_requires_all_16_unique_joints(self) -> None:
        with self.assertRaises(TemperatureReadError):
            parse_temperature_snapshot_line(
                "TEMP_SNAPSHOT frames=4 L1J1=31.00/40.00C",
                "10.21.33.103",
            )

    def test_realtime_snapshot_rejects_implausible_temperature(self) -> None:
        values = [
            f"L{leg}J{joint}=31.00/40.00C"
            for leg in range(1, 5)
            for joint in range(1, 5)
        ]
        values[-1] = "L4J4=999.00/40.00C"
        with self.assertRaises(TemperatureReadError):
            parse_temperature_snapshot_line(
                "TEMP_SNAPSHOT frames=4 " + " ".join(values),
                "10.21.33.103",
            )

    def test_parses_pc_side_ros_csv_for_all_16_joints(self) -> None:
        snapshot = parse_temperature_csv_line(
            self._csv_line(),
            "10.21.33.106",
            12,
        )
        self.assertEqual(snapshot.frames, 12)
        self.assertEqual(len(snapshot.joints), 16)
        self.assertEqual(snapshot.joints[(1, 1)].motor_celsius, 28.0)
        self.assertEqual(snapshot.joints[(4, 4)].driver_celsius, 41.5)

    def test_ros_csv_rejects_partial_rows(self) -> None:
        with self.assertRaises(TemperatureReadError):
            parse_temperature_csv_line("1,2,3", "10.21.33.106", 1)

    def test_decodes_fixed_cdr_payload_for_all_16_joints(self) -> None:
        snapshot = parse_temperature_cdr_payload(
            self._cdr_payload(),
            "10.21.33.106",
            7,
        )
        self.assertEqual(snapshot.frames, 7)
        self.assertEqual(len(snapshot.joints), 16)
        self.assertEqual(snapshot.joints[(1, 1)].motor_celsius, 28.0)
        self.assertAlmostEqual(snapshot.joints[(4, 4)].driver_celsius, 41.5)

    def test_cdr_decoder_rejects_partial_and_implausible_payloads(self) -> None:
        with self.assertRaises(TemperatureReadError):
            parse_temperature_cdr_payload(b"\x00\x01", "10.21.33.106", 1)
        invalid = bytearray(self._cdr_payload())
        struct.pack_into("<f", invalid, 20 + 15 * 28 + 24, 999.0)
        with self.assertRaises(TemperatureReadError):
            parse_temperature_cdr_payload(bytes(invalid), "10.21.33.106", 1)

    def test_finds_cdr_temperature_inside_rtps_data_submessage(self) -> None:
        snapshot = parse_temperature_rtps_packet(
            self._rtps_packet(),
            "10.21.33.106",
            3,
        )
        self.assertIsNotNone(snapshot)
        assert snapshot is not None
        self.assertEqual(len(snapshot.joints), 16)
        self.assertAlmostEqual(
            snapshot.joints[(3, 2)].driver_celsius,
            40.9,
            places=5,
        )

    def test_incremental_pcap_decoder_keeps_only_complete_packets(self) -> None:
        payload = self._pcap_stream()
        decoder = _PcapStreamDecoder()
        packets = []
        for offset in range(0, len(payload), 17):
            packets.extend(decoder.feed(payload[offset : offset + 17]))
        self.assertEqual(packets, [self._rtps_packet()])

    def test_decodes_read_only_ecan_temperature_units(self) -> None:
        frame = bytearray(452)
        frame[12:16] = b"DRDR"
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
                float(index),
                0.0,
                0.0,
                3100 + index,
                4100 + index,
                1,
                0,
            )
        checksum = sum(frame[24 : 24 + 424]) & 0xFFFF
        frame[22:24] = checksum.to_bytes(2, "little")
        result = parse_raw_temperature_frame(bytes(frame), "10.21.33.103", 9)
        self.assertIsNotNone(result)
        assert result is not None
        self.assertEqual(result.frames, 9)
        self.assertEqual(result.joints[(1, 1)].motor_celsius, 31.0)
        self.assertAlmostEqual(result.joints[(4, 4)].motor_celsius, 31.15)
        self.assertAlmostEqual(result.joints[(4, 4)].driver_celsius, 41.15)
        frame[22] ^= 0xFF
        self.assertIsNone(
            parse_raw_temperature_frame(bytes(frame), "10.21.33.103", 10)
        )

    def test_main_stream_uses_existing_passive_tcpdump_without_deployment(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "controller"
            / "temperature.py"
        ).read_text(encoding="utf-8")
        self.assertIn('exec \\"$tcpdump_path\\"', source)
        self.assertIn("--immediate-mode -B 256 -s 1024 -U -w -", source)
        self.assertIn("udp[8:4] = 0x52545053", source)
        self.assertIn("greater 580 and less 750", source)
        self.assertIn("src host", source)
        self.assertNotIn('ros2 topic echo \\"$topic\\" --csv', source)
        self.assertNotIn("open_sftp", source)
        self.assertNotIn("sftp.put", source)
        self.assertNotIn("_deploy_capture_source", source)

    def test_stream_stop_tolerates_an_already_closed_ssh_channel(self) -> None:
        stream = TemperatureStreamClient(
            identity_host="10.21.33.103",
            port=22,
            username="user",
            auth_mode="password",
            password="x",
            key_path="",
            known_hosts_path=Path(__file__),
            sudo_password="s",
        )
        channel = MagicMock()
        channel.close.side_effect = EOFError
        client = MagicMock()
        stream._channel = channel
        stream._client = client
        stream._terminate_remote_process = MagicMock()  # type: ignore[method-assign]
        stream.stop()
        self.assertTrue(stream._stop_event.is_set())
        stream._terminate_remote_process.assert_called_once_with(client)
        client.close.assert_called_once_with()

    def test_temperature_history_rotates_to_a_bounded_previous_file(self) -> None:
        values = [
            f"L{leg}J{joint}=31.00/40.00C"
            for leg in range(1, 5)
            for joint in range(1, 5)
        ]
        snapshot = parse_temperature_snapshot_line(
            "TEMP_SNAPSHOT frames=4 " + " ".join(values),
            "10.21.33.103",
        )
        with TemporaryDirectory() as directory:
            path = Path(directory) / "temperature_history.csv"
            path.write_text("old-history", encoding="utf-8")
            append_temperature_history(path, snapshot, max_file_bytes=1)
            backup = Path(directory) / "temperature_history.previous.csv"
            self.assertEqual(backup.read_text(encoding="utf-8"), "old-history")
            rows = path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(rows), 17)
            self.assertEqual(rows[0].split(",")[:2], ["captured_at", "control_host"])

    @patch("controller.temperature.paramiko.SSHClient")
    def test_stream_delivers_a_complete_line_without_buffering_history(
        self,
        ssh_client: MagicMock,
    ) -> None:
        pcap = self._pcap_stream()
        channel = MagicMock()
        channel.recv_ready.side_effect = [True]
        channel.recv.side_effect = [pcap]
        channel.recv_stderr_ready.side_effect = [True, False]
        channel.recv_stderr.return_value = (
            b"TEMP_PCAP_PID=123\nTEMP_PCAP_SOURCE=rtps:eth0\n"
        )
        channel.exit_status_ready.return_value = False
        trigger_channel = MagicMock()
        trigger_channel.recv_stderr_ready.side_effect = [True, False]
        trigger_channel.recv_stderr.return_value = b"TEMP_TRIGGER_PID=124\n"
        trigger_channel.exit_status_ready.return_value = False
        transport = MagicMock()
        transport.is_active.return_value = True
        transport.open_session.side_effect = [channel, trigger_channel]
        client = ssh_client.return_value
        client.get_transport.return_value = transport

        stream = TemperatureStreamClient(
            identity_host="10.21.33.106",
            port=22,
            username="user",
            auth_mode="password",
            password="x",
            key_path="",
            known_hosts_path=Path(__file__),
            sudo_password="s",
            source_identity_host="10.21.33.103",
        )
        stream._terminate_remote_process = MagicMock()  # type: ignore[method-assign]
        stream._terminate_remote_trigger = MagicMock()  # type: ignore[method-assign]
        received = []
        states = []

        def collect(snapshot: object) -> None:
            received.append(snapshot)
            stream.stop()

        count = stream._stream_once(
            collect,
            states.append,
            profile=stream._profiles[0],
        )
        self.assertEqual(count, 1)
        self.assertEqual(len(received), 1)
        self.assertEqual(len(received[0].joints), 16)
        self.assertTrue(
            any(message.startswith("温度实时反馈已连接") for message in states)
        )
        self.assertIn(
            "tcpdump",
            channel.exec_command.call_args.args[0],
        )
        self.assertIn(
            "ros2 topic echo --no-daemon /JOINTS_DATA_10HZ",
            trigger_channel.exec_command.call_args.args[0],
        )
        self.assertIn(
            "drdds/msg/JointsData --filter False",
            trigger_channel.exec_command.call_args.args[0],
        )
        self.assertEqual(channel.sendall.call_args.args[0], b"s\n")
        stream._terminate_remote_process.assert_called_with(client)
        stream._terminate_remote_trigger.assert_called_with(client)

    def test_compatibility_hosts_are_unique_and_keep_priority(self) -> None:
        stream = TemperatureStreamClient(
            identity_host="10.21.33.106",
            fallback_hosts=("10.21.33.103", "10.21.33.106", " "),
            port=22,
            username="user",
            auth_mode="password",
            password="x",
            key_path="",
            known_hosts_path=Path(__file__),
            sudo_password="s",
            source_identity_host="10.21.33.103",
        )
        self.assertEqual(stream.hosts, ("10.21.33.106", "10.21.33.103"))
        self.assertEqual(
            [(profile.host, profile.mode) for profile in stream._profiles],
            [("10.21.33.106", "rtps"), ("10.21.33.103", "ecan")],
        )

    @patch.object(TemperatureStreamClient, "run")
    def test_keeps_current_connected_host_instead_of_rewriting_to_106(
        self, run: MagicMock
    ) -> None:
        joints = {
            (leg, joint): JointTemperature(30.0, 40.0)
            for leg in range(1, 5)
            for joint in range(1, 5)
        }
        expected = TemperatureSnapshot(
            captured_at=datetime.now(timezone.utc),
            control_host="10.21.33.103",
            frames=1,
            joints=joints,
        )

        def deliver(callback: object, *_args: object, **_kwargs: object) -> None:
            callback(expected)  # type: ignore[operator]

        run.side_effect = deliver
        snapshot = read_temperature_snapshot(
            identity_host="10.21.33.103",
            port=22,
            username="user",
            auth_mode="password",
            password="x",
            key_path="",
            known_hosts_path=Path(__file__),
            sudo_password="s",
        )
        self.assertIs(snapshot, expected)


if __name__ == "__main__":
    unittest.main()
