from __future__ import annotations

"""Passively inspect a short ECAN capture; all decoding runs on the PC."""

import argparse
import shlex
import struct
import sys
from collections import Counter
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from payload.cd1_temperature_capture import parse_raw_temperature_frame


def iter_pcap_packets(payload: bytes):
    if len(payload) < 24:
        return
    magic = payload[:4]
    if magic in (b"\xd4\xc3\xb2\xa1", b"\x4d\x3c\xb2\xa1"):
        byte_order = "<"
    elif magic in (b"\xa1\xb2\xc3\xd4", b"\xa1\xb2\x3c\x4d"):
        byte_order = ">"
    else:
        raise ValueError(f"unknown pcap magic {magic.hex()}")
    offset = 24
    while offset + 16 <= len(payload):
        _seconds, _fraction, captured_length, _wire_length = struct.unpack_from(
            byte_order + "IIII",
            payload,
            offset,
        )
        offset += 16
        if captured_length > 65535 or offset + captured_length > len(payload):
            raise ValueError("truncated pcap packet")
        yield payload[offset : offset + captured_length]
        offset += captured_length


def iter_rtps_data(packet: bytes):
    rtps_offset = packet.find(b"RTPS")
    if rtps_offset < 0 or rtps_offset + 20 > len(packet):
        return
    guid_prefix = packet[rtps_offset + 8 : rtps_offset + 20]
    offset = rtps_offset + 20
    while offset + 4 <= len(packet):
        submessage_id = packet[offset]
        flags = packet[offset + 1]
        byte_order = "little" if flags & 0x01 else "big"
        submessage_length = int.from_bytes(
            packet[offset + 2 : offset + 4],
            byte_order,
        )
        content_offset = offset + 4
        content_end = (
            len(packet)
            if submessage_length == 0
            else content_offset + submessage_length
        )
        if content_end > len(packet):
            return
        if submessage_id == 0x15 and submessage_length >= 20:
            writer_id = packet[content_offset + 8 : content_offset + 12]
            payload_offset = content_offset + 20
            yield (
                guid_prefix,
                writer_id,
                packet[payload_offset:content_end],
            )
        if submessage_length == 0:
            return
        offset = content_end


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=4.0)
    parser.add_argument("--packets", type=int, default=400)
    parser.add_argument(
        "--endpoint",
        choices=("identity", "control"),
        default="identity",
    )
    parser.add_argument("--interface", default="eth1")
    parser.add_argument("--rtps-only", action="store_true")
    parser.add_argument("--source-host", default="")
    args = parser.parse_args()
    if not 1.0 <= args.seconds <= 15.0:
        parser.error("--seconds must be between 1 and 15")
    if not 10 <= args.packets <= 2000:
        parser.error("--packets must be between 10 and 2000")

    settings = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(
            hostname=str(
                settings["identity_host"]
                if args.endpoint == "identity"
                else settings["host"]
            ),
            port=int(settings["port"]),
            username=str(settings["username"]),
            password=str(settings["ssh_password"]),
            timeout=10,
            auth_timeout=10,
            banner_timeout=10,
            allow_agent=False,
            look_for_keys=False,
        )
        _stdin, stdout, _stderr = client.exec_command(
            "command -v tcpdump || true",
            timeout=8,
        )
        tcpdump = stdout.read().decode("utf-8", errors="replace").strip()
        if not tcpdump:
            print("ECAN_PCAP_UNAVAILABLE=tcpdump_not_installed")
            return 2
        _stdin, stdout, _stderr = client.exec_command(
            "ip -brief address show",
            timeout=8,
        )
        addresses = stdout.read().decode("utf-8", errors="replace").strip()
        print("ECAN_PCAP_INTERFACES\n" + addresses)

        command = (
            f"exec sudo -S -p '' timeout --signal=INT --kill-after=1s "
            f"{args.seconds:.3f}s {shlex.quote(tcpdump)} "
            f"-i {shlex.quote(args.interface)} "
            f"-s 2048 -U -w - "
            f"-c {args.packets}"
            + (
                " "
                + shlex.quote(
                    "udp portrange 7400-7600"
                    + (
                        f" and host {args.source_host}"
                        if args.source_host
                        else ""
                    )
                )
                if args.rtps_only
                else ""
            )
        )
        stdin, stdout, stderr = client.exec_command(command, timeout=args.seconds + 8)
        stdin.write(str(settings["sudo_password"]) + "\n")
        stdin.flush()
        stdin.channel.shutdown_write()
        capture = stdout.read()
        diagnostics = stderr.read().decode("utf-8", errors="replace").strip()
        code = stdout.channel.recv_exit_status()

        packets = list(iter_pcap_packets(capture))
        lengths = Counter(len(packet) for packet in packets)
        drdr_offsets = Counter()
        command_offsets = Counter()
        rtps_writers = Counter()
        target_rtps_payloads = []
        joints_data_mentions = []
        temperature_frames = []
        for packet in packets:
            cursor = 0
            while True:
                cursor = packet.find(b"DRDR", cursor)
                if cursor < 0:
                    break
                drdr_offsets[cursor] += 1
                cursor += 1
            cursor = 0
            while True:
                cursor = packet.find(b"\x21\x89", cursor)
                if cursor < 0:
                    break
                command_offsets[cursor] += 1
                cursor += 1
            values = parse_raw_temperature_frame(packet)
            if values is not None:
                temperature_frames.append(values)
            for guid_prefix, writer_id, rtps_payload in iter_rtps_data(packet):
                key = (
                    guid_prefix.hex(),
                    writer_id.hex(),
                    len(rtps_payload),
                )
                rtps_writers[key] += 1
                if (
                    guid_prefix.hex() == "010f038e1f0f9e5200000000"
                    and writer_id.hex() == "00000a03"
                ):
                    target_rtps_payloads.append(rtps_payload)
            mention_at = packet.find(b"JOINTS_DATA")
            if mention_at >= 0:
                joints_data_mentions.append(
                    packet[max(0, mention_at - 64) : mention_at + 96]
                )

        print(
            f"ECAN_PCAP_SUMMARY exit={code} bytes={len(capture)} "
            f"packets={len(packets)} temperature_frames={len(temperature_frames)}"
        )
        print(f"ECAN_PCAP_LENGTHS={lengths.most_common(12)}")
        print(f"ECAN_PCAP_DRDR_OFFSETS={drdr_offsets.most_common(12)}")
        print(f"ECAN_PCAP_8921_OFFSETS={command_offsets.most_common(12)}")
        print(f"ECAN_PCAP_RTPS_WRITERS={rtps_writers.most_common(20)}")
        print(
            "ECAN_PCAP_TARGET_WRITER="
            f"frames={len(target_rtps_payloads)} "
            f"lengths={Counter(map(len, target_rtps_payloads)).most_common(12)}"
        )
        for index, payload in enumerate(target_rtps_payloads[:3]):
            print(f"ECAN_PCAP_TARGET_PAYLOAD_{index}={payload[:128].hex(' ')}")
        print(f"ECAN_PCAP_JOINTS_DATA_MENTIONS={len(joints_data_mentions)}")
        for index, payload in enumerate(joints_data_mentions[:3]):
            print(
                f"ECAN_PCAP_JOINTS_DATA_CONTEXT_{index}="
                + repr(payload)
            )
        for index, packet in enumerate(packets[:4]):
            print(
                f"ECAN_PCAP_HEAD_{index}="
                + packet[:128].hex(" ")
            )
        if temperature_frames:
            latest = temperature_frames[-1]
            print(
                "ECAN_PCAP_TEMPERATURES="
                + " ".join(
                    f"L{index // 4 + 1}J{index % 4 + 1}="
                    f"{motor:.2f}/{driver:.2f}C"
                    for index, (motor, driver) in enumerate(latest)
                )
            )
        if diagnostics:
            print("ECAN_PCAP_DIAGNOSTICS=" + " ".join(diagnostics.split())[-500:])
        return 0 if packets else 3
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
