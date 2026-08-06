from __future__ import annotations

"""Inspect the discovery datagrams created by a short-lived ROS subscription.

All capture parsing is on the PC. The robot runs only its installed ros2 and
tcpdump commands; no file is created or modified.
"""

import ipaddress
import re
import shlex
import struct
import sys
import time
from collections import Counter
from pathlib import Path

import paramiko


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller.connection_defaults import load_cd1_connection_defaults
from controller.temperature import _PcapStreamDecoder


def udp_datagram(packet: bytes) -> tuple[str, str, int, int, bytes] | None:
    if len(packet) < 42 or packet[12:14] != b"\x08\x00":
        return None
    ip_offset = 14
    ihl = (packet[ip_offset] & 0x0F) * 4
    if ihl < 20 or len(packet) < ip_offset + ihl + 8:
        return None
    if packet[ip_offset + 9] != 17:
        return None
    udp_offset = ip_offset + ihl
    udp_length = int.from_bytes(packet[udp_offset + 4 : udp_offset + 6], "big")
    if udp_length < 8 or udp_offset + udp_length > len(packet):
        return None
    return (
        str(ipaddress.ip_address(packet[ip_offset + 12 : ip_offset + 16])),
        str(ipaddress.ip_address(packet[ip_offset + 16 : ip_offset + 20])),
        int.from_bytes(packet[udp_offset : udp_offset + 2], "big"),
        int.from_bytes(packet[udp_offset + 2 : udp_offset + 4], "big"),
        packet[udp_offset + 8 : udp_offset + udp_length],
    )


def command(
    client: paramiko.SSHClient,
    script: str,
    *,
    sudo_password: str = "",
) -> str:
    stdin, stdout, stderr = client.exec_command(
        "bash -lc " + shlex.quote(script),
        timeout=10,
    )
    if sudo_password:
        stdin.write(sudo_password + "\n")
        stdin.flush()
    try:
        stdin.channel.shutdown_write()
    except Exception:
        pass
    output = stdout.read() + stderr.read()
    stdout.channel.recv_exit_status()
    return output.decode("utf-8", errors="replace")


def main() -> int:
    settings = load_cd1_connection_defaults()
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        hostname=str(settings["host"]),
        port=int(settings["port"]),
        username=str(settings["username"]),
        password=str(settings["ssh_password"]),
        timeout=8,
        auth_timeout=8,
        banner_timeout=8,
        allow_agent=False,
        look_for_keys=False,
    )
    capture_channel = None
    trigger_channel = None
    capture_pid = 0
    trigger_pid = 0
    packets: list[bytes] = []
    decoder = _PcapStreamDecoder()
    try:
        transport = client.get_transport()
        assert transport is not None
        capture_channel = transport.open_session(timeout=8)
        root_capture = (
            "printf 'CAPTURE_PID=%s\\n' \"$$\" >&2; "
            "exec tcpdump -n -i eth0 -B 256 -s 2048 -U -w - "
            "'udp portrange 7400-7600'"
        )
        capture_channel.exec_command(
            "bash -lc "
            + shlex.quote(
                "exec sudo -S -p '' sh -c " + shlex.quote(root_capture)
            )
        )
        capture_channel.sendall(
            (str(settings["sudo_password"]) + "\n").encode("utf-8")
        )
        capture_channel.shutdown_write()
        deadline = time.monotonic() + 3.0
        stderr = bytearray()
        while time.monotonic() < deadline and not capture_pid:
            if capture_channel.recv_stderr_ready():
                stderr.extend(capture_channel.recv_stderr(4096))
                match = re.search(rb"CAPTURE_PID=(\d+)", stderr)
                if match:
                    capture_pid = int(match.group(1))
            time.sleep(0.02)
        if not capture_pid:
            raise RuntimeError("tcpdump did not report its PID")

        baseline_deadline = time.monotonic() + 1.0
        while time.monotonic() < baseline_deadline:
            while capture_channel.recv_ready():
                for packet in decoder.feed(capture_channel.recv(32768)):
                    if len(packets) < 10000:
                        packets.append(packet)
            time.sleep(0.01)
        baseline_packet_count = len(packets)

        trigger_channel = transport.open_session(timeout=8)
        trigger = (
            "printf 'TRIGGER_PID=%s\\n' \"$$\" >&2; "
            "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
            "exec ros2 topic echo --no-daemon /JOINTS_DATA_10HZ "
            "--field header.frame_id --qos-depth 1 "
            "--qos-history keep_last --qos-reliability best_effort "
            "--qos-durability volatile >/dev/null"
        )
        trigger_channel.exec_command("bash -lc " + shlex.quote(trigger))
        trigger_stderr = bytearray()
        deadline = time.monotonic() + 2.5
        while time.monotonic() < deadline:
            if trigger_channel.recv_stderr_ready():
                trigger_stderr.extend(trigger_channel.recv_stderr(4096))
                match = re.search(rb"TRIGGER_PID=(\d+)", trigger_stderr)
                if match:
                    trigger_pid = int(match.group(1))
            while capture_channel.recv_ready():
                for packet in decoder.feed(capture_channel.recv(32768)):
                    if len(packets) < 10000:
                        packets.append(packet)
            time.sleep(0.01)
        if not trigger_pid:
            raise RuntimeError("ROS trigger did not report its PID")

        command(
            client,
            (
                f"pid={trigger_pid}; "
                "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" 2>/dev/null || true); "
                "case \"$cmd\" in "
                "*'ros2 topic echo --no-daemon /JOINTS_DATA_10HZ'*) "
                "kill -INT \"$pid\" 2>/dev/null || true;; esac"
            ),
        )
        time.sleep(0.5)
        while capture_channel.recv_ready():
            packets.extend(decoder.feed(capture_channel.recv(32768)))

        parsed = [
            (packet, datagram)
            for packet in packets
            if (datagram := udp_datagram(packet)) is not None
        ]
        baseline_parsed = [
            (packet, datagram)
            for packet in packets[:baseline_packet_count]
            if (datagram := udp_datagram(packet)) is not None
        ]
        baseline_prefixes = Counter()
        for _packet, datagram in baseline_parsed:
            src, _dst, _source_port, _destination_port, payload = datagram
            rtps = payload.find(b"RTPS")
            if src == str(settings["host"]) and rtps >= 0 and rtps + 20 <= len(payload):
                baseline_prefixes[payload[rtps + 8 : rtps + 20].hex()] += 1
        outgoing_prefixes = Counter()
        outgoing_strings: dict[str, set[str]] = {}
        for _packet, datagram in parsed:
            src, _dst, _source_port, _destination_port, payload = datagram
            rtps = payload.find(b"RTPS")
            if src != str(settings["host"]) or rtps < 0 or rtps + 20 > len(payload):
                continue
            prefix = payload[rtps + 8 : rtps + 20].hex()
            outgoing_prefixes[prefix] += 1
            values = outgoing_strings.setdefault(prefix, set())
            for match in re.findall(rb"[\x20-\x7e]{5,}", payload):
                values.add(match[:100].decode("ascii", errors="replace"))
        topic_packets = [
            (packet, datagram)
            for packet, datagram in parsed
            if b"JOINTS_DATA_10HZ" in datagram[4]
        ]
        prefixes = Counter()
        for _packet, datagram in topic_packets:
            payload = datagram[4]
            rtps = payload.find(b"RTPS")
            if rtps >= 0 and rtps + 20 <= len(payload):
                prefixes[payload[rtps + 8 : rtps + 20].hex()] += 1
        print(
            f"DDS_TEMPLATE_SUMMARY packets={len(packets)} "
            f"baseline_packets={baseline_packet_count} "
            f"udp={len(parsed)} topic_packets={len(topic_packets)} "
            f"prefixes={prefixes.most_common()}"
        )
        new_prefixes = [
            (prefix, count)
            for prefix, count in outgoing_prefixes.most_common()
            if prefix not in baseline_prefixes
        ]
        print(
            f"DDS_BASELINE_PREFIXES={baseline_prefixes.most_common(40)} "
            f"new={new_prefixes[:20]}"
        )
        print(f"DDS_OUTGOING_PREFIXES={outgoing_prefixes.most_common(40)}")
        for prefix, count in outgoing_prefixes.most_common(20):
            strings = sorted(outgoing_strings.get(prefix, set()))
            print(
                f"DDS_OUTGOING_STRINGS prefix={prefix} count={count} "
                f"values={strings[:20]}"
            )
        for index, (_packet, datagram) in enumerate(topic_packets[:20]):
            src, dst, source_port, destination_port, payload = datagram
            rtps = payload.find(b"RTPS")
            prefix = (
                payload[rtps + 8 : rtps + 20].hex()
                if rtps >= 0 and rtps + 20 <= len(payload)
                else "-"
            )
            print(
                f"DDS_TOPIC_PACKET index={index} {src}:{source_port} "
                f"to={dst}:{destination_port} bytes={len(payload)} "
                f"prefix={prefix}"
            )
        if prefixes:
            prefix_bytes = bytes.fromhex(prefixes.most_common(1)[0][0])
            matching = []
            for _packet, datagram in parsed:
                payload = datagram[4]
                rtps = payload.find(b"RTPS")
                if (
                    rtps >= 0
                    and payload[rtps + 8 : rtps + 20] == prefix_bytes
                ):
                    matching.append(datagram)
            routes = Counter(
                (src, dst, source_port, destination_port, len(payload))
                for src, dst, source_port, destination_port, payload in matching
            )
            print(
                f"DDS_PREFIX_PACKETS count={len(matching)} "
                f"routes={routes.most_common(40)}"
            )
        return 0 if topic_packets else 2
    finally:
        if trigger_pid:
            command(
                client,
                (
                    f"pid={trigger_pid}; "
                    "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" "
                    "2>/dev/null || true); "
                    "case \"$cmd\" in *'ros2 topic echo --no-daemon "
                    "/JOINTS_DATA_10HZ'*) kill -KILL \"$pid\" "
                    "2>/dev/null || true;; esac"
                ),
            )
        if capture_pid:
            command(
                client,
                (
                    "exec sudo -S -p '' sh -c "
                    + shlex.quote(
                        f"pid={capture_pid}; "
                        "exe=$(readlink \"/proc/$pid/exe\" 2>/dev/null || true); "
                        "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" "
                        "2>/dev/null || true); "
                        "if test \"${exe##*/}\" = tcpdump; then "
                        "case \"$cmd\" in *'-i eth0'*'-w -'*) "
                        "kill -TERM \"$pid\" 2>/dev/null || true;; esac; fi"
                    )
                ),
                sudo_password=str(settings["sudo_password"]),
            )
        if trigger_channel is not None:
            trigger_channel.close()
        if capture_channel is not None:
            capture_channel.close()
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
