from __future__ import annotations

import csv
import ipaddress
import math
import re
import shlex
import struct
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Mapping

import paramiko

class TemperatureReadError(RuntimeError):
    """The read-only CD1 temperature endpoint could not provide a snapshot."""


@dataclass(frozen=True)
class JointTemperature:
    motor_celsius: float
    driver_celsius: float


@dataclass(frozen=True)
class TemperatureSnapshot:
    captured_at: datetime
    control_host: str
    frames: int
    joints: Mapping[tuple[int, int], JointTemperature]


_FRAMES_RE = re.compile(r"^TEMP_CAPTURE_FRAMES=(\d+)$", re.MULTILINE)
_RESULT_RE = re.compile(
    r"^TEMP_RESULT leg=(\d+) joint=(\d+) "
    r"motor_max=([+-]?[0-9.]+)C driver_max=([+-]?[0-9.]+)C$",
    re.MULTILINE,
)
_SNAPSHOT_HEADER_RE = re.compile(r"^TEMP_SNAPSHOT frames=(\d+)(?:\s|$)")
_SNAPSHOT_VALUE_RE = re.compile(
    r"(?<!\S)L([1-4])J([1-4])="
    r"([+-]?(?:\d+(?:\.\d*)?|\.\d+))/"
    r"([+-]?(?:\d+(?:\.\d*)?|\.\d+))C(?=\s|$)"
)
_MIN_PLAUSIBLE_CELSIUS = -40.0
_MAX_PLAUSIBLE_CELSIUS = 200.0
_ROS_CSV_PREFIX_FIELDS = 3
_ROS_CSV_JOINT_FIELDS = 11
_ROS_CSV_MOTOR_TEMPERATURE_OFFSET = 9
_ROS_CSV_DRIVER_TEMPERATURE_OFFSET = 10
_PCAP_GLOBAL_HEADER_SIZE = 24
_PCAP_PACKET_HEADER_SIZE = 16
_CDR_JOINT_COUNT = 16
_CDR_JOINT_SIZE = 28
_CDR_HEADER_SIZE = 16
_CDR_SERIALIZED_SIZE = 4 + _CDR_HEADER_SIZE + _CDR_JOINT_COUNT * _CDR_JOINT_SIZE
_RAW_FEEDBACK_COMMAND = 0x8921
_RAW_FEEDBACK_DATA_OFFSET = 24
_RAW_FEEDBACK_PREFIX_SIZE = 40
_RAW_JOINT_UNIT_SIZE = 24
_RAW_FEEDBACK_UNIT_OFFSET = _RAW_FEEDBACK_DATA_OFFSET + _RAW_FEEDBACK_PREFIX_SIZE
_RAW_FEEDBACK_DATA_SIZE = _RAW_FEEDBACK_PREFIX_SIZE + 16 * _RAW_JOINT_UNIT_SIZE
_RAW_JOINT_UNIT = struct.Struct("<BBBBfffhhHH")


def parse_temperature_capture(output: str, control_host: str) -> TemperatureSnapshot:
    frames_match = _FRAMES_RE.search(output)
    frames = int(frames_match.group(1)) if frames_match else 0
    joints: dict[tuple[int, int], JointTemperature] = {}
    for leg_text, joint_text, motor_text, driver_text in _RESULT_RE.findall(output):
        joints[(int(leg_text), int(joint_text))] = JointTemperature(
            motor_celsius=float(motor_text),
            driver_celsius=float(driver_text),
        )
    if frames <= 0 or len(joints) != 16:
        compact = " ".join(output.strip().split())[-500:]
        raise TemperatureReadError(
            "温度节点未返回完整16路关节反馈"
            + f"（frames={frames}，joints={len(joints)}/16）"
            + (f"：{compact}" if compact else "")
        )
    return TemperatureSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        joints=joints,
    )


def parse_temperature_snapshot_line(
    line: str,
    control_host: str,
) -> TemperatureSnapshot:
    """Parse one complete latest-value record from the remote 10 Hz stream."""
    line = line.strip()
    header = _SNAPSHOT_HEADER_RE.match(line)
    if header is None:
        raise TemperatureReadError("温度流返回了无法识别的数据")
    frames = int(header.group(1))
    joints: dict[tuple[int, int], JointTemperature] = {}
    for leg_text, joint_text, motor_text, driver_text in _SNAPSHOT_VALUE_RE.findall(line):
        key = (int(leg_text), int(joint_text))
        motor = float(motor_text)
        driver = float(driver_text)
        if not (
            math.isfinite(motor)
            and math.isfinite(driver)
            and _MIN_PLAUSIBLE_CELSIUS <= motor <= _MAX_PLAUSIBLE_CELSIUS
            and _MIN_PLAUSIBLE_CELSIUS <= driver <= _MAX_PLAUSIBLE_CELSIUS
        ):
            raise TemperatureReadError(
                f"关节温度超出有效范围：腿{key[0]} J{key[1]} "
                f"{motor:g}/{driver:g}°C"
            )
        if key in joints:
            raise TemperatureReadError(f"温度流包含重复关节：腿{key[0]} J{key[1]}")
        joints[key] = JointTemperature(motor_celsius=motor, driver_celsius=driver)
    if frames <= 0 or len(joints) != 16:
        raise TemperatureReadError(
            f"温度流不是完整16路反馈（frames={frames}，joints={len(joints)}/16）"
        )
    return TemperatureSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        joints=joints,
    )


def parse_process_temperature_line(
    line: str,
    control_host: str,
    frames: int,
) -> TemperatureSnapshot:
    """Parse a checksum-validated frame copied from vendor process memory."""
    fields = line.strip().split()
    if len(fields) != 18 or fields[0] != "CD1_TEMPERATURE_V1":
        raise TemperatureReadError("旧进程温度旁路返回了无法识别的数据")
    if not fields[1].startswith("source_ns="):
        raise TemperatureReadError("旧进程温度旁路缺少源时间")
    joints: dict[tuple[int, int], JointTemperature] = {}
    for field in fields[2:]:
        try:
            name, raw_values = field.split("=", 1)
            values = raw_values.split(",")
            match = re.fullmatch(r"L([1-4])J([1-4])", name)
            if match is None or len(values) != 7:
                raise ValueError
            key = (int(match.group(1)), int(match.group(2)))
            motor = float(values[3])
            driver = float(values[4])
        except (ValueError, IndexError) as exc:
            raise TemperatureReadError("旧进程温度旁路关节字段无效") from exc
        if key in joints:
            raise TemperatureReadError("旧进程温度旁路包含重复关节")
        if not (
            math.isfinite(motor)
            and math.isfinite(driver)
            and _MIN_PLAUSIBLE_CELSIUS <= motor <= _MAX_PLAUSIBLE_CELSIUS
            and _MIN_PLAUSIBLE_CELSIUS <= driver <= _MAX_PLAUSIBLE_CELSIUS
        ):
            raise TemperatureReadError("旧进程温度旁路包含无效温度")
        joints[key] = JointTemperature(motor, driver)
    if len(joints) != 16:
        raise TemperatureReadError(
            f"旧进程温度旁路不是完整16路（joints={len(joints)}/16）"
        )
    return TemperatureSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        joints=joints,
    )


def parse_temperature_csv_line(
    line: str,
    control_host: str,
    frames: int,
) -> TemperatureSnapshot:
    """Parse one PC-received ``ros2 topic echo --csv`` row."""
    try:
        row = next(csv.reader([line]))
    except (csv.Error, StopIteration) as exc:
        raise TemperatureReadError("温度 CSV 数据无法解析") from exc
    expected = _ROS_CSV_PREFIX_FIELDS + 16 * _ROS_CSV_JOINT_FIELDS
    if len(row) != expected:
        raise TemperatureReadError(
            f"温度 CSV 字段数异常（fields={len(row)}，expected={expected}）"
        )
    joints: dict[tuple[int, int], JointTemperature] = {}
    for index in range(16):
        base = _ROS_CSV_PREFIX_FIELDS + index * _ROS_CSV_JOINT_FIELDS
        try:
            motor = float(row[base + _ROS_CSV_MOTOR_TEMPERATURE_OFFSET])
            driver = float(row[base + _ROS_CSV_DRIVER_TEMPERATURE_OFFSET])
        except (ValueError, IndexError) as exc:
            raise TemperatureReadError(
                f"温度 CSV 第 {index + 1} 路不是有效数字"
            ) from exc
        if not (
            math.isfinite(motor)
            and math.isfinite(driver)
            and _MIN_PLAUSIBLE_CELSIUS <= motor <= _MAX_PLAUSIBLE_CELSIUS
            and _MIN_PLAUSIBLE_CELSIUS <= driver <= _MAX_PLAUSIBLE_CELSIUS
        ):
            raise TemperatureReadError(
                f"关节温度超出有效范围：腿{index // 4 + 1} "
                f"J{index % 4 + 1} {motor:g}/{driver:g}°C"
            )
        joints[(index // 4 + 1, index % 4 + 1)] = JointTemperature(
            motor_celsius=motor,
            driver_celsius=driver,
        )
    return TemperatureSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        joints=joints,
    )


def _validated_temperature(
    motor: float,
    driver: float,
    *,
    leg: int,
    joint: int,
) -> JointTemperature:
    if not (
        math.isfinite(motor)
        and math.isfinite(driver)
        and _MIN_PLAUSIBLE_CELSIUS <= motor <= _MAX_PLAUSIBLE_CELSIUS
        and _MIN_PLAUSIBLE_CELSIUS <= driver <= _MAX_PLAUSIBLE_CELSIUS
    ):
        raise TemperatureReadError(
            f"关节温度超出有效范围：腿{leg} J{joint} "
            f"{motor:g}/{driver:g}°C"
        )
    return JointTemperature(motor_celsius=motor, driver_celsius=driver)


def parse_temperature_cdr_payload(
    payload: bytes,
    control_host: str,
    frames: int,
) -> TemperatureSnapshot:
    """Decode one fixed-size ``drdds/msg/JointsData`` CDR sample on the PC."""
    if len(payload) < _CDR_SERIALIZED_SIZE:
        raise TemperatureReadError(
            f"温度 CDR 数据不完整（bytes={len(payload)}，"
            f"expected={_CDR_SERIALIZED_SIZE}）"
        )
    representation = int.from_bytes(payload[:2], "big")
    if representation not in (0x0000, 0x0001):
        raise TemperatureReadError(
            f"不支持的温度 CDR 编码（representation=0x{representation:04x}）"
        )
    byte_order = "<" if representation == 0x0001 else ">"
    try:
        _frame_id, _seconds, _nanoseconds = struct.unpack_from(
            byte_order + "QiI",
            payload,
            4,
        )
    except struct.error as exc:
        raise TemperatureReadError("温度 CDR 头部无法解析") from exc

    joints: dict[tuple[int, int], JointTemperature] = {}
    offset = 4 + _CDR_HEADER_SIZE
    for index in range(_CDR_JOINT_COUNT):
        try:
            name = payload[offset : offset + 4]
            _data_id, _status_word = struct.unpack_from(
                byte_order + "HH",
                payload,
                offset + 4,
            )
            (
                position,
                torque,
                velocity,
                motor,
                driver,
            ) = struct.unpack_from(byte_order + "fffff", payload, offset + 8)
        except struct.error as exc:
            raise TemperatureReadError(
                f"温度 CDR 第 {index + 1} 路无法解析"
            ) from exc
        if (
            len(name) != 4
            or not any(name)
            or not all(
                math.isfinite(value)
                for value in (position, torque, velocity)
            )
        ):
            raise TemperatureReadError(
                f"温度 CDR 第 {index + 1} 路结构校验失败"
            )
        leg, joint = index // 4 + 1, index % 4 + 1
        joints[(leg, joint)] = _validated_temperature(
            motor,
            driver,
            leg=leg,
            joint=joint,
        )
        offset += _CDR_JOINT_SIZE
    return TemperatureSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        joints=joints,
    )


def parse_raw_temperature_frame(
    frame: bytes,
    control_host: str,
    frames: int,
) -> TemperatureSnapshot | None:
    """Decode a validated passive 0x8921 ECAN frame; never sends a command."""
    minimum_size = _RAW_FEEDBACK_DATA_OFFSET + _RAW_FEEDBACK_DATA_SIZE
    if (
        len(frame) < minimum_size
        or frame[12:16] != b"DRDR"
        or int.from_bytes(frame[18:20], "little") != _RAW_FEEDBACK_COMMAND
    ):
        return None
    data_size = int.from_bytes(frame[20:22], "little")
    if (
        data_size < _RAW_FEEDBACK_DATA_SIZE
        or len(frame) < _RAW_FEEDBACK_DATA_OFFSET + data_size
    ):
        return None
    expected_checksum = int.from_bytes(frame[22:24], "little")
    actual_checksum = (
        sum(frame[_RAW_FEEDBACK_DATA_OFFSET : _RAW_FEEDBACK_DATA_OFFSET + data_size])
        & 0xFFFF
    )
    if actual_checksum != expected_checksum:
        return None

    joints: dict[tuple[int, int], JointTemperature] = {}
    for index in range(16):
        try:
            unit = _RAW_JOINT_UNIT.unpack_from(
                frame,
                _RAW_FEEDBACK_UNIT_OFFSET + index * _RAW_JOINT_UNIT_SIZE,
            )
        except struct.error:
            return None
        marker, _channel, _motor_id, _flags = unit[:4]
        position, velocity, torque = unit[4:7]
        motor_raw, driver_raw = unit[7:9]
        if marker != 0x79 or not all(
            math.isfinite(value) for value in (position, velocity, torque)
        ):
            return None
        leg, joint = index // 4 + 1, index % 4 + 1
        try:
            joints[(leg, joint)] = _validated_temperature(
                motor_raw * 0.01,
                driver_raw * 0.01,
                leg=leg,
                joint=joint,
            )
        except TemperatureReadError:
            return None
    return TemperatureSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        joints=joints,
    )


def parse_temperature_rtps_packet(
    packet: bytes,
    control_host: str,
    frames: int,
) -> TemperatureSnapshot | None:
    """Find and decode a complete JointsData DATA submessage in one packet."""
    rtps_offset = packet.find(b"RTPS")
    if rtps_offset < 0 or rtps_offset + 20 > len(packet):
        return None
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
            return None
        if (
            submessage_id == 0x15
            and flags & 0x04
            and submessage_length >= 20
        ):
            octets_to_inline_qos = int.from_bytes(
                packet[content_offset + 2 : content_offset + 4],
                byte_order,
            )
            payload_offset = content_offset + 4 + octets_to_inline_qos
            payload = packet[payload_offset:content_end]
            if _CDR_SERIALIZED_SIZE <= len(payload) <= _CDR_SERIALIZED_SIZE + 3:
                try:
                    return parse_temperature_cdr_payload(
                        payload,
                        control_host,
                        frames,
                    )
                except TemperatureReadError:
                    pass
        if submessage_length == 0:
            return None
        offset = content_end
    return None


class _PcapStreamDecoder:
    """Incrementally decode bounded libpcap output from an SSH channel."""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self._byte_order: str | None = None

    def feed(self, chunk: bytes) -> list[bytes]:
        self._buffer.extend(chunk)
        if len(self._buffer) > 256 * 1024:
            raise TemperatureReadError("温度抓包缓冲异常增长")
        packets: list[bytes] = []
        if self._byte_order is None:
            if len(self._buffer) < _PCAP_GLOBAL_HEADER_SIZE:
                return packets
            magic = bytes(self._buffer[:4])
            if magic in (b"\xd4\xc3\xb2\xa1", b"\x4d\x3c\xb2\xa1"):
                self._byte_order = "<"
            elif magic in (b"\xa1\xb2\xc3\xd4", b"\xa1\xb2\x3c\x4d"):
                self._byte_order = ">"
            else:
                raise TemperatureReadError(
                    f"温度抓包头无效（magic={magic.hex()}）"
                )
            del self._buffer[:_PCAP_GLOBAL_HEADER_SIZE]
        while len(self._buffer) >= _PCAP_PACKET_HEADER_SIZE:
            assert self._byte_order is not None
            _seconds, _fraction, captured_length, _wire_length = struct.unpack_from(
                self._byte_order + "IIII",
                self._buffer,
            )
            if captured_length <= 0 or captured_length > 4096:
                raise TemperatureReadError(
                    f"温度抓包长度异常（bytes={captured_length}）"
                )
            total = _PCAP_PACKET_HEADER_SIZE + captured_length
            if len(self._buffer) < total:
                break
            packets.append(bytes(self._buffer[_PCAP_PACKET_HEADER_SIZE:total]))
            del self._buffer[:total]
        return packets


def append_temperature_history(
    path: Path,
    snapshot: TemperatureSnapshot,
    *,
    max_file_bytes: int = 2 * 1024 * 1024,
) -> None:
    """Append one snapshot while keeping current + previous files bounded."""
    if max_file_bytes <= 0:
        raise ValueError("max_file_bytes must be positive")
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists() and path.stat().st_size >= max_file_bytes:
        backup = path.with_name(path.stem + ".previous" + path.suffix)
        path.replace(backup)
    write_header = not path.exists()
    with path.open("a", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        if write_header:
            writer.writerow(
                [
                    "captured_at",
                    "control_host",
                    "leg",
                    "joint",
                    "motor_celsius",
                    "driver_celsius",
                ]
            )
        for (leg, joint), reading in sorted(snapshot.joints.items()):
            writer.writerow(
                [
                    snapshot.captured_at.isoformat(),
                    snapshot.control_host,
                    leg,
                    joint,
                    f"{reading.motor_celsius:.3f}",
                    f"{reading.driver_celsius:.3f}",
                ]
            )


def _connection_kwargs(
    *,
    host: str,
    port: int,
    username: str,
    auth_mode: str,
    password: str,
    key_path: str,
) -> dict[str, object]:
    kwargs: dict[str, object] = {
        "hostname": host,
        "port": int(port),
        "username": username,
        "timeout": 8,
        "banner_timeout": 8,
        "auth_timeout": 8,
    }
    if auth_mode == "password":
        if not password:
            raise TemperatureReadError("温度连接缺少 SSH 密码")
        kwargs.update(password=password, allow_agent=False, look_for_keys=False)
    elif auth_mode == "key":
        path = Path(key_path).expanduser()
        if not path.is_file():
            raise TemperatureReadError("温度连接找不到 SSH 私钥")
        kwargs.update(
            key_filename=str(path),
            passphrase=password or None,
            allow_agent=False,
            look_for_keys=False,
        )
    elif auth_mode == "agent":
        kwargs.update(allow_agent=True, look_for_keys=True)
    else:
        raise TemperatureReadError("温度连接认证方式无效")
    return kwargs


@dataclass(frozen=True)
class _CaptureProfile:
    host: str
    interface: str
    mode: str
    capture_filter: str


class _SnapshotRateLimiter:
    """Keep a nominal sample rate without dropping network-buffered frames."""

    def __init__(self, sample_interval: float) -> None:
        self.sample_interval = float(sample_interval)
        self.last_arrival: float | None = None
        self.last_source_ns: int | None = None

    def should_emit(self, snapshot: object, arrival: float) -> bool:
        source_ns = getattr(snapshot, "source_timestamp_ns", None)
        if isinstance(source_ns, int) and source_ns > 0:
            elapsed = (
                None
                if self.last_source_ns is None
                else source_ns - self.last_source_ns
            )
            emit = (
                elapsed is None
                or elapsed <= 0
                or elapsed
                >= int(self.sample_interval * 1_000_000_000 * 0.75)
            )
            if emit:
                self.last_source_ns = source_ns
                self.last_arrival = arrival
            return emit

        elapsed = (
            None
            if self.last_arrival is None
            else arrival - self.last_arrival
        )
        emit = (
            elapsed is None
            or elapsed <= 0
            or elapsed >= self.sample_interval * 0.75
        )
        if emit:
            self.last_arrival = arrival
            self.last_source_ns = None
        return emit


class TemperatureStreamClient:
    """One bounded-memory, reconnecting SSH stream for all 16 temperatures.

    CD1 revisions use either a split ``.103/.106`` topology or one SSH host.
    ``fallback_hosts`` lets the PC try both without running more than one
    subscriber at a time. The remote side is never written to.
    """

    def __init__(
        self,
        *,
        identity_host: str,
        port: int,
        username: str,
        auth_mode: str,
        password: str,
        key_path: str,
        known_hosts_path: Path,
        sudo_password: str,
        source_identity_host: str = "",
        fallback_hosts: tuple[str, ...] = (),
        sample_interval: float = 0.2,
        stale_timeout: float = 3.0,
        process_tap_source_path: Path | None = None,
    ) -> None:
        host = identity_host.strip()
        if not host:
            raise TemperatureReadError("温度连接缺少当前 CD1 主机地址")
        if not 0.05 <= sample_interval <= 5.0:
            raise TemperatureReadError("温度刷新间隔必须在 0.05～5 秒之间")
        if stale_timeout < max(1.0, sample_interval * 3.0):
            raise TemperatureReadError("温度断流超时设置过短")
        self.hosts = tuple(
            dict.fromkeys(
                candidate.strip()
                for candidate in (host, *fallback_hosts)
                if candidate.strip()
            )
        )
        self.host = self.hosts[0]
        self.active_host = self.host
        self.source_identity_host = source_identity_host.strip()
        self.port = int(port)
        self.username = username
        self.auth_mode = auth_mode
        self.password = password
        self.sudo_password = sudo_password
        self.key_path = key_path
        self.known_hosts_path = known_hosts_path
        self.sample_interval = float(sample_interval)
        self.stale_timeout = float(stale_timeout)
        self._process_tap_source: str | None = None
        if process_tap_source_path is not None:
            try:
                process_source = Path(process_tap_source_path).read_text(
                    encoding="utf-8"
                )
            except OSError as exc:
                raise TemperatureReadError(
                    "电脑端旧进程温度兼容脚本不可用"
                ) from exc
            if not process_source.startswith("from __future__ import annotations"):
                raise TemperatureReadError("电脑端旧进程温度兼容脚本格式无效")
            if len(process_source.encode("utf-8")) > 128 * 1024:
                raise TemperatureReadError("电脑端旧进程温度兼容脚本过大")
            self._process_tap_source = process_source
        self._stop_event = threading.Event()
        self._resource_lock = threading.Lock()
        self._client: paramiko.SSHClient | None = None
        self._channel: paramiko.Channel | None = None
        self._trigger_channel: paramiko.Channel | None = None
        self._remote_pid: int | None = None
        self._remote_trigger_pid: int | None = None
        self._remote_interface: str | None = None
        self._remote_mode: str | None = None
        # The fixed 468-byte JointsData CDR sample is carried in 626/658-byte
        # Ethernet frames on current CD1 AOS releases. Keep a compatibility
        # margin, require the RTPS magic at the start of the UDP payload, and
        # filter by the real publisher address. This removes discovery and
        # unrelated DDS traffic before tcpdump wakes user space while avoiding
        # a dynamically allocated subscriber-port dependency.
        rtps_filter = (
            "udp and udp[8:4] = 0x52545053 "
            "and greater 580 and less 750"
        )
        try:
            source_address = str(
                ipaddress.ip_address(self.source_identity_host)
            )
        except ValueError:
            source_address = ""
        if source_address:
            rtps_filter += f" and src host {source_address}"
        profiles: list[_CaptureProfile] = []
        if self._process_tap_source is not None and self.source_identity_host:
            profiles.append(
                _CaptureProfile(
                    host=self.source_identity_host,
                    interface="proc",
                    mode="process",
                    capture_filter="",
                )
            )
        profiles.append(
            _CaptureProfile(
                host=self.host,
                interface="eth0",
                mode="rtps",
                capture_filter=rtps_filter,
            )
        )
        for fallback in fallback_hosts:
            fallback = fallback.strip()
            if not fallback or fallback == self.host:
                continue
            profiles.append(
                _CaptureProfile(
                    host=fallback,
                    interface="eth1",
                    mode="ecan",
                    capture_filter="ether[12:4] = 0x44524452",
                )
            )
        self._profiles = tuple(dict.fromkeys(profiles))

    def stop(self) -> None:
        self._stop_event.set()
        with self._resource_lock:
            channel = self._channel
            trigger_channel = self._trigger_channel
            client = self._client
        if client is not None:
            self._terminate_remote_trigger(client)
            self._terminate_remote_process(client)
        if trigger_channel is not None:
            try:
                trigger_channel.close()
            except Exception:
                pass
        if channel is not None:
            try:
                channel.close()
            except Exception:
                pass
        if client is not None:
            try:
                client.close()
            except Exception:
                pass

    def run(
        self,
        on_snapshot: Callable[[TemperatureSnapshot], None],
        on_state: Callable[[str], None] | None = None,
        on_error: Callable[[TemperatureReadError], None] | None = None,
    ) -> None:
        """Run until ``stop`` is called, reconnecting after bounded backoff."""
        retry_delay = 0.5
        profile_index = 0
        while not self._stop_event.is_set():
            profile = self._profiles[profile_index]
            attempt_host = profile.host
            self.active_host = profile.host
            received_this_attempt = 0
            try:
                if on_state is not None:
                    source_label = {
                        "process": "旧进程只读旁路",
                        "rtps": "DDS数据包",
                        "ecan": "ECAN反馈",
                    }.get(profile.mode, profile.mode)
                    on_state(
                        f"正在连接温度反馈（{attempt_host} "
                        f"{source_label}）…"
                    )

                def received_snapshot(snapshot: TemperatureSnapshot) -> None:
                    nonlocal retry_delay, received_this_attempt
                    retry_delay = 0.5
                    received_this_attempt += 1
                    on_snapshot(snapshot)

                received = self._stream_once(
                    received_snapshot,
                    on_state,
                    profile=profile,
                )
                if self._stop_event.is_set():
                    break
                raise TemperatureReadError(
                    "温度流意外结束"
                    + (f"（已接收 {received} 组）" if received else "")
                )
            except Exception as exc:
                if self._stop_event.is_set():
                    break
                error = (
                    exc
                    if isinstance(exc, TemperatureReadError)
                    else TemperatureReadError(
                        f"温度节点 {attempt_host}:{self.port} 不可用：{exc}"
                    )
                )
                if on_error is not None:
                    on_error(error)
                if on_state is not None:
                    on_state(f"温度反馈中断，{retry_delay:g} 秒后自动重连")
                if len(self._profiles) > 1:
                    preferred_mode = None
                    if received_this_attempt > 0 and profile.mode == "rtps":
                        preferred_mode = "process"
                    elif received_this_attempt > 0 and profile.mode == "process":
                        preferred_mode = "rtps"
                    if preferred_mode is not None:
                        preferred_index = next(
                            (
                                index
                                for index, candidate in enumerate(self._profiles)
                                if candidate.mode == preferred_mode
                            ),
                            None,
                        )
                        if preferred_index is not None:
                            profile_index = preferred_index
                        else:
                            profile_index = (profile_index + 1) % len(self._profiles)
                    else:
                        profile_index = (profile_index + 1) % len(self._profiles)
                if self._stop_event.wait(retry_delay):
                    break
                retry_delay = min(5.0, retry_delay * 2.0)
            else:
                retry_delay = 0.5
            finally:
                self._close_resources()

    def _parse_stream_packet(
        self,
        packet: bytes,
        stream_host: str,
        frames: int,
        mode: str,
    ) -> TemperatureSnapshot | None:
        """Decode one packet for this stream.

        Subclasses can reuse the exact same bounded capture, reconnect and
        cleanup path for other fields in ``drdds/msg/JointsData`` without
        starting a second remote subscriber.
        """
        if mode == "rtps":
            return parse_temperature_rtps_packet(
                packet,
                stream_host,
                frames,
            )
        return parse_raw_temperature_frame(
            packet,
            stream_host,
            frames,
        )

    def _trigger_qos_reliability(self) -> str:
        return "best_effort"

    def _parse_process_line(
        self,
        line: str,
        stream_host: str,
        frames: int,
    ) -> TemperatureSnapshot:
        return parse_process_temperature_line(line, stream_host, frames)

    def _stream_once(
        self,
        on_snapshot: Callable[[TemperatureSnapshot], None],
        on_state: Callable[[str], None] | None,
        *,
        profile: _CaptureProfile,
    ) -> int:
        stream_host = profile.host
        client = paramiko.SSHClient()
        with self._resource_lock:
            self._client = client
        if self.known_hosts_path.exists():
            client.load_host_keys(str(self.known_hosts_path))
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        client.connect(
            **_connection_kwargs(
                host=stream_host,
                port=self.port,
                username=self.username,
                auth_mode=self.auth_mode,
                password=self.password,
                key_path=self.key_path,
            )
        )
        self.known_hosts_path.parent.mkdir(parents=True, exist_ok=True)
        client.save_host_keys(str(self.known_hosts_path))
        # Clean up only this client instance's previously recorded PID. No
        # remote files, services, or other processes are touched.
        self._terminate_remote_process(client)
        transport = client.get_transport()
        if transport is None or not transport.is_active():
            raise TemperatureReadError("温度 SSH 连接在启动采集前已断开")
        transport.set_keepalive(10)
        channel = transport.open_session(timeout=10)
        channel.set_combine_stderr(False)
        with self._resource_lock:
            self._channel = channel

        if profile.mode == "process":
            return self._stream_process_memory(
                channel,
                on_snapshot,
                on_state,
                stream_host=stream_host,
            )

        # tcpdump is already part of the robot image. It only mirrors existing
        # packets to stdout; decoding, validation and history all stay on the
        # PC. No source, executable, configuration or temporary file is copied
        # to the robot.
        root_capture = (
            "tcpdump_path=$(command -v tcpdump 2>/dev/null || true); "
            "test -n \"$tcpdump_path\" || { "
            "echo TEMP_PCAP_NO_TCPDUMP >&2; exit 42; }; "
            "printf 'TEMP_PCAP_PID=%s\\n' \"$$\" >&2; "
            f"printf 'TEMP_PCAP_SOURCE={profile.mode}:{profile.interface}\\n' >&2; "
            "exec \"$tcpdump_path\" "
            f"-n -i {shlex.quote(profile.interface)} "
            "--immediate-mode -B 256 -s 1024 -U -w - "
            f"{shlex.quote(profile.capture_filter)}"
        )
        sudo_runner = "sudo -S -p ''" if self.sudo_password else "sudo -n"
        read_only_command = (
            f"exec {sudo_runner} sh -c {shlex.quote(root_capture)}"
        )
        channel.exec_command("bash -lc " + shlex.quote(read_only_command))
        if self.sudo_password:
            channel.sendall((self.sudo_password + "\n").encode("utf-8"))
        channel.shutdown_write()

        trigger_channel: paramiko.Channel | None = None
        if profile.mode == "rtps":
            # Fast DDS publishes this topic only while a reader is matched.
            # The explicit type skips slow graph/type discovery. ``--filter
            # False`` prevents formatting or forwarding the large message.
            # tcpdump remains the sole data path and all CDR decoding stays on
            # the PC.
            trigger_channel = transport.open_session(timeout=10)
            trigger_channel.set_combine_stderr(False)
            with self._resource_lock:
                self._trigger_channel = trigger_channel
            trigger_command = (
                "printf 'TEMP_TRIGGER_PID=%s\\n' \"$$\" >&2; "
                "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; "
                "exec ros2 topic echo --no-daemon /JOINTS_DATA_10HZ "
                "drdds/msg/JointsData --filter False "
                "--qos-depth 1 --qos-history keep_last "
                f"--qos-reliability {self._trigger_qos_reliability()} "
                "--qos-durability volatile >/dev/null"
            )
            trigger_channel.exec_command(
                "bash -lc " + shlex.quote(trigger_command)
            )
            trigger_channel.shutdown_write()

        pcap_decoder = _PcapStreamDecoder()
        stderr_pending = bytearray()
        trigger_stderr_pending = bytearray()
        diagnostics: list[str] = []
        received = 0
        source_frames = 0
        started_at = time.monotonic()
        last_snapshot_at: float | None = None
        emission_limiter = _SnapshotRateLimiter(self.sample_interval)
        waiting_reported = False
        while not self._stop_event.is_set():
            got_bytes = False

            # Markers and tcpdump diagnostics are text on stderr. Parse these
            # before stdout so the exact PID is available even if the caller
            # stops on the first valid sample.
            while channel.recv_stderr_ready():
                chunk = channel.recv_stderr(4096)
                if not chunk:
                    break
                got_bytes = True
                stderr_pending.extend(chunk)
                if len(stderr_pending) > 65536:
                    del stderr_pending[:-65536]
                while b"\n" in stderr_pending:
                    raw_line, _, remainder = stderr_pending.partition(b"\n")
                    stderr_pending = bytearray(remainder)
                    line = raw_line.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    pid_match = re.fullmatch(r"TEMP_PCAP_PID=(\d+)", line)
                    source_match = re.fullmatch(
                        r"TEMP_PCAP_SOURCE=(rtps|ecan):([A-Za-z0-9_.:-]+)",
                        line,
                    )
                    if source_match is not None:
                        with self._resource_lock:
                            self._remote_mode = source_match.group(1)
                            self._remote_interface = source_match.group(2)
                    elif pid_match is not None:
                        with self._resource_lock:
                            self._remote_pid = int(pid_match.group(1))
                    else:
                        diagnostics.append(line)
                        del diagnostics[:-8]

            if trigger_channel is not None:
                while trigger_channel.recv_stderr_ready():
                    chunk = trigger_channel.recv_stderr(4096)
                    if not chunk:
                        break
                    got_bytes = True
                    trigger_stderr_pending.extend(chunk)
                    if len(trigger_stderr_pending) > 65536:
                        del trigger_stderr_pending[:-65536]
                    while b"\n" in trigger_stderr_pending:
                        raw_line, _, remainder = trigger_stderr_pending.partition(
                            b"\n"
                        )
                        trigger_stderr_pending = bytearray(remainder)
                        line = raw_line.decode(
                            "utf-8",
                            errors="replace",
                        ).strip()
                        match = re.fullmatch(
                            r"TEMP_TRIGGER_PID=(\d+)",
                            line,
                        )
                        if match is not None:
                            with self._resource_lock:
                                self._remote_trigger_pid = int(match.group(1))
                        elif line:
                            diagnostics.append("DDS触发器: " + line)
                            del diagnostics[:-8]

            while not self._stop_event.is_set() and channel.recv_ready():
                chunk = channel.recv(16384)
                if not chunk:
                    break
                got_bytes = True
                for packet in pcap_decoder.feed(chunk):
                    candidate_frames = source_frames + 1
                    snapshot = self._parse_stream_packet(
                        packet,
                        stream_host,
                        candidate_frames,
                        profile.mode,
                    )
                    if snapshot is not None:
                        source_frames = candidate_frames
                        snapshot_at = time.monotonic()
                        last_snapshot_at = snapshot_at
                        if waiting_reported or received == 0:
                            if on_state is not None:
                                source_label = (
                                    "DDS只读数据包"
                                    if profile.mode == "rtps"
                                    else "ECAN只读反馈"
                                )
                                on_state(
                                    f"温度实时反馈已连接（{stream_host} "
                                    f"{source_label}，16/16）"
                                )
                            waiting_reported = False
                        # The robot may deliver several already timestamped
                        # DDS samples in one SSH read. Throttling by their PC
                        # processing time drops valid 5 Hz points whenever a
                        # network buffer releases a burst. Prefer the robot's
                        # monotonic source timestamp when the full-joint
                        # decoder exposes it; fall back to arrival time for
                        # legacy temperature-only/raw ECAN snapshots. A small
                        # tolerance absorbs normal scheduler jitter while a
                        # 10 Hz producer is still reduced to about 5 Hz.
                        if emission_limiter.should_emit(snapshot, snapshot_at):
                            received += 1
                            on_snapshot(snapshot)

            now = time.monotonic()
            silence = (
                now - started_at
                if last_snapshot_at is None
                else now - last_snapshot_at
            )
            if silence >= self.stale_timeout and not waiting_reported:
                if on_state is not None:
                    on_state(
                        "等待设备温度反馈；机器休眠或关节断电时不会产生温度帧"
                    )
                waiting_reported = True
            # If this profile has never produced one valid frame, give the
            # compatibility profile a chance. Once a profile has worked, keep
            # its passive capture alive across robot sleep instead of churning
            # SSH connections.
            if (
                last_snapshot_at is None
                and silence >= max(12.0, self.stale_timeout * 4.0)
            ):
                raise TemperatureReadError(
                    f"{stream_host} 连续 {silence:.1f} 秒没有完整16路温度，"
                    "正在尝试兼容路径"
                )
            if (
                last_snapshot_at is not None
                and silence >= max(3.0, self.stale_timeout * 2.0)
            ):
                raise TemperatureReadError(
                    f"{stream_host} 完整16路温度反馈已中断 {silence:.1f} 秒，"
                    "正在切换实时反馈源"
                )
            if (
                channel.exit_status_ready()
                and not channel.recv_ready()
                and not channel.recv_stderr_ready()
            ):
                code = channel.recv_exit_status()
                detail = "；".join(diagnostics[-8:])
                raise TemperatureReadError(
                    f"温度只读抓包进程退出，exit={code}"
                    + (f"：{detail}" if detail else "")
                )
            if (
                trigger_channel is not None
                and trigger_channel.exit_status_ready()
                and not trigger_channel.recv_stderr_ready()
            ):
                code = trigger_channel.recv_exit_status()
                detail = "；".join(diagnostics[-8:])
                raise TemperatureReadError(
                    f"DDS 温度只读订阅触发器退出，exit={code}"
                    + (f"：{detail}" if detail else "")
                )
            if not got_bytes:
                self._stop_event.wait(0.02)
        return received

    def _stream_process_memory(
        self,
        channel: paramiko.Channel,
        on_snapshot: Callable[[TemperatureSnapshot], None],
        on_state: Callable[[str], None] | None,
        *,
        stream_host: str,
    ) -> int:
        source = self._process_tap_source
        if source is None:
            raise TemperatureReadError("旧进程温度兼容脚本未配置")
        sudo_runner = "sudo -S -p ''" if self.sudo_password else "sudo -n"
        command = (
            f"exec {sudo_runner} python3 -u - --duration 86400 "
            f"--interval {self.sample_interval:g} --startup-timeout 3"
        )
        channel.exec_command("bash -lc " + shlex.quote(command))
        stdin_payload = (
            ((self.sudo_password + "\n") if self.sudo_password else "")
            + source
        ).encode("utf-8")
        channel.sendall(stdin_payload)
        channel.shutdown_write()

        stdout_pending = bytearray()
        stderr_pending = bytearray()
        diagnostics: list[str] = []
        received = 0
        started_at = time.monotonic()
        last_snapshot_at: float | None = None
        waiting_reported = False
        while not self._stop_event.is_set():
            got_bytes = False
            while channel.recv_stderr_ready():
                chunk = channel.recv_stderr(4096)
                if not chunk:
                    break
                got_bytes = True
                stderr_pending.extend(chunk)
                if len(stderr_pending) > 65536:
                    del stderr_pending[:-65536]
                while b"\n" in stderr_pending:
                    raw_line, _, remainder = stderr_pending.partition(b"\n")
                    stderr_pending = bytearray(remainder)
                    line = raw_line.decode("utf-8", errors="replace").strip()
                    match = re.fullmatch(r"PROCESS_TAP_HELPER_PID=(\d+)", line)
                    if match is not None:
                        with self._resource_lock:
                            self._remote_pid = int(match.group(1))
                            self._remote_interface = "proc"
                            self._remote_mode = "process"
                    elif line:
                        diagnostics.append(line)
                        del diagnostics[:-8]

            while channel.recv_ready():
                chunk = channel.recv(16384)
                if not chunk:
                    break
                got_bytes = True
                stdout_pending.extend(chunk)
                if len(stdout_pending) > 262144:
                    raise TemperatureReadError("旧进程温度旁路输出异常增长")
                while b"\n" in stdout_pending:
                    raw_line, _, remainder = stdout_pending.partition(b"\n")
                    stdout_pending = bytearray(remainder)
                    line = raw_line.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    if not line.startswith("CD1_TEMPERATURE_V1 "):
                        diagnostics.append(line)
                        del diagnostics[:-8]
                        continue
                    candidate_frames = received + 1
                    snapshot = self._parse_process_line(
                        line,
                        stream_host,
                        candidate_frames,
                    )
                    received = candidate_frames
                    last_snapshot_at = time.monotonic()
                    if waiting_reported or received == 1:
                        if on_state is not None:
                            on_state(
                                f"温度实时反馈已连接（{stream_host} "
                                "旧进程只读旁路，16/16）"
                            )
                        waiting_reported = False
                    on_snapshot(snapshot)

            now = time.monotonic()
            silence = (
                now - started_at
                if last_snapshot_at is None
                else now - last_snapshot_at
            )
            if silence >= self.stale_timeout and not waiting_reported:
                if on_state is not None:
                    on_state("等待旧运动进程的完整16路温度反馈")
                waiting_reported = True
            if (
                last_snapshot_at is not None
                and silence >= max(3.0, self.stale_timeout * 2.0)
            ):
                raise TemperatureReadError(
                    f"旧进程温度反馈已中断 {silence:.1f} 秒，正在尝试兼容路径"
                )
            if (
                channel.exit_status_ready()
                and not channel.recv_ready()
                and not channel.recv_stderr_ready()
            ):
                code = channel.recv_exit_status()
                detail = "；".join(diagnostics[-8:])
                raise TemperatureReadError(
                    f"旧进程温度旁路退出，exit={code}"
                    + (f"：{detail}" if detail else "")
                )
            if not got_bytes:
                self._stop_event.wait(0.02)
        return received

    def _terminate_remote_process(
        self,
        client: paramiko.SSHClient,
    ) -> None:
        with self._resource_lock:
            remote_pid = self._remote_pid
            remote_interface = self._remote_interface
            remote_mode = self._remote_mode
        if remote_pid is None or not remote_interface or not remote_mode:
            return
        try:
            # Only terminate the exact PID created by this instance, after
            # verifying both its executable and capture arguments. Never use a
            # broad name match or touch another tcpdump session.
            if remote_mode == "process":
                root_kill = (
                    f"pid={remote_pid}; "
                    "valid_capture() { "
                    "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" 2>/dev/null || true); "
                    "case \"$cmd\" in "
                    "*\"python3 -u - --duration 86400\"*\"--startup-timeout 3\"*) return 0;; "
                    "esac; return 1; }; "
                    "valid_capture && kill -TERM \"$pid\" 2>/dev/null || true; "
                    "i=0; while kill -0 \"$pid\" 2>/dev/null && test $i -lt 20; do "
                    "sleep 0.1; i=$((i+1)); done; "
                    "valid_capture && kill -KILL \"$pid\" 2>/dev/null || true"
                )
            else:
                root_kill = (
                    f"pid={remote_pid}; "
                    f"iface={shlex.quote(remote_interface)}; "
                    "valid_capture() { "
                    "exe=$(readlink \"/proc/$pid/exe\" 2>/dev/null || true); "
                    "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" 2>/dev/null || true); "
                    "test \"${exe##*/}\" = tcpdump || return 1; "
                    "case \"$cmd\" in *\"-i $iface\"*\"-w -\"*) return 0;; esac; "
                    "return 1; }; "
                    "valid_capture && kill -TERM \"$pid\" 2>/dev/null || true; "
                    "i=0; while kill -0 \"$pid\" 2>/dev/null && test $i -lt 20; do "
                    "sleep 0.1; i=$((i+1)); done; "
                    "valid_capture && kill -KILL \"$pid\" 2>/dev/null || true"
                )
            sudo_runner = "sudo -S -p ''" if self.sudo_password else "sudo -n"
            kill_command = (
                "bash -lc "
                + shlex.quote(
                    f"exec {sudo_runner} sh -c {shlex.quote(root_kill)}"
                )
            )
            stdin, stdout, _stderr = client.exec_command(kill_command, timeout=8)
            if self.sudo_password:
                stdin.write(self.sudo_password + "\n")
                stdin.flush()
            try:
                stdin.channel.shutdown_write()
            except Exception:
                pass
            stdout.channel.recv_exit_status()
        except Exception:
            # A dead SSH connection cannot be used for cleanup. tcpdump exits
            # on its broken stdout pipe and is also a child of this sshd
            # session.
            pass
        finally:
            with self._resource_lock:
                if self._remote_pid == remote_pid:
                    self._remote_pid = None
                    self._remote_interface = None
                    self._remote_mode = None

    def _terminate_remote_trigger(
        self,
        client: paramiko.SSHClient,
    ) -> None:
        with self._resource_lock:
            remote_pid = self._remote_trigger_pid
        if remote_pid is None:
            return
        try:
            marker = shlex.quote(
                "ros2 topic echo --no-daemon /JOINTS_DATA_10HZ "
                "drdds/msg/JointsData --filter False"
            )
            kill_command = (
                f"pid={remote_pid}; "
                "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" "
                "2>/dev/null || true); "
                f"case \"$cmd\" in *{marker}*) "
                "kill -INT \"$pid\" 2>/dev/null || true;; esac; "
                "i=0; while kill -0 \"$pid\" 2>/dev/null "
                "&& test $i -lt 20; do sleep 0.1; i=$((i+1)); done; "
                "cmd=$(tr '\\0' ' ' <\"/proc/$pid/cmdline\" "
                "2>/dev/null || true); "
                f"case \"$cmd\" in *{marker}*) "
                "kill -KILL \"$pid\" 2>/dev/null || true;; esac"
            )
            _stdin, stdout, _stderr = client.exec_command(
                kill_command,
                timeout=5,
            )
            stdout.channel.recv_exit_status()
        except Exception:
            pass
        finally:
            with self._resource_lock:
                if self._remote_trigger_pid == remote_pid:
                    self._remote_trigger_pid = None

    def _close_resources(self) -> None:
        with self._resource_lock:
            channel = self._channel
            trigger_channel = self._trigger_channel
            client = self._client
            self._channel = None
            self._trigger_channel = None
            self._client = None
        if client is not None:
            self._terminate_remote_trigger(client)
            self._terminate_remote_process(client)
        if trigger_channel is not None:
            try:
                trigger_channel.close()
            except Exception:
                pass
        if channel is not None:
            try:
                channel.close()
            except Exception:
                pass
        if client is not None:
            try:
                client.close()
            except Exception:
                pass


def read_temperature_snapshot(
    *,
    identity_host: str,
    port: int,
    username: str,
    auth_mode: str,
    password: str,
    key_path: str,
    known_hosts_path: Path,
    sudo_password: str = "",
    source_identity_host: str = "",
    fallback_hosts: tuple[str, ...] = (),
    duration: float = 15.0,
) -> TemperatureSnapshot:
    """Synchronously wait for one passive all-joint snapshot.

    This convenience wrapper uses the same bounded PCAP decoder as the main
    stream and never shares the motion controller's SSH transport.
    """
    control_host = identity_host.strip()
    if not control_host:
        raise TemperatureReadError("温度连接缺少当前 CD1 主机地址")
    if not 1.0 <= duration <= 300.0:
        raise TemperatureReadError("温度单次读取时限必须在 1～300 秒之间")
    monitor = TemperatureStreamClient(
        identity_host=control_host,
        port=port,
        username=username,
        auth_mode=auth_mode,
        password=password,
        key_path=key_path,
        known_hosts_path=known_hosts_path,
        sudo_password=sudo_password,
        source_identity_host=source_identity_host,
        fallback_hosts=fallback_hosts,
    )
    latest: TemperatureSnapshot | None = None

    def received(snapshot: TemperatureSnapshot) -> None:
        nonlocal latest
        latest = snapshot
        monitor._stop_event.set()

    timer = threading.Timer(duration, monitor.stop)
    timer.daemon = True
    timer.start()
    try:
        monitor.run(received)
    finally:
        timer.cancel()
        monitor.stop()
    if latest is None:
        raise TemperatureReadError(
            f"{control_host} 在 {duration:g} 秒内没有完整16路温度；"
            "机器可能处于休眠或关节断电状态"
        )
    return latest
