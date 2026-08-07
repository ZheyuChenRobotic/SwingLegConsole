from __future__ import annotations

"""Read-only, PC-side decoding for the complete CD1 16-joint feedback frame.

The decoder preserves the values reported by ``drdds/msg/JointsData``. It does
not smooth, infer or command anything. Position is the reported angular
position, velocity is the reported angular velocity, and torque is the
reported joint torque. A session tracker can additionally expose changes from
the first complete frame; those changes are not a calibrated external force.
"""

import csv
import math
import re
import struct
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Callable, Mapping
from pathlib import Path

from .temperature import (
    TemperatureReadError,
    TemperatureStreamClient,
    _CDR_HEADER_SIZE,
    _CDR_JOINT_COUNT,
    _CDR_JOINT_SIZE,
    _CDR_SERIALIZED_SIZE,
    _MAX_PLAUSIBLE_CELSIUS,
    _MIN_PLAUSIBLE_CELSIUS,
    _RAW_FEEDBACK_COMMAND,
    _RAW_FEEDBACK_DATA_OFFSET,
    _RAW_FEEDBACK_DATA_SIZE,
    _RAW_FEEDBACK_UNIT_OFFSET,
    _RAW_JOINT_UNIT,
    _RAW_JOINT_UNIT_SIZE,
)


class JointFeedbackReadError(TemperatureReadError):
    """A complete and structurally valid 16-joint frame was not available."""


_TEMPERATURE_TAP_PREFIX = "CD1_TEMPERATURE_V1"
_TEMPERATURE_TAP_JOINT_RE = re.compile(r"L([1-4])J([1-4])")


@dataclass(frozen=True)
class JointFeedback:
    name: str
    data_id: int
    status_word: int
    position_rad: float
    velocity_rad_s: float
    measured_torque_nm: float
    motor_celsius: float
    driver_celsius: float

    @property
    def status_ok(self) -> bool:
        return self.status_word == 1

    @property
    def torque_magnitude_nm(self) -> float:
        return abs(self.measured_torque_nm)


@dataclass(frozen=True)
class JointFeedbackSnapshot:
    captured_at: datetime
    control_host: str
    frames: int
    source_frame_id: int
    source_timestamp_ns: int | None
    joints: Mapping[tuple[int, int], JointFeedback]

    @property
    def all_status_ok(self) -> bool:
        return len(self.joints) == 16 and all(
            reading.status_ok for reading in self.joints.values()
        )


@dataclass(frozen=True)
class TrackedJointFeedback:
    raw: JointFeedback
    displacement_from_start_rad: float
    torque_change_from_start_nm: float


@dataclass(frozen=True)
class TrackedJointFeedbackSnapshot:
    captured_at: datetime
    control_host: str
    frames: int
    source_frame_id: int
    source_timestamp_ns: int | None
    elapsed_source_seconds: float | None
    joints: Mapping[tuple[int, int], TrackedJointFeedback]

    @property
    def all_status_ok(self) -> bool:
        return len(self.joints) == 16 and all(
            reading.raw.status_ok for reading in self.joints.values()
        )


class JointSessionTracker:
    """Track exact changes from the first complete frame in this PC session.

    ``torque_change_from_start_nm`` removes only the first-sample offset. It is
    useful for detecting a change in load, but must not be described as an
    independently calibrated contact force or resistance.
    """

    def __init__(self) -> None:
        self._position_baseline: dict[tuple[int, int], float] | None = None
        self._torque_baseline: dict[tuple[int, int], float] | None = None
        self._source_time_baseline_ns: int | None = None

    def reset(self) -> None:
        self._position_baseline = None
        self._torque_baseline = None
        self._source_time_baseline_ns = None

    def update(
        self,
        snapshot: JointFeedbackSnapshot,
    ) -> TrackedJointFeedbackSnapshot:
        if len(snapshot.joints) != 16:
            raise JointFeedbackReadError(
                f"关节反馈不是完整16路（joints={len(snapshot.joints)}/16）"
            )
        if self._position_baseline is None:
            self._position_baseline = {
                key: value.position_rad for key, value in snapshot.joints.items()
            }
            self._torque_baseline = {
                key: value.measured_torque_nm
                for key, value in snapshot.joints.items()
            }
            self._source_time_baseline_ns = snapshot.source_timestamp_ns
        assert self._torque_baseline is not None
        expected = set(self._position_baseline)
        if set(snapshot.joints) != expected:
            raise JointFeedbackReadError("关节反馈槽位在会话中发生变化")

        elapsed: float | None = None
        if (
            self._source_time_baseline_ns is not None
            and snapshot.source_timestamp_ns is not None
        ):
            delta_ns = (
                snapshot.source_timestamp_ns - self._source_time_baseline_ns
            )
            if delta_ns >= 0:
                elapsed = delta_ns / 1_000_000_000.0

        tracked = {
            key: TrackedJointFeedback(
                raw=value,
                displacement_from_start_rad=(
                    value.position_rad - self._position_baseline[key]
                ),
                torque_change_from_start_nm=(
                    value.measured_torque_nm - self._torque_baseline[key]
                ),
            )
            for key, value in snapshot.joints.items()
        }
        return TrackedJointFeedbackSnapshot(
            captured_at=snapshot.captured_at,
            control_host=snapshot.control_host,
            frames=snapshot.frames,
            source_frame_id=snapshot.source_frame_id,
            source_timestamp_ns=snapshot.source_timestamp_ns,
            elapsed_source_seconds=elapsed,
            joints=tracked,
        )


def append_joint_feedback_history(
    path: Path,
    snapshot: TrackedJointFeedbackSnapshot,
    *,
    max_file_bytes: int = 2 * 1024 * 1024,
) -> None:
    """Persist bounded PC-local angle/temperature history for all 16 joints."""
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
                    "position_rad",
                    "position_deg",
                    "delta_rad",
                    "delta_deg",
                    "motor_celsius",
                    "driver_celsius",
                    "status_word",
                ]
            )
        for (leg, joint), tracked in sorted(snapshot.joints.items()):
            reading = tracked.raw
            writer.writerow(
                [
                    snapshot.captured_at.isoformat(),
                    snapshot.control_host,
                    leg,
                    joint,
                    f"{reading.position_rad:.7f}",
                    f"{math.degrees(reading.position_rad):.4f}",
                    f"{tracked.displacement_from_start_rad:.7f}",
                    f"{math.degrees(tracked.displacement_from_start_rad):.4f}",
                    f"{reading.motor_celsius:.3f}",
                    f"{reading.driver_celsius:.3f}",
                    reading.status_word,
                ]
            )


def parse_temperature_tap_line(
    line: str,
    control_host: str,
    frames: int,
) -> JointFeedbackSnapshot:
    """Parse one 5 Hz frame copied from the active vendor recvfrom call.

    The preload tap never sends or changes a packet. It mirrors the exact
    checksum-valid 0x8921 frame already returned to ``swing_leg_run`` so this
    path remains available when the normal DDS publisher is stopped.
    """
    text = line.removeprefix("[stderr] ").strip()
    fields = text.split()
    if len(fields) != 18 or fields[0] != _TEMPERATURE_TAP_PREFIX:
        raise JointFeedbackReadError("进程内温度反馈格式无效")
    if not fields[1].startswith("source_ns="):
        raise JointFeedbackReadError("进程内温度反馈缺少源时间")
    try:
        source_ns = int(fields[1].split("=", 1)[1])
    except ValueError as exc:
        raise JointFeedbackReadError("进程内温度反馈源时间无效") from exc
    if source_ns <= 0:
        raise JointFeedbackReadError("进程内温度反馈源时间无效")

    joints: dict[tuple[int, int], JointFeedback] = {}
    for field in fields[2:]:
        try:
            name, raw_values = field.split("=", 1)
        except ValueError as exc:
            raise JointFeedbackReadError("进程内温度反馈关节字段无效") from exc
        match = _TEMPERATURE_TAP_JOINT_RE.fullmatch(name)
        values = raw_values.split(",")
        if match is None or len(values) != 7:
            raise JointFeedbackReadError("进程内温度反馈关节字段无效")
        key = (int(match.group(1)), int(match.group(2)))
        if key in joints:
            raise JointFeedbackReadError("进程内温度反馈包含重复关节")
        try:
            position, velocity, torque, motor, driver = map(float, values[:5])
            status_word, data_id = map(int, values[5:])
        except ValueError as exc:
            raise JointFeedbackReadError("进程内温度反馈包含无效数字") from exc
        _validate_values(
            leg=key[0],
            joint=key[1],
            position=position,
            velocity=velocity,
            torque=torque,
            motor=motor,
            driver=driver,
        )
        if not 0 <= status_word <= 0xFFFF or not 0 <= data_id <= 0xFFFF:
            raise JointFeedbackReadError("进程内温度反馈状态字段超出范围")
        joints[key] = JointFeedback(
            name=name,
            data_id=data_id,
            status_word=status_word,
            position_rad=position,
            velocity_rad_s=velocity,
            measured_torque_nm=torque,
            motor_celsius=motor,
            driver_celsius=driver,
        )
    if len(joints) != 16:
        raise JointFeedbackReadError(
            f"进程内温度反馈不是完整16路（joints={len(joints)}/16）"
        )
    return JointFeedbackSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        source_frame_id=source_ns & 0xFFFFFFFF,
        source_timestamp_ns=source_ns,
        joints=joints,
    )


def _joint_name(raw: bytes, leg: int, joint: int) -> str:
    cleaned = raw.rstrip(b"\x00")
    if cleaned and all(32 <= value <= 126 for value in cleaned):
        return cleaned.decode("ascii")
    if any(raw):
        return raw.hex()
    return f"L{leg}J{joint}"


def _validate_values(
    *,
    leg: int,
    joint: int,
    position: float,
    velocity: float,
    torque: float,
    motor: float,
    driver: float,
) -> None:
    if not all(
        math.isfinite(value)
        for value in (position, velocity, torque, motor, driver)
    ):
        raise JointFeedbackReadError(
            f"腿{leg} J{joint} 含有非有限关节反馈值"
        )
    if not (
        _MIN_PLAUSIBLE_CELSIUS <= motor <= _MAX_PLAUSIBLE_CELSIUS
        and _MIN_PLAUSIBLE_CELSIUS <= driver <= _MAX_PLAUSIBLE_CELSIUS
    ):
        raise JointFeedbackReadError(
            f"腿{leg} J{joint} 温度超出有效范围：{motor:g}/{driver:g}°C"
        )


def parse_joint_feedback_cdr_payload(
    payload: bytes,
    control_host: str,
    frames: int,
) -> JointFeedbackSnapshot:
    """Decode one fixed-size ``drdds/msg/JointsData`` CDR sample exactly."""
    if len(payload) < _CDR_SERIALIZED_SIZE:
        raise JointFeedbackReadError(
            f"关节CDR数据不完整（bytes={len(payload)}，"
            f"expected={_CDR_SERIALIZED_SIZE}）"
        )
    representation = int.from_bytes(payload[:2], "big")
    if representation not in (0x0000, 0x0001):
        raise JointFeedbackReadError(
            f"不支持的关节CDR编码（representation=0x{representation:04x}）"
        )
    byte_order = "<" if representation == 0x0001 else ">"
    try:
        source_frame_id, seconds, nanoseconds = struct.unpack_from(
            byte_order + "QiI",
            payload,
            4,
        )
    except struct.error as exc:
        raise JointFeedbackReadError("关节CDR头部无法解析") from exc
    if nanoseconds >= 1_000_000_000:
        raise JointFeedbackReadError(
            f"关节CDR纳秒时间戳无效（nanoseconds={nanoseconds}）"
        )

    joints: dict[tuple[int, int], JointFeedback] = {}
    offset = 4 + _CDR_HEADER_SIZE
    for index in range(_CDR_JOINT_COUNT):
        leg, joint = index // 4 + 1, index % 4 + 1
        try:
            raw_name = payload[offset : offset + 4]
            data_id, status_word = struct.unpack_from(
                byte_order + "HH",
                payload,
                offset + 4,
            )
            position, torque, velocity, motor, driver = struct.unpack_from(
                byte_order + "fffff",
                payload,
                offset + 8,
            )
        except struct.error as exc:
            raise JointFeedbackReadError(
                f"关节CDR第{index + 1}路无法解析"
            ) from exc
        if len(raw_name) != 4 or not any(raw_name):
            raise JointFeedbackReadError(
                f"关节CDR第{index + 1}路名称结构无效"
            )
        _validate_values(
            leg=leg,
            joint=joint,
            position=position,
            velocity=velocity,
            torque=torque,
            motor=motor,
            driver=driver,
        )
        joints[(leg, joint)] = JointFeedback(
            name=_joint_name(raw_name, leg, joint),
            data_id=int(data_id),
            status_word=int(status_word),
            position_rad=float(position),
            velocity_rad_s=float(velocity),
            measured_torque_nm=float(torque),
            motor_celsius=float(motor),
            driver_celsius=float(driver),
        )
        offset += _CDR_JOINT_SIZE

    return JointFeedbackSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        source_frame_id=int(source_frame_id),
        source_timestamp_ns=int(seconds) * 1_000_000_000 + int(nanoseconds),
        joints=joints,
    )


def parse_raw_joint_feedback_frame(
    frame: bytes,
    control_host: str,
    frames: int,
) -> JointFeedbackSnapshot | None:
    """Decode one checksum-valid passive 0x8921 ECAN feedback frame."""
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
        sum(
            frame[
                _RAW_FEEDBACK_DATA_OFFSET :
                _RAW_FEEDBACK_DATA_OFFSET + data_size
            ]
        )
        & 0xFFFF
    )
    if actual_checksum != expected_checksum:
        return None

    joints: dict[tuple[int, int], JointFeedback] = {}
    for index in range(_CDR_JOINT_COUNT):
        leg, joint = index // 4 + 1, index % 4 + 1
        try:
            unit = _RAW_JOINT_UNIT.unpack_from(
                frame,
                _RAW_FEEDBACK_UNIT_OFFSET + index * _RAW_JOINT_UNIT_SIZE,
            )
        except struct.error:
            return None
        marker, channel, motor_id, _flags = unit[:4]
        position, velocity, torque = unit[4:7]
        motor_raw, driver_raw = unit[7:9]
        status_word, data_id = unit[9:11]
        if marker != 0x79:
            return None
        motor = motor_raw * 0.01
        driver = driver_raw * 0.01
        try:
            _validate_values(
                leg=leg,
                joint=joint,
                position=position,
                velocity=velocity,
                torque=torque,
                motor=motor,
                driver=driver,
            )
        except JointFeedbackReadError:
            return None
        joints[(leg, joint)] = JointFeedback(
            name=f"C{channel}M{motor_id}",
            data_id=int(data_id),
            status_word=int(status_word),
            position_rad=float(position),
            velocity_rad_s=float(velocity),
            measured_torque_nm=float(torque),
            motor_celsius=float(motor),
            driver_celsius=float(driver),
        )
    return JointFeedbackSnapshot(
        captured_at=datetime.now(timezone.utc),
        control_host=control_host,
        frames=frames,
        source_frame_id=int(frame[16]),
        source_timestamp_ns=None,
        joints=joints,
    )


def parse_joint_feedback_rtps_packet(
    packet: bytes,
    control_host: str,
    frames: int,
) -> JointFeedbackSnapshot | None:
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
                    return parse_joint_feedback_cdr_payload(
                        payload,
                        control_host,
                        frames,
                    )
                except JointFeedbackReadError:
                    pass
        if submessage_length == 0:
            return None
        offset = content_end
    return None


class JointFeedbackStreamClient(TemperatureStreamClient):
    """10 Hz full-joint stream using the proven bounded read-only transport."""

    def _trigger_qos_reliability(self) -> str:
        # The installed /JOINTS_DATA_10HZ publisher declares RELIABLE QoS.
        # Matching it avoids treating a recoverable transport loss as a valid
        # continuous displacement/torque trace.
        return "reliable"

    def _parse_process_line(
        self,
        line: str,
        stream_host: str,
        frames: int,
    ) -> JointFeedbackSnapshot:
        return parse_temperature_tap_line(line, stream_host, frames)

    def _parse_stream_packet(
        self,
        packet: bytes,
        stream_host: str,
        frames: int,
        mode: str,
    ) -> JointFeedbackSnapshot | None:
        if mode == "rtps":
            return parse_joint_feedback_rtps_packet(
                packet,
                stream_host,
                frames,
            )
        return parse_raw_joint_feedback_frame(
            packet,
            stream_host,
            frames,
        )

    def run(
        self,
        on_snapshot: Callable[[JointFeedbackSnapshot], None],
        on_state: Callable[[str], None] | None = None,
        on_error: Callable[[TemperatureReadError], None] | None = None,
    ) -> None:
        def state(message: str) -> None:
            if on_state is not None:
                on_state(message.replace("温度", "关节状态"))

        super().run(on_snapshot, state, on_error)  # type: ignore[arg-type]
