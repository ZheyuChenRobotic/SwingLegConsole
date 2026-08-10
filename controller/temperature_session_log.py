from __future__ import annotations

"""PC-local, one-file-per-connection temperature and angle history."""

import math
import re
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable, Mapping, TextIO

from .joint_feedback import TrackedJointFeedbackSnapshot


TEMPERATURE_LOG_FORMAT = "CD1_TEMPERATURE_ANGLE_LOG_V1"
TEMPERATURE_SAMPLE_RATE_HZ = 5
TEMPERATURE_LOG_INTERVAL_SECONDS = 2.0
LEGACY_TEMPERATURE_LOG_INTERVAL_SECONDS = 5.0
_SAFE_FILENAME_RE = re.compile(r"[^0-9A-Za-z._-]+")


@dataclass(frozen=True)
class TemperatureLogEntry:
    path: Path
    started_at: str
    ended_at: str
    control_host: str
    snapshots: int | None
    size_bytes: int

    @property
    def is_complete(self) -> bool:
        return bool(self.ended_at)


TemperatureSeriesKey = tuple[int, int, str]


@dataclass(frozen=True)
class TemperatureSeriesPoint:
    captured_at: datetime
    celsius: float
    status_word: int


@dataclass(frozen=True)
class TemperatureLogSeries:
    path: Path
    control_host: str
    series: Mapping[TemperatureSeriesKey, tuple[TemperatureSeriesPoint, ...]]
    malformed_rows: int
    log_interval_seconds: float

    @property
    def point_count(self) -> int:
        return sum(len(points) for points in self.series.values())


class TemperatureSessionLog:
    """Write one UTF-8 text log for one successful GUI connection.

    Incoming telemetry continues at 5 Hz.  The first complete snapshot is
    recorded immediately, then one snapshot is recorded every two monotonic
    seconds.  Connection history keeps all 16 joints; a run-specific log may
    include only that run's enabled axes. Every row repeats the full local
    date/time so each data point remains self-describing when copied alone.
    """

    def __init__(
        self,
        directory: Path,
        *,
        log_interval_seconds: float = TEMPERATURE_LOG_INTERVAL_SECONDS,
        included_axes: Iterable[tuple[int, int]] | None = None,
    ) -> None:
        if log_interval_seconds <= 0:
            raise ValueError("log_interval_seconds must be positive")
        self.directory = Path(directory)
        self.log_interval_seconds = float(log_interval_seconds)
        if included_axes is None:
            self.included_axes: frozenset[tuple[int, int]] | None = None
        else:
            normalized = frozenset(
                (int(leg), int(joint)) for leg, joint in included_axes
            )
            if any(
                leg not in range(1, 5) or joint not in range(1, 5)
                for leg, joint in normalized
            ):
                raise ValueError("included_axes must contain L1J1 through L4J4")
            self.included_axes = normalized
        self._stream: TextIO | None = None
        self._path: Path | None = None
        self._next_record_monotonic: float | None = None
        self._snapshots = 0

    @property
    def is_open(self) -> bool:
        return self._stream is not None

    @property
    def path(self) -> Path | None:
        return self._path

    @property
    def snapshots(self) -> int:
        return self._snapshots

    def start(
        self,
        control_host: str,
        *,
        started_at: datetime | None = None,
    ) -> Path:
        if self.is_open:
            raise RuntimeError("temperature session log is already open")
        local_started = (started_at or datetime.now().astimezone()).astimezone()
        host = control_host.strip() or "unknown-host"
        safe_host = _SAFE_FILENAME_RE.sub("_", host).strip("._-") or "unknown-host"
        self.directory.mkdir(parents=True, exist_ok=True)
        stamp = local_started.strftime("%Y%m%d-%H%M%S-%f")
        path = self.directory / f"temperature-angle-{stamp}-{safe_host}.txt"
        suffix = 1
        while path.exists():
            path = self.directory / (
                f"temperature-angle-{stamp}-{safe_host}-{suffix}.txt"
            )
            suffix += 1

        stream = path.open("x", encoding="utf-8", newline="\n")
        try:
            stream.write(f"# format={TEMPERATURE_LOG_FORMAT}\n")
            stream.write(f"# started_at={_format_local_time(local_started)}\n")
            stream.write(f"# control_host={host}\n")
            stream.write(f"# sample_rate_hz={TEMPERATURE_SAMPLE_RATE_HZ}\n")
            stream.write(
                f"# log_interval_seconds={self.log_interval_seconds:g}\n"
            )
            if self.included_axes is not None:
                stream.write(
                    "# included_axes="
                    + ",".join(
                        f"L{leg}J{joint}"
                        for leg, joint in sorted(self.included_axes)
                    )
                    + "\n"
                )
            stream.write(
                "检测时间\t主机\t腿\t关节\t绝对角度(°)\t相对首帧角度(°)\t"
                "电机温度(°C)\t驱动器温度(°C)\t状态字\n"
            )
            stream.flush()
        except Exception:
            stream.close()
            raise

        self._stream = stream
        self._path = path
        self._next_record_monotonic = None
        self._snapshots = 0
        return path

    def record_if_due(
        self,
        snapshot: TrackedJointFeedbackSnapshot,
        *,
        now_monotonic: float | None = None,
    ) -> bool:
        stream = self._stream
        if stream is None:
            return False
        if len(snapshot.joints) != 16:
            raise ValueError(
                f"temperature log requires 16 joints, got {len(snapshot.joints)}"
            )
        now = time.monotonic() if now_monotonic is None else now_monotonic
        if (
            self._next_record_monotonic is not None
            and now < self._next_record_monotonic
        ):
            return False

        captured_at = _format_local_time(snapshot.captured_at)
        for (leg, joint), tracked in sorted(snapshot.joints.items()):
            if (
                self.included_axes is not None
                and (leg, joint) not in self.included_axes
            ):
                continue
            reading = tracked.raw
            values = (
                reading.position_rad,
                tracked.displacement_from_start_rad,
                reading.motor_celsius,
                reading.driver_celsius,
            )
            if not all(math.isfinite(value) for value in values):
                raise ValueError("temperature log received a non-finite value")
            stream.write(
                f"{captured_at}\t{snapshot.control_host}\t{leg}\t{joint}\t"
                f"{math.degrees(reading.position_rad):.4f}\t"
                f"{math.degrees(tracked.displacement_from_start_rad):.4f}\t"
                f"{reading.motor_celsius:.3f}\t"
                f"{reading.driver_celsius:.3f}\t{reading.status_word}\n"
            )
        stream.flush()
        self._snapshots += 1

        if self._next_record_monotonic is None:
            self._next_record_monotonic = now + self.log_interval_seconds
        else:
            while self._next_record_monotonic <= now:
                self._next_record_monotonic += self.log_interval_seconds
        return True

    def close(
        self,
        reason: str,
        *,
        ended_at: datetime | None = None,
    ) -> Path | None:
        stream = self._stream
        path = self._path
        if stream is None:
            return path
        local_ended = (ended_at or datetime.now().astimezone()).astimezone()
        safe_reason = " ".join(reason.split()) or "connection_closed"
        try:
            stream.write(f"# ended_at={_format_local_time(local_ended)}\n")
            stream.write(f"# close_reason={safe_reason}\n")
            stream.write(f"# snapshots={self._snapshots}\n")
            stream.flush()
        finally:
            stream.close()
            self._stream = None
            self._next_record_monotonic = None
        return path


def scan_temperature_logs(directory: Path) -> list[TemperatureLogEntry]:
    """Scan only program-owned temperature session files, newest first."""
    root = Path(directory)
    if not root.is_dir():
        return []
    entries: list[TemperatureLogEntry] = []
    for path in root.glob("temperature-angle-*.txt"):
        if not path.is_file():
            continue
        try:
            size = path.stat().st_size
            metadata = _read_log_metadata(path, size)
        except OSError:
            continue
        if metadata.get("format") != TEMPERATURE_LOG_FORMAT:
            continue
        raw_snapshots = metadata.get("snapshots", "")
        snapshots = int(raw_snapshots) if raw_snapshots.isdigit() else None
        entries.append(
            TemperatureLogEntry(
                path=path,
                started_at=metadata.get("started_at", ""),
                ended_at=metadata.get("ended_at", ""),
                control_host=metadata.get("control_host", ""),
                snapshots=snapshots,
                size_bytes=size,
            )
        )
    entries.sort(
        key=lambda entry: (entry.started_at, entry.path.name),
        reverse=True,
    )
    return entries


def read_temperature_log_preview(path: Path, *, max_bytes: int = 2_000_000) -> str:
    """Read a bounded preview while retaining both header and newest records."""
    if max_bytes < 4096:
        raise ValueError("max_bytes must be at least 4096")
    target = Path(path)
    size = target.stat().st_size
    if size <= max_bytes:
        return target.read_text(encoding="utf-8", errors="replace")

    head_bytes = min(16_384, max_bytes // 4)
    tail_bytes = max_bytes - head_bytes
    with target.open("rb") as stream:
        head = stream.read(head_bytes)
        stream.seek(max(0, size - tail_bytes))
        tail = stream.read(tail_bytes)
    # The tail can begin in the middle of a UTF-8 codepoint or text row.
    tail_text = tail.decode("utf-8", errors="replace")
    first_newline = tail_text.find("\n")
    if first_newline >= 0:
        tail_text = tail_text[first_newline + 1 :]
    omitted = max(0, size - len(head) - len(tail))
    return (
        head.decode("utf-8", errors="replace")
        + f"\n\n--- 中间 {omitted} 字节已省略，下面显示最新记录 ---\n\n"
        + tail_text
    )


def read_temperature_log_series(path: Path) -> TemperatureLogSeries:
    """Read the 16 motor and 16 driver histories from one session text file."""
    target = Path(path)
    size = target.stat().st_size
    metadata = _read_log_metadata(target, size)
    if metadata.get("format") != TEMPERATURE_LOG_FORMAT:
        raise ValueError("不是本程序生成的温度和角度会话日志")

    mutable: dict[TemperatureSeriesKey, list[TemperatureSeriesPoint]] = {
        (leg, joint, sensor): []
        for leg in range(1, 5)
        for joint in range(1, 5)
        for sensor in ("motor", "driver")
    }
    malformed_rows = 0
    with target.open("r", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            if not line or not line[0].isdigit():
                continue
            fields = line.rstrip("\r\n").split("\t")
            if len(fields) != 9:
                malformed_rows += 1
                continue
            try:
                captured_at = datetime.fromisoformat(fields[0])
                leg = int(fields[2])
                joint = int(fields[3])
                motor = float(fields[6])
                driver = float(fields[7])
                status_word = int(fields[8])
            except (ValueError, OverflowError):
                malformed_rows += 1
                continue
            if (
                captured_at.tzinfo is None
                or not 1 <= leg <= 4
                or not 1 <= joint <= 4
                or not all(math.isfinite(value) for value in (motor, driver))
                or not -40.0 <= motor <= 200.0
                or not -40.0 <= driver <= 200.0
                or not 0 <= status_word <= 0xFFFF
            ):
                malformed_rows += 1
                continue
            mutable[(leg, joint, "motor")].append(
                TemperatureSeriesPoint(captured_at, motor, status_word)
            )
            mutable[(leg, joint, "driver")].append(
                TemperatureSeriesPoint(captured_at, driver, status_word)
            )

    series = {
        key: tuple(sorted(points, key=lambda point: point.captured_at))
        for key, points in mutable.items()
    }
    raw_interval = metadata.get("log_interval_seconds", "")
    try:
        log_interval_seconds = float(raw_interval)
    except (TypeError, ValueError, OverflowError):
        log_interval_seconds = LEGACY_TEMPERATURE_LOG_INTERVAL_SECONDS
    if not math.isfinite(log_interval_seconds) or log_interval_seconds <= 0:
        log_interval_seconds = LEGACY_TEMPERATURE_LOG_INTERVAL_SECONDS
    return TemperatureLogSeries(
        path=target,
        control_host=metadata.get("control_host", ""),
        series=series,
        malformed_rows=malformed_rows,
        log_interval_seconds=log_interval_seconds,
    )


def _read_log_metadata(path: Path, size: int) -> dict[str, str]:
    with path.open("rb") as stream:
        head = stream.read(16_384)
        tail = b""
        if size > len(head):
            stream.seek(max(0, size - 4096))
            tail = stream.read(4096)
    text = (head + b"\n" + tail).decode("utf-8", errors="replace")
    metadata: dict[str, str] = {}
    for line in text.splitlines():
        if not line.startswith("# ") or "=" not in line:
            continue
        key, value = line[2:].split("=", 1)
        metadata[key.strip()] = value.strip()
    return metadata


def _format_local_time(value: datetime) -> str:
    local = value.astimezone()
    return local.isoformat(timespec="milliseconds")
