"""Bounded PC-local crash and lifecycle diagnostics for the desktop app."""
from __future__ import annotations

import atexit
import faulthandler
import json
import math
import os
import re
import sys
import threading
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping


class RuntimeDebugError(ValueError):
    pass


class RuntimeDebugRecorder:
    """Thread-safe JSONL recorder with one bounded previous-file rotation."""

    _SECRET_KEY = re.compile(
        r"(password|passphrase|token|secret|private[_-]?key)", re.I
    )
    _SECRET_TEXT = re.compile(
        r"(?i)\b(password|passphrase|token|secret|private[_-]?key)"
        r"(\s*(?:=|:)\s*|\s+)([^\s,;]+)"
    )

    def __init__(self, directory: Path, *, maximum_bytes: int = 4 * 1024 * 1024) -> None:
        if isinstance(maximum_bytes, bool) or not isinstance(maximum_bytes, int):
            raise RuntimeDebugError("maximum_bytes must be an integer")
        size = maximum_bytes
        if not 1024 <= size <= 64 * 1024 * 1024:
            raise RuntimeDebugError("maximum_bytes must be between 1024 and 67108864")
        self.directory = Path(directory)
        self.path = self.directory / "runtime_debug.jsonl"
        self.previous_path = self.directory / "runtime_debug.previous.jsonl"
        self.maximum_bytes = size
        self._sequence = max(
            self._tail_sequence(self.path),
            self._tail_sequence(self.previous_path),
        )
        self._lock = threading.RLock()

    @staticmethod
    def _tail_sequence(path: Path) -> int:
        try:
            size = path.stat().st_size
            with path.open("rb") as handle:
                handle.seek(max(0, size - 65536))
                data = handle.read()
        except (FileNotFoundError, OSError):
            return 0
        for raw in reversed(data.splitlines()):
            try:
                row = json.loads(raw.decode("utf-8"))
                sequence = row.get("sequence", 0)
                if isinstance(sequence, int) and not isinstance(sequence, bool):
                    return max(0, sequence)
            except (UnicodeDecodeError, json.JSONDecodeError, AttributeError):
                continue
        return 0

    @classmethod
    def _redact(cls, value: Any, *, key: str = "") -> Any:
        if cls._SECRET_KEY.search(key):
            return "[REDACTED]"
        if isinstance(value, Mapping):
            return {
                str(item_key): cls._redact(item, key=str(item_key))
                for item_key, item in value.items()
            }
        if isinstance(value, (list, tuple)):
            return [cls._redact(item) for item in value]
        if isinstance(value, str):
            return cls._SECRET_TEXT.sub(r"\1\2[REDACTED]", value)
        if isinstance(value, float) and not math.isfinite(value):
            return str(value)
        if value is None or isinstance(value, (str, int, float, bool)):
            return value
        return str(value)

    def _rotate_if_needed(self, incoming_bytes: int) -> None:
        try:
            current_size = self.path.stat().st_size
        except FileNotFoundError:
            return
        if current_size + incoming_bytes <= self.maximum_bytes:
            return
        self.previous_path.unlink(missing_ok=True)
        self.path.replace(self.previous_path)

    def _bounded_line(self, payload: dict[str, Any]) -> str:
        """Serialize one record without letting a single event defeat rotation."""
        line = json.dumps(
            payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")
        ) + "\n"
        original_size = len(line.encode("utf-8"))
        if original_size <= self.maximum_bytes:
            return line

        redacted_json = json.dumps(
            payload.get("data", {}),
            ensure_ascii=False,
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
        preview_bytes = min(len(redacted_json), self.maximum_bytes // 3)
        while True:
            bounded = dict(payload)
            bounded["data"] = {
                "record_truncated": True,
                "original_record_utf8_bytes": original_size,
                "redacted_preview": redacted_json[:preview_bytes].decode(
                    "utf-8", errors="ignore"
                ),
            }
            line = json.dumps(
                bounded,
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
            ) + "\n"
            if len(line.encode("utf-8")) <= self.maximum_bytes:
                return line
            if preview_bytes == 0:
                raise RuntimeDebugError("record metadata exceeds maximum_bytes")
            preview_bytes //= 2

    def record(self, event: str, **data: Any) -> Path:
        if not re.fullmatch(r"[a-z0-9_.-]{1,100}", str(event)):
            raise RuntimeDebugError("event name contains unsupported characters")
        with self._lock:
            self.directory.mkdir(parents=True, exist_ok=True)
            self._sequence += 1
            payload = {
                "timestamp": datetime.now(timezone.utc).isoformat(),
                "monotonic_seconds": round(time.monotonic(), 6),
                "pid": os.getpid(),
                "thread": threading.current_thread().name,
                "sequence": self._sequence,
                "event": event,
                "data": self._redact(data),
            }
            line = self._bounded_line(payload)
            encoded_size = len(line.encode("utf-8"))
            self._rotate_if_needed(encoded_size)
            with self.path.open("a", encoding="utf-8", newline="\n") as handle:
                handle.write(line)
        return self.path


_RECORDER: RuntimeDebugRecorder | None = None
_FATAL_HANDLE: Any = None
_INSTALL_LOCK = threading.RLock()
FATAL_DEBUG_MAXIMUM_BYTES = 2 * 1024 * 1024


def _rotate_fatal_debug_if_oversized(
    path: Path,
    previous_path: Path,
    *,
    maximum_bytes: int = FATAL_DEBUG_MAXIMUM_BYTES,
) -> bool:
    """Retain at most one bounded previous native crash-stack file."""
    try:
        size = path.stat().st_size
    except FileNotFoundError:
        return False
    if size <= maximum_bytes:
        return False
    previous_path.unlink(missing_ok=True)
    path.replace(previous_path)
    return True


def log_runtime_event(event: str, **data: Any) -> None:
    recorder = _RECORDER
    if recorder is None:
        return
    try:
        recorder.record(event, **data)
    except Exception:
        # Diagnostic failure must never replace the original application error.
        return


def _close_fatal_handle() -> None:
    global _FATAL_HANDLE
    handle = _FATAL_HANDLE
    _FATAL_HANDLE = None
    if handle is not None:
        try:
            handle.flush()
            handle.close()
        except Exception:
            pass


def install_runtime_debug(data_dir: Path) -> RuntimeDebugRecorder:
    """Install process/thread exception capture below the PC app-data folder."""
    global _RECORDER, _FATAL_HANDLE
    with _INSTALL_LOCK:
        if _RECORDER is not None:
            return _RECORDER
        recorder = RuntimeDebugRecorder(Path(data_dir) / "debug" / "runtime")
        recorder.directory.mkdir(parents=True, exist_ok=True)
        _RECORDER = recorder
        try:
            fatal_path = recorder.directory / "fatal_debug.log"
            fatal_previous_path = (
                recorder.directory / "fatal_debug.previous.log"
            )
            rotated = _rotate_fatal_debug_if_oversized(
                fatal_path,
                fatal_previous_path,
            )
            _FATAL_HANDLE = fatal_path.open(
                "a", encoding="utf-8"
            )
            faulthandler.enable(file=_FATAL_HANDLE, all_threads=True)
            if rotated:
                recorder.record(
                    "fatal_handler.log_rotated",
                    maximum_bytes=FATAL_DEBUG_MAXIMUM_BYTES,
                )
        except Exception as exc:
            _FATAL_HANDLE = None
            recorder.record(
                "fatal_handler.install_failed", error_type=exc.__class__.__name__
            )

        previous_hook = sys.excepthook

        def process_hook(exc_type: type[BaseException], exc: BaseException, tb: Any) -> None:
            log_runtime_event(
                "exception.unhandled",
                exception_type=getattr(exc_type, "__name__", str(exc_type)),
                message=str(exc),
                traceback="".join(traceback.format_exception(exc_type, exc, tb)),
            )
            previous_hook(exc_type, exc, tb)

        sys.excepthook = process_hook
        previous_thread_hook = getattr(threading, "excepthook", None)
        if previous_thread_hook is not None:
            def thread_hook(args: Any) -> None:
                log_runtime_event(
                    "exception.thread_unhandled",
                    exception_type=getattr(args.exc_type, "__name__", str(args.exc_type)),
                    message=str(args.exc_value),
                    traceback="".join(
                        traceback.format_exception(
                            args.exc_type, args.exc_value, args.exc_traceback
                        )
                    ),
                    thread_name=getattr(args.thread, "name", ""),
                )
                previous_thread_hook(args)

            threading.excepthook = thread_hook
        atexit.register(_close_fatal_handle)
        recorder.record(
            "runtime_debug.installed",
            executable=sys.executable,
            frozen=bool(getattr(sys, "frozen", False)),
            python=sys.version,
        )
        return recorder
