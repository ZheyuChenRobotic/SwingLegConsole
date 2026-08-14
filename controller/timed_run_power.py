from __future__ import annotations

"""Idempotent PC sleep guard dedicated to high-precision timed runs."""

import ctypes
import os
import threading
from collections.abc import Callable
from typing import Self

ES_SYSTEM_REQUIRED = 0x00000001
ES_CONTINUOUS = 0x80000000


class TimedRunPowerError(RuntimeError):
    pass


def _windows_setter() -> Callable[[int], int]:
    try:
        kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        function = kernel32.SetThreadExecutionState
        function.argtypes = [ctypes.c_uint]
        function.restype = ctypes.c_uint
    except (AttributeError, OSError) as exc:
        raise TimedRunPowerError(
            "Windows SetThreadExecutionState is unavailable"
        ) from exc

    def set_state(flags: int) -> int:
        return int(function(ctypes.c_uint(flags)))

    return set_state


class TimedRunAwakeGuard:
    """Keep the PC awake while allowing the display to turn off.

    Repeated ``acquire`` and ``release`` calls are harmless.  No
    ``ES_DISPLAY_REQUIRED`` flag is ever requested.  Non-Windows systems are
    transparent no-ops so the controller API is portable in tests.
    """

    def __init__(
        self,
        *,
        platform_name: str | None = None,
        setter: Callable[[int], int] | None = None,
    ) -> None:
        self.platform_name = os.name if platform_name is None else platform_name
        self._setter = setter
        self._active = False
        self._owner_thread_id: int | None = None
        self._lock = threading.RLock()

    @property
    def active(self) -> bool:
        with self._lock:
            return self._active

    @property
    def owner_thread_id(self) -> int | None:
        with self._lock:
            return self._owner_thread_id

    def acquire(self) -> str:
        with self._lock:
            if self.platform_name != "nt":
                return "not_required"
            if self._active:
                return "already_active"
            setter = self._setter or _windows_setter()
            self._setter = setter
            if setter(ES_CONTINUOUS | ES_SYSTEM_REQUIRED) == 0:
                raise TimedRunPowerError("Windows refused the timed-run awake request")
            self._active = True
            self._owner_thread_id = threading.get_ident()
            return "windows_system_required"

    def release(self) -> str:
        with self._lock:
            if self.platform_name != "nt":
                return "not_required"
            if not self._active:
                return "not_active"
            if self._owner_thread_id != threading.get_ident():
                raise TimedRunPowerError(
                    "timed-run awake guard must be released by its acquiring thread"
                )
            setter = self._setter
            if setter is None or setter(ES_CONTINUOUS) == 0:
                raise TimedRunPowerError(
                    "Windows failed to release the timed-run awake request"
                )
            self._active = False
            self._owner_thread_id = None
            return "released"

    def __enter__(self) -> Self:
        self.acquire()
        return self

    def __exit__(self, _type: object, _value: object, _traceback: object) -> None:
        self.release()
