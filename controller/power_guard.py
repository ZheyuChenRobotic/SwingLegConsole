"""PC-local power-state guard for multi-hour supervised fatigue runs."""
from __future__ import annotations

import ctypes
import os
from collections.abc import Callable


ES_SYSTEM_REQUIRED = 0x00000001
ES_CONTINUOUS = 0x80000000


class PcPowerGuardError(RuntimeError):
    """Raised before motion when Windows cannot keep the supervisor awake."""


def _windows_execution_state_setter() -> Callable[[int], int]:
    try:
        kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        function = kernel32.SetThreadExecutionState
        function.argtypes = [ctypes.c_uint]
        function.restype = ctypes.c_uint
    except (AttributeError, OSError) as exc:
        raise PcPowerGuardError(
            "Windows SetThreadExecutionState is unavailable"
        ) from exc

    def set_state(flags: int) -> int:
        return int(function(ctypes.c_uint(flags)))

    return set_state


class PcAwakeGuard:
    """Hold Windows idle sleep only for the current fatigue supervisor thread.

    ``SetThreadExecutionState`` is intentionally thread-scoped.  Acquisition
    and release therefore happen in the same reference-runtime worker.  Linux
    CI and other non-Windows hosts use a transparent no-op; no global power
    policy or registry setting is modified.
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

    @property
    def active(self) -> bool:
        return self._active

    @property
    def mode(self) -> str:
        return "windows_system_required" if self.platform_name == "nt" else "not_required"

    def acquire(self) -> str:
        if self._active:
            raise PcPowerGuardError("PC awake guard is already active")
        if self.platform_name != "nt":
            return self.mode
        setter = self._setter or _windows_execution_state_setter()
        self._setter = setter
        if setter(ES_CONTINUOUS | ES_SYSTEM_REQUIRED) == 0:
            raise PcPowerGuardError(
                "Windows refused the fatigue supervisor awake request"
            )
        self._active = True
        return self.mode

    def release(self) -> str:
        if not self._active:
            return "not_active"
        setter = self._setter
        if setter is None or setter(ES_CONTINUOUS) == 0:
            raise PcPowerGuardError(
                "Windows failed to release the fatigue supervisor awake request"
            )
        self._active = False
        return "released"
