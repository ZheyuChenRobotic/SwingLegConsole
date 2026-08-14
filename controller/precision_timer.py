from __future__ import annotations

"""Thread-safe absolute-deadline timer for long supervised runs.

The deadline is calculated once from ``time.monotonic_ns()``.  Display timers
may read :meth:`snapshot` as often or as irregularly as they like; they never
advance the authoritative clock and therefore cannot accumulate drift.
"""

import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

NanosecondClock = Callable[[], int]


class PrecisionTimerError(ValueError):
    """Raised for an invalid duration or timer state transition."""


@dataclass(frozen=True)
class DeadlineSnapshot:
    running: bool
    expired: bool
    cancelled: bool
    planned_ns: int
    started_ns: int | None
    deadline_ns: int | None
    stopped_ns: int | None
    expiration_observed_ns: int | None
    elapsed_ns: int
    remaining_ns: int
    callback_error: str

    @property
    def planned_seconds(self) -> float:
        return self.planned_ns / 1_000_000_000

    @property
    def elapsed_seconds(self) -> float:
        return self.elapsed_ns / 1_000_000_000

    @property
    def remaining_seconds(self) -> float:
        return self.remaining_ns / 1_000_000_000

    @property
    def callback_latency_ns(self) -> int | None:
        if self.expiration_observed_ns is None or self.deadline_ns is None:
            return None
        return max(0, self.expiration_observed_ns - self.deadline_ns)


class AbsoluteDeadlineTimer:
    """Expire from one immutable monotonic-nanosecond deadline.

    The worker condition waits until the absolute deadline.  ``poll`` exists
    for deterministic injected-clock tests and non-threaded integrations; it
    uses the exact same expiration path as the worker.  The expiration event
    and callback are independent of any GUI ``QTimer``.
    """

    def __init__(
        self,
        *,
        clock_ns: NanosecondClock = time.monotonic_ns,
        start_worker: bool = True,
        precision_guard_ns: int = 5_000_000,
    ) -> None:
        self._clock_ns = clock_ns
        self._start_worker = bool(start_worker)
        if (
            isinstance(precision_guard_ns, bool)
            or not isinstance(precision_guard_ns, int)
            or precision_guard_ns < 0
        ):
            raise PrecisionTimerError(
                "precision_guard_ns must be a non-negative integer"
            )
        self._precision_guard_ns = precision_guard_ns
        self._condition = threading.Condition(threading.RLock())
        self._generation = 0
        self._running = False
        self._expired = False
        self._cancelled = False
        self._planned_ns = 0
        self._started_ns: int | None = None
        self._deadline_ns: int | None = None
        self._stopped_ns: int | None = None
        self._expiration_observed_ns: int | None = None
        self._callback: Callable[[DeadlineSnapshot], None] | None = None
        self._callback_error = ""
        self._worker: threading.Thread | None = None
        self.expired_event = threading.Event()
        self.done_event = threading.Event()

    @staticmethod
    def _seconds_to_ns(seconds: float) -> int:
        if isinstance(seconds, bool):
            raise PrecisionTimerError("planned_seconds must be a positive number")
        try:
            numeric = float(seconds)
        except (TypeError, ValueError, OverflowError) as exc:
            raise PrecisionTimerError(
                "planned_seconds must be a positive number"
            ) from exc
        if not math.isfinite(numeric) or numeric <= 0.0:
            raise PrecisionTimerError("planned_seconds must be a positive number")
        nanoseconds = round(numeric * 1_000_000_000)
        if nanoseconds <= 0:
            raise PrecisionTimerError("planned_seconds is below nanosecond resolution")
        return nanoseconds

    @staticmethod
    def _valid_clock_value(value: int) -> int:
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise PrecisionTimerError(
                "clock_ns must return a non-negative integer nanosecond value"
            )
        return value

    def start(
        self,
        planned_seconds: float,
        *,
        on_expire: Callable[[DeadlineSnapshot], None] | None = None,
    ) -> DeadlineSnapshot:
        planned_ns = self._seconds_to_ns(planned_seconds)
        started_ns = self._valid_clock_value(self._clock_ns())
        with self._condition:
            if self._running:
                raise PrecisionTimerError("absolute deadline timer is already running")
            self._generation += 1
            generation = self._generation
            self._running = True
            self._expired = False
            self._cancelled = False
            self._planned_ns = planned_ns
            self._started_ns = started_ns
            self._deadline_ns = started_ns + planned_ns
            self._stopped_ns = None
            self._expiration_observed_ns = None
            self._callback = on_expire
            self._callback_error = ""
            self.expired_event.clear()
            self.done_event.clear()
            snapshot = self._snapshot_locked(started_ns)
            if self._start_worker:
                worker = threading.Thread(
                    target=self._worker_main,
                    args=(generation,),
                    name=f"absolute-deadline-{generation}",
                    daemon=True,
                )
                self._worker = worker
                worker.start()
            else:
                self._worker = None
            return snapshot

    def _snapshot_locked(self, now_ns: int) -> DeadlineSnapshot:
        started_ns = self._started_ns
        deadline_ns = self._deadline_ns
        effective_now = self._stopped_ns if self._stopped_ns is not None else now_ns
        elapsed_ns = max(0, effective_now - started_ns) if started_ns is not None else 0
        if self._running and deadline_ns is not None:
            remaining_ns = max(0, deadline_ns - now_ns)
        else:
            remaining_ns = 0
        return DeadlineSnapshot(
            running=self._running,
            expired=self._expired,
            cancelled=self._cancelled,
            planned_ns=self._planned_ns,
            started_ns=started_ns,
            deadline_ns=deadline_ns,
            stopped_ns=self._stopped_ns,
            expiration_observed_ns=self._expiration_observed_ns,
            elapsed_ns=elapsed_ns,
            remaining_ns=remaining_ns,
            callback_error=self._callback_error,
        )

    def snapshot(self) -> DeadlineSnapshot:
        now_ns = self._valid_clock_value(self._clock_ns())
        with self._condition:
            return self._snapshot_locked(now_ns)

    def remaining_ns(self) -> int:
        return self.snapshot().remaining_ns

    def remaining_seconds(self) -> float:
        return self.snapshot().remaining_seconds

    def _expire_locked(
        self, now_ns: int
    ) -> tuple[Callable[[DeadlineSnapshot], None] | None, DeadlineSnapshot] | None:
        if not self._running or self._deadline_ns is None:
            return None
        if now_ns < self._deadline_ns:
            return None
        # Record the deadline itself rather than a late thread wake-up.  This
        # preserves the exact planned elapsed duration for reports while the
        # caller may separately record when its stop acknowledgement arrives.
        self._stopped_ns = self._deadline_ns
        self._expiration_observed_ns = now_ns
        self._running = False
        self._expired = True
        self._cancelled = False
        self.expired_event.set()
        self.done_event.set()
        self._condition.notify_all()
        snapshot = self._snapshot_locked(now_ns)
        return self._callback, snapshot

    def _invoke_callback(
        self,
        callback_and_snapshot: (
            tuple[Callable[[DeadlineSnapshot], None] | None, DeadlineSnapshot] | None
        ),
    ) -> bool:
        if callback_and_snapshot is None:
            return False
        callback, snapshot = callback_and_snapshot
        if callback is not None:
            try:
                callback(snapshot)
            except Exception as exc:  # noqa: BLE001 - caller callback is arbitrary
                with self._condition:
                    self._callback_error = f"{exc.__class__.__name__}: {exc}"
        return True

    def poll(self) -> bool:
        """Synchronously evaluate expiration using the injected clock."""
        now_ns = self._valid_clock_value(self._clock_ns())
        with self._condition:
            callback_and_snapshot = self._expire_locked(now_ns)
        return self._invoke_callback(callback_and_snapshot)

    def _worker_main(self, generation: int) -> None:
        callback_and_snapshot = None
        while True:
            with self._condition:
                if generation != self._generation or not self._running:
                    return
                now_ns = self._valid_clock_value(self._clock_ns())
                callback_and_snapshot = self._expire_locked(now_ns)
                if callback_and_snapshot is not None:
                    break
                assert self._deadline_ns is not None
                remaining_ns = self._deadline_ns - now_ns
                if remaining_ns > self._precision_guard_ns:
                    # Sleep most of the interval, then spend only the final few
                    # milliseconds checking monotonic_ns directly.  The small
                    # guard reduces normal OS wake-up jitter without deriving
                    # elapsed time from repeated sleeps or display refreshes.
                    wait_ns = remaining_ns - self._precision_guard_ns
                    self._condition.wait(timeout=wait_ns / 1_000_000_000)
                else:
                    # timeout=0 releases/reacquires the lock, so cancel remains
                    # possible while the short high-precision guard is active.
                    self._condition.wait(timeout=0)
        self._invoke_callback(callback_and_snapshot)

    def cancel(self) -> bool:
        """Cancel without invoking the expiration callback; safe to repeat."""
        now_ns = self._valid_clock_value(self._clock_ns())
        with self._condition:
            if not self._running:
                return False
            self._running = False
            self._expired = False
            self._cancelled = True
            self._stopped_ns = now_ns
            self._expiration_observed_ns = None
            self._generation += 1
            self.done_event.set()
            self._condition.notify_all()
            return True

    def wake(self) -> None:
        """Wake the worker after an injected clock is advanced in a test."""
        with self._condition:
            self._condition.notify_all()

    def wait(self, timeout: float | None = None) -> bool:
        return self.done_event.wait(timeout)
