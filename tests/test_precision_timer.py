from __future__ import annotations

import threading
import unittest

from controller.precision_timer import AbsoluteDeadlineTimer, PrecisionTimerError
from controller.timed_run_power import (
    ES_CONTINUOUS,
    ES_SYSTEM_REQUIRED,
    TimedRunAwakeGuard,
    TimedRunPowerError,
)


class FakeNanosecondClock:
    def __init__(self, initial_ns: int = 0) -> None:
        self.now_ns = initial_ns

    def __call__(self) -> int:
        return self.now_ns

    def advance_ns(self, amount: int) -> None:
        self.now_ns += amount


class AbsoluteDeadlineTimerTests(unittest.TestCase):
    def test_absolute_deadline_has_no_refresh_accumulation_and_sub_millisecond_ratio(
        self,
    ) -> None:
        clock = FakeNanosecondClock(9_000_000_000)
        callbacks = []
        timer = AbsoluteDeadlineTimer(clock_ns=clock, start_worker=False)
        started = timer.start(3_600.0, on_expire=callbacks.append)
        immutable_deadline = started.deadline_ns

        # Deliberately irregular display refreshes.  None changes the deadline.
        increments = [17_000_000, 983_000_000, 11_000_000_000, 37_000_000]
        for index in range(1_000):
            increment = increments[index % len(increments)]
            if clock.now_ns + increment >= immutable_deadline:
                break
            clock.advance_ns(increment)
            self.assertFalse(timer.poll())
            self.assertEqual(timer.snapshot().deadline_ns, immutable_deadline)

        assert immutable_deadline is not None
        clock.now_ns = immutable_deadline - 1
        self.assertFalse(timer.poll())
        self.assertEqual(timer.remaining_ns(), 1)
        clock.advance_ns(1)
        self.assertTrue(timer.poll())

        final = timer.snapshot()
        relative_error = abs(final.elapsed_seconds - 3_600.0) / 3_600.0
        self.assertLess(relative_error, 0.001)
        self.assertEqual(relative_error, 0.0)
        self.assertTrue(final.expired)
        self.assertEqual(final.stopped_ns, immutable_deadline)
        self.assertEqual(final.callback_latency_ns, 0)
        self.assertEqual(len(callbacks), 1)
        self.assertFalse(timer.poll())
        self.assertEqual(len(callbacks), 1)

    def test_cancel_is_idempotent_and_never_invokes_expiration(self) -> None:
        clock = FakeNanosecondClock(100)
        callbacks = []
        timer = AbsoluteDeadlineTimer(clock_ns=clock, start_worker=False)
        timer.start(10, on_expire=callbacks.append)
        clock.advance_ns(2_500_000_000)

        self.assertTrue(timer.cancel())
        self.assertFalse(timer.cancel())
        self.assertTrue(timer.snapshot().cancelled)
        clock.advance_ns(20_000_000_000)
        self.assertFalse(timer.poll())
        self.assertEqual(callbacks, [])

    def test_worker_expires_without_gui_polling(self) -> None:
        callback_event = threading.Event()
        timer = AbsoluteDeadlineTimer()
        timer.start(0.02, on_expire=lambda _snapshot: callback_event.set())

        self.assertTrue(callback_event.wait(1.0))
        self.assertTrue(timer.expired_event.is_set())
        self.assertTrue(timer.snapshot().expired)

    def test_rejects_invalid_duration_and_duplicate_running_start(self) -> None:
        timer = AbsoluteDeadlineTimer(start_worker=False)
        for value in (0, -1, float("nan"), float("inf"), True):
            with self.subTest(value=value), self.assertRaises(PrecisionTimerError):
                timer.start(value)  # type: ignore[arg-type]
        timer.start(1)
        with self.assertRaisesRegex(PrecisionTimerError, "already running"):
            timer.start(1)


class TimedRunAwakeGuardTests(unittest.TestCase):
    def test_non_windows_is_safe_idempotent_noop(self) -> None:
        calls: list[int] = []
        guard = TimedRunAwakeGuard(
            platform_name="posix", setter=lambda flags: calls.append(flags) or 1
        )
        self.assertEqual(guard.acquire(), "not_required")
        self.assertEqual(guard.acquire(), "not_required")
        self.assertEqual(guard.release(), "not_required")
        self.assertEqual(calls, [])

    def test_windows_requests_system_only_and_is_idempotent(self) -> None:
        calls: list[int] = []
        guard = TimedRunAwakeGuard(
            platform_name="nt", setter=lambda flags: calls.append(flags) or 1
        )
        self.assertEqual(guard.acquire(), "windows_system_required")
        self.assertEqual(guard.acquire(), "already_active")
        self.assertTrue(guard.active)
        self.assertEqual(guard.release(), "released")
        self.assertEqual(guard.release(), "not_active")
        self.assertFalse(guard.active)
        self.assertEqual(
            calls,
            [ES_CONTINUOUS | ES_SYSTEM_REQUIRED, ES_CONTINUOUS],
        )

    def test_windows_refusal_does_not_mark_active(self) -> None:
        guard = TimedRunAwakeGuard(platform_name="nt", setter=lambda _flags: 0)
        with self.assertRaisesRegex(TimedRunPowerError, "refused"):
            guard.acquire()
        self.assertFalse(guard.active)

    def test_release_must_run_on_acquiring_thread(self) -> None:
        guard = TimedRunAwakeGuard(platform_name="nt", setter=lambda _flags: 1)
        guard.acquire()
        errors: list[Exception] = []

        def release_elsewhere() -> None:
            try:
                guard.release()
            except TimedRunPowerError as exc:  # exercised assertion below
                errors.append(exc)

        thread = threading.Thread(target=release_elsewhere)
        thread.start()
        thread.join(timeout=1.0)
        self.assertEqual(len(errors), 1)
        self.assertIsInstance(errors[0], TimedRunPowerError)
        guard.release()


if __name__ == "__main__":
    unittest.main()
