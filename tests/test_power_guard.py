from __future__ import annotations

import unittest

from controller.power_guard import (
    ES_CONTINUOUS,
    ES_SYSTEM_REQUIRED,
    PcAwakeGuard,
    PcPowerGuardError,
)


class PcAwakeGuardTests(unittest.TestCase):
    def test_non_windows_host_is_a_noop(self) -> None:
        calls: list[int] = []
        guard = PcAwakeGuard(
            platform_name="posix",
            setter=lambda flags: calls.append(flags) or 1,
        )

        self.assertEqual(guard.acquire(), "not_required")
        self.assertFalse(guard.active)
        self.assertEqual(guard.release(), "not_active")
        self.assertEqual(calls, [])

    def test_windows_request_is_thread_scoped_and_released(self) -> None:
        calls: list[int] = []
        guard = PcAwakeGuard(
            platform_name="nt",
            setter=lambda flags: calls.append(flags) or 1,
        )

        self.assertEqual(guard.acquire(), "windows_system_required")
        self.assertTrue(guard.active)
        self.assertEqual(guard.release(), "released")
        self.assertFalse(guard.active)
        self.assertEqual(
            calls,
            [ES_CONTINUOUS | ES_SYSTEM_REQUIRED, ES_CONTINUOUS],
        )

    def test_windows_refusal_blocks_before_becoming_active(self) -> None:
        guard = PcAwakeGuard(platform_name="nt", setter=lambda _flags: 0)

        with self.assertRaisesRegex(PcPowerGuardError, "refused"):
            guard.acquire()

        self.assertFalse(guard.active)

    def test_double_acquire_is_rejected(self) -> None:
        guard = PcAwakeGuard(platform_name="nt", setter=lambda _flags: 1)
        guard.acquire()

        with self.assertRaisesRegex(PcPowerGuardError, "already active"):
            guard.acquire()

        guard.release()


if __name__ == "__main__":
    unittest.main()
