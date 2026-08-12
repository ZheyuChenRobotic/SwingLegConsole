from __future__ import annotations

from dataclasses import replace
import threading
import unittest

from controller.inspection_sequence import (
    InspectionSequenceSupervisor,
    phase_axis_mask,
)
from controller.quick_check import COMPLETE_CHECK_PHASES, QUICK_CHECK_PHASES, QuickCheckPhase


class _Clock:
    def __init__(self) -> None:
        self.value = 0.0

    def monotonic(self) -> float:
        return self.value

    def monotonic_ns(self) -> int:
        return int(self.value * 1_000_000_000)

    def advance(self, seconds: float) -> None:
        self.value += max(0.0, float(seconds))


class _FakeStageRuntime:
    def __init__(
        self,
        clock: _Clock,
        *,
        start_failure: int | None = None,
        early_exit: int | None = None,
        stalled: int | None = None,
        stop_failure: int | None = None,
        disconnect: int | None = None,
    ) -> None:
        self.clock = clock
        self.start_failure = start_failure
        self.early_exit = early_exit
        self.stalled = stalled
        self.stop_failure = stop_failure
        self.disconnect = disconnect
        self.current = 0
        self.started_at = 0.0
        self.running = False
        self.connected = True
        self.prepare_count = 0
        self.starts: list[tuple[int, tuple[str, ...], int]] = []
        self.stops: list[int] = []
        self.maximum_concurrent = 0

    def prepare(self) -> None:
        self.prepare_count += 1

    def start_stage(
        self,
        phase: QuickCheckPhase,
        axes: tuple[str, ...],
        mask: int,
        cancel_event: threading.Event,
    ) -> None:
        if cancel_event.is_set():
            raise RuntimeError("cancelled before stage start")
        if self.running:
            raise AssertionError("control processes overlapped")
        self.current = phase.index
        self.starts.append((phase.index, axes, mask))
        if phase.index == self.start_failure:
            raise RuntimeError("mock startup failure")
        self.running = True
        self.started_at = self.clock.monotonic()
        self.maximum_concurrent = max(self.maximum_concurrent, int(self.running))

    def stop_stage(self) -> str:
        self.stops.append(self.current)
        if self.current == self.stop_failure:
            raise RuntimeError("mock stop acknowledgement missing")
        if not self.running:
            raise AssertionError("stop callback called without an owned process")
        self.running = False
        return "VENDOR_CTRL_C_ACKNOWLEDGED"

    def is_running(self) -> bool:
        if (
            self.running
            and self.current == self.early_exit
            and self.clock.monotonic() - self.started_at >= 0.04
        ):
            self.running = False
        return self.running

    def is_connected(self) -> bool:
        if (
            self.running
            and self.current == self.disconnect
            and self.clock.monotonic() - self.started_at >= 0.04
        ):
            self.connected = False
        return self.connected

    def heartbeat_age(self) -> float | None:
        if (
            self.current == self.stalled
            and self.clock.monotonic() - self.started_at >= 0.04
        ):
            return 99.0
        return 0.0


def _short(phases: tuple[QuickCheckPhase, ...]) -> tuple[QuickCheckPhase, ...]:
    return tuple(replace(phase, duration_seconds=0.10) for phase in phases)


def _supervisor(
    phases: tuple[QuickCheckPhase, ...],
    runtime: _FakeStageRuntime,
    *,
    cancel_event: threading.Event | None = None,
    wait=None,
) -> InspectionSequenceSupervisor:
    return InspectionSequenceSupervisor(
        phases,
        hard_fused_axes=(),
        prepare=runtime.prepare,
        start_stage=runtime.start_stage,
        stop_stage=runtime.stop_stage,
        is_running=runtime.is_running,
        is_connected=runtime.is_connected,
        command_heartbeat_age=runtime.heartbeat_age,
        cancel_event=cancel_event,
        monotonic=runtime.clock.monotonic,
        monotonic_ns=runtime.clock.monotonic_ns,
        wait=wait or (lambda seconds: (runtime.clock.advance(seconds), False)[1]),
        heartbeat_timeout_seconds=0.5,
        poll_interval_seconds=0.02,
    )


class InspectionSequenceTests(unittest.TestCase):
    def test_event_queue_remains_ordered_while_worker_and_ui_drain_concurrently(self) -> None:
        phases = _short(COMPLETE_CHECK_PHASES)
        for _iteration in range(100):
            clock = _Clock()
            runtime = _FakeStageRuntime(clock)
            supervisor = _supervisor(phases, runtime)
            result: list[object] = []
            worker = threading.Thread(target=lambda: result.append(supervisor.run()))
            observed = []
            worker.start()
            while worker.is_alive():
                observed.extend(supervisor.drain_events())
            worker.join(1.0)
            observed.extend(supervisor.drain_events())

            self.assertFalse(worker.is_alive())
            self.assertEqual(len(result), 1)
            self.assertEqual([event.sequence for event in observed], list(range(1, len(observed) + 1)))
            self.assertEqual(
                len([event for event in observed if event.kind == "stage_started"]),
                7,
            )
            self.assertEqual(
                len([event for event in observed if event.kind == "stage_finished"]),
                7,
            )

    def test_quick_runs_21_separate_non_overlapping_processes_in_exact_order(self) -> None:
        phases = _short(QUICK_CHECK_PHASES)
        clock = _Clock()
        runtime = _FakeStageRuntime(clock)
        supervisor = _supervisor(phases, runtime)

        result = supervisor.run()

        self.assertEqual(result.stop_reason, "inspection_complete")
        self.assertTrue(result.stop_confirmed)
        self.assertEqual(runtime.prepare_count, 1)
        self.assertEqual([item[0] for item in runtime.starts], list(range(1, 22)))
        self.assertEqual(runtime.stops, list(range(1, 22)))
        self.assertEqual(
            [item[2] for item in runtime.starts],
            [phase_axis_mask(phase.axes) for phase in QUICK_CHECK_PHASES],
        )
        self.assertEqual(runtime.maximum_concurrent, 1)
        self.assertGreaterEqual(clock.monotonic(), 2.1)

    def test_complete_runs_all_7_as_independent_processes(self) -> None:
        phases = _short(COMPLETE_CHECK_PHASES)
        clock = _Clock()
        runtime = _FakeStageRuntime(clock)

        result = _supervisor(phases, runtime).run()

        self.assertEqual(result.completed_phases, 7)
        self.assertEqual(len(runtime.starts), 7)
        self.assertEqual(runtime.stops, list(range(1, 8)))
        self.assertEqual(runtime.maximum_concurrent, 1)

    def test_ordinary_start_failure_is_recorded_and_next_stage_still_runs(self) -> None:
        phases = _short(QUICK_CHECK_PHASES[:4])
        clock = _Clock()
        runtime = _FakeStageRuntime(clock, start_failure=2)
        supervisor = _supervisor(phases, runtime)

        result = supervisor.run()
        events = supervisor.drain_events()

        self.assertEqual(result.stop_reason, "inspection_complete")
        self.assertEqual([item[0] for item in runtime.starts], [1, 2, 3, 4])
        self.assertEqual(runtime.stops, [1, 3, 4])
        failed = [item for item in events if item.kind == "stage_failed"]
        self.assertEqual(failed[0].phase_index, 2)
        self.assertFalse(failed[0].data["started"])

    def test_remote_early_exit_fails_stage_but_sequence_continues(self) -> None:
        phases = _short(QUICK_CHECK_PHASES[:4])
        clock = _Clock()
        runtime = _FakeStageRuntime(clock, early_exit=2)
        supervisor = _supervisor(phases, runtime)

        result = supervisor.run()
        events = supervisor.drain_events()

        self.assertEqual(result.stop_reason, "inspection_complete")
        self.assertEqual([item[0] for item in runtime.starts], [1, 2, 3, 4])
        self.assertTrue(
            any(
                item.kind == "stage_failed" and item.phase_index == 2
                for item in events
            )
        )

    def test_delayed_pc_heartbeat_never_stops_live_remote_stage_early(self) -> None:
        phases = _short(QUICK_CHECK_PHASES[:4])
        clock = _Clock()
        runtime = _FakeStageRuntime(clock, stalled=2)
        supervisor = _supervisor(phases, runtime)

        result = supervisor.run()
        events = supervisor.drain_events()

        self.assertEqual(result.stop_reason, "inspection_complete")
        self.assertEqual([item[0] for item in runtime.starts], [1, 2, 3, 4])
        self.assertEqual(runtime.stops, [1, 2, 3, 4])
        self.assertGreaterEqual(clock.monotonic(), 0.4)
        self.assertFalse(
            any(
                item.kind == "stage_failed" and item.phase_index == 2
                for item in events
            )
        )
        warning = next(
            item
            for item in events
            if item.kind == "stage_monitoring_warning" and item.phase_index == 2
        )
        self.assertEqual(
            warning.data["reason"], "command_stream_observation_delayed"
        )
        finished = next(
            item
            for item in events
            if item.kind == "stage_finished" and item.phase_index == 2
        )
        self.assertTrue(finished.data["command_monitoring_degraded"])

    def test_manual_cancel_stops_owned_process_and_never_starts_next(self) -> None:
        phases = _short(QUICK_CHECK_PHASES[:4])
        clock = _Clock()
        runtime = _FakeStageRuntime(clock)
        cancel = threading.Event()

        def wait(seconds: float) -> bool:
            clock.advance(seconds)
            if clock.monotonic() >= 0.04:
                cancel.set()
            return cancel.is_set()

        result = _supervisor(
            phases, runtime, cancel_event=cancel, wait=wait
        ).run()

        self.assertEqual(result.stop_reason, "manual_stop")
        self.assertTrue(result.stop_confirmed)
        self.assertEqual([item[0] for item in runtime.starts], [1])
        self.assertEqual(runtime.stops, [1])

    def test_unconfirmed_stop_aborts_and_prevents_process_overlap(self) -> None:
        phases = _short(QUICK_CHECK_PHASES[:4])
        clock = _Clock()
        runtime = _FakeStageRuntime(clock, stop_failure=2)

        result = _supervisor(phases, runtime).run()

        self.assertEqual(result.stop_reason, "stage_stop_unconfirmed")
        self.assertFalse(result.stop_confirmed)
        self.assertEqual([item[0] for item in runtime.starts], [1, 2])
        self.assertEqual(runtime.stops, [1, 2])

    def test_ssh_disconnect_aborts_without_claiming_stop_confirmation(self) -> None:
        phases = _short(QUICK_CHECK_PHASES[:4])
        clock = _Clock()
        runtime = _FakeStageRuntime(clock, disconnect=2)

        result = _supervisor(phases, runtime).run()

        self.assertEqual(result.stop_reason, "ssh_disconnect")
        self.assertFalse(result.stop_confirmed)
        self.assertEqual([item[0] for item in runtime.starts], [1, 2])

    def test_fully_hard_fused_stage_is_warning_skip_without_start(self) -> None:
        phase = replace(QUICK_CHECK_PHASES[0], duration_seconds=0.1)
        clock = _Clock()
        runtime = _FakeStageRuntime(clock)
        supervisor = InspectionSequenceSupervisor(
            (phase,),
            hard_fused_axes=phase.axes,
            prepare=runtime.prepare,
            start_stage=runtime.start_stage,
            stop_stage=runtime.stop_stage,
            is_running=runtime.is_running,
            is_connected=runtime.is_connected,
            command_heartbeat_age=runtime.heartbeat_age,
            monotonic=clock.monotonic,
            monotonic_ns=clock.monotonic_ns,
            wait=lambda seconds: (clock.advance(seconds), False)[1],
        )

        result = supervisor.run()
        events = supervisor.drain_events()

        self.assertEqual(result.completed_phases, 1)
        self.assertEqual(runtime.starts, [])
        self.assertTrue(any(item.kind == "stage_skipped" for item in events))


if __name__ == "__main__":
    unittest.main()
