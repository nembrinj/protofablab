"""Slow inference must replace waiting frames and preserve completed results."""

from threading import Event
import time

from gait_monitor.worker import LatestFrameWorker


def test_latest_waiting_frame_wins_and_shutdown_closes_worker():
    entered, release, finished, closed = Event(), Event(), Event(), Event()
    seen = []

    def process(frame):
        seen.append(frame)
        if frame == 1:
            entered.set()
            assert release.wait(2)
        else:
            finished.set()
        return frame * 10

    worker = LatestFrameWorker(process, closed.set)
    try:
        worker.submit(1)
        assert entered.wait(2)
        worker.submit(2)
        worker.submit(3)
        release.set()
        assert finished.wait(2)
        results = []
        deadline = time.monotonic() + 2
        while len(results) < 2 and time.monotonic() < deadline:
            results.extend(worker.drain())
            time.sleep(0.001)
        assert seen == [1, 3]
        assert results == [(10, None), (30, None)]
        assert worker.dropped == 1
    finally:
        release.set()
        assert worker.stop()
    assert closed.is_set()
