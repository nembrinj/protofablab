"""
Count the camera's steps during each walk the LiDAR saw.

The LiDAR says when a walk started and ended, and the steps the camera saw in
that time are the walk's. They arrive late, so they are kept by the time they
were taken, and counted once the walk has ended. The count is used only when
the camera saw the legs for enough of the walk.

This module has no ROS imports, so it can be tested without ROS.
"""

from bisect import bisect_right
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CameraFrame:
    """Whether the legs were seen in one frame, by which model, and in which run of it."""

    stamp_s: float
    run_id: str
    legs_visible: bool
    model: str
    algorithm: str
    confirmed_steps: int = -1  # counted in this run so far; -1 when not known


@dataclass(frozen=True)
class CameraStep:
    """One step the camera counted; run_id and event_id together are unique."""

    stamp_s: float
    run_id: str
    event_id: int


@dataclass(frozen=True)
class CameraMetrics:
    """The camera's count for one walk; coverage is the part of it the legs were seen."""

    valid: bool = False
    steps: int = 0
    cadence_spm: float = math.nan
    coverage: float = 0.0
    model: str = ''
    algorithm: str = ''


class CameraHistory:
    """What the camera saw lately, by the time it was taken."""

    def __init__(self, max_gap_s=0.25, min_coverage=0.5, history_s=300.0, max_records=20000):
        if not all(math.isfinite(x) and x > 0 for x in (max_gap_s, history_s)):
            raise ValueError('camera history windows must be positive')
        if not math.isfinite(min_coverage) or not 0 < min_coverage <= 1:
            raise ValueError('min_coverage must be in (0, 1]')
        if max_records < 2:
            raise ValueError('max_records must be at least 2')
        self.max_gap_s = max_gap_s
        self.min_coverage = min_coverage
        self.history_s = history_s
        self.max_records = max_records
        self.reset()

    def reset(self):
        """Forget everything, when the time goes back: a replay started again."""
        self.frames = []
        self.events = []
        self._ids = set()
        self._latest = -math.inf

    def _insert(self, records, record):
        stamp = record.stamp_s
        if not math.isfinite(stamp):
            raise ValueError('source time must be finite')
        index = bisect_right(records, stamp, key=lambda item: item.stamp_s)
        records.insert(index, record)
        self._latest = max(self._latest, stamp)
        cutoff = self._latest - self.history_s
        # One record from before the cutoff stays: the time after it is still needed.
        first = max(0, bisect_right(records, cutoff, key=lambda item: item.stamp_s) - 1)
        del records[:max(first, len(records) - self.max_records)]

    def add_frame(self, frame):
        """Store a frame, also one without the legs: it counts against the coverage."""
        self._insert(self.frames, frame)

    def add_step(self, event):
        """Store a step once, even when it arrives twice."""
        key = event.run_id, event.event_id
        if key in self._ids:
            return
        self._insert(self.events, event)
        self._ids = {(item.run_id, item.event_id) for item in self.events}

    def summarize(self, start_s, end_s, moving_s):
        """
        Return the camera's numbers for the walk from start_s to end_s.

        A step at start_s belongs to the walk before, so that a step at the
        turn is not counted twice. moving_s is how long the walker walked, from
        the LiDAR; it is only used for the steps per minute.
        """
        if end_s <= start_s or moving_s <= 0:
            return CameraMetrics()
        legs_seen_s, sources = self._legs_seen(start_s, end_s)
        coverage = min(1.0, legs_seen_s / (end_s - start_s))
        steps = sum(start_s < step.stamp_s <= end_s for step in self.events)
        if len(sources) != 1:  # no frames, or the model was changed or started again
            return CameraMetrics(steps=steps, coverage=coverage)
        _, model, algorithm = sources.pop()
        valid = coverage + 1e-9 >= self.min_coverage and self._all_steps_arrived(start_s, end_s)
        # The camera counts only while it sees the legs, so it gets that part of the
        # walking time: with the legs always seen, the same time as the LiDAR's steps.
        seen_s = coverage * moving_s
        return CameraMetrics(valid, steps, steps / seen_s * 60 if valid else math.nan,
                             coverage, model, algorithm)

    def _legs_seen(self, start_s, end_s):
        """Return how long the legs were seen, and the runs, models and algorithms that looked."""
        seen_s = 0.0
        sources = set()
        for i, frame in enumerate(self.frames):
            next_s = self.frames[i + 1].stamp_s if i + 1 < len(self.frames) else end_s
            left = max(start_s, frame.stamp_s)
            right = min(end_s, next_s, frame.stamp_s + self.max_gap_s)
            if right <= left:
                continue
            sources.add((frame.run_id, frame.model, frame.algorithm))
            if frame.legs_visible:
                seen_s += right - left
        return seen_s, sources

    def _all_steps_arrived(self, start_s, end_s):
        """Return whether every step the frames say was counted has also arrived here."""
        counters = [frame for frame in self.frames
                    if start_s <= frame.stamp_s <= end_s and frame.confirmed_steps >= 0]
        if len(counters) < 2:
            return True
        first, last = counters[0], counters[-1]
        expected = last.confirmed_steps - first.confirmed_steps
        received = sum(step.run_id == last.run_id and
                       first.confirmed_steps < step.event_id <= last.confirmed_steps
                       for step in self.events)
        return expected >= 0 and received == expected
