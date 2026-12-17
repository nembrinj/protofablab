"""
Count the camera's steps during each walk the LiDAR saw.

The camera's results arrive later than the LiDAR's, so both are kept by the
time they were taken, and joined once the walk has ended. The camera's count
is used only when it saw the legs for enough of the time the walker moved.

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
    """Camera counts over the LiDAR's walk; per minute of the moving time the legs were seen."""

    valid: bool = False
    steps: int = 0
    cadence_spm: float = math.nan
    coverage: float = 0.0
    model: str = ''
    algorithm: str = ''


def _intersections(left, right):
    """Return the times that are in both lists of (start, end), each sorted by time."""
    result = []
    i = j = 0
    while i < len(left) and j < len(right):
        start = max(left[i][0], right[j][0])
        end = min(left[i][1], right[j][1])
        if end > start:
            result.append((start, end))
        if left[i][1] <= right[j][1]:
            i += 1
        else:
            j += 1
    return result


class CameraHistory:
    """What the LiDAR and the camera saw lately, by the time it was taken."""

    def __init__(self, stop_speed_mps=0.15, max_gap_s=0.25, min_coverage=0.5,
                 history_s=300.0, max_records=20000, max_context_gap_s=2.0,
                 following_stop_speed_mps=0.08):
        if not all(math.isfinite(x) and x > 0 for x in
                   (stop_speed_mps, max_gap_s, history_s, max_context_gap_s,
                    following_stop_speed_mps)):
            raise ValueError('camera history windows and speed must be positive')
        if not math.isfinite(min_coverage) or not 0 < min_coverage <= 1:
            raise ValueError('min_coverage must be in (0, 1]')
        if max_records < 2:
            raise ValueError('max_records must be at least 2')
        self.stop_speed_mps = stop_speed_mps
        self.following_stop_speed_mps = following_stop_speed_mps
        self.max_gap_s = max_gap_s
        self.min_coverage = min_coverage
        self.history_s = history_s
        self.max_records = max_records
        self.max_context_gap_s = max_context_gap_s
        self.reset()

    def reset(self):
        """Forget everything, when the time goes back: a replay started again."""
        self.frames = []
        self.people = []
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

    def add_person(self, seen):
        """Store what the LiDAR saw, to know when the walker moved."""
        self._insert(self.people, seen)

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
        turn is not counted twice.
        """
        if end_s <= start_s or moving_s <= 0:
            return CameraMetrics()
        legs_seen, sources = self._legs_seen(start_s, end_s)
        counted = _intersections(self._moving(start_s, end_s), legs_seen)
        coverage = min(1.0, sum(end - start for start, end in counted) / moving_s)
        steps = sum(start_s < step.stamp_s <= end_s and
                    any(start < step.stamp_s <= end for start, end in counted)
                    for step in self.events)
        if len(sources) != 1:  # no frames, or the model was changed or started again
            return CameraMetrics(steps=steps, coverage=coverage)
        _, model, algorithm = sources.pop()
        valid = coverage + 1e-9 >= self.min_coverage and self._all_steps_arrived(start_s, end_s)
        # Steps are counted only while the legs were seen, so they are divided by that time.
        seen_s = coverage * moving_s
        return CameraMetrics(valid, steps, steps / seen_s * 60 if valid else math.nan,
                             coverage, model, algorithm)

    def _moving(self, start_s, end_s):
        """Return when the walker moved, by the same rule as the session's moving time."""
        moving = []
        for before, now in zip(self.people, self.people[1:]):
            stop_speed_mps = (self.following_stop_speed_mps if now.following
                              else self.stop_speed_mps)
            if now.people_count == 1 and math.isfinite(now.speed_mps) \
                    and abs(now.speed_mps) >= stop_speed_mps:
                left = max(start_s, before.stamp_s, now.stamp_s - self.max_context_gap_s)
                right = min(end_s, now.stamp_s)
                if right > left:
                    moving.append((left, right))
        return moving

    def _legs_seen(self, start_s, end_s):
        """Return when the legs were seen, and the runs, models and algorithms that looked."""
        seen = []
        sources = set()
        for i, frame in enumerate(self.frames):
            next_s = self.frames[i + 1].stamp_s if i + 1 < len(self.frames) else end_s
            left = max(start_s, frame.stamp_s)
            right = min(end_s, next_s, frame.stamp_s + self.max_gap_s)
            if right <= left:
                continue
            sources.add((frame.run_id, frame.model, frame.algorithm))
            if frame.legs_visible:
                seen.append((left, right))
        return seen, sources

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
