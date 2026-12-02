"""Join delayed camera events to LiDAR walk intervals without ROS imports."""

from bisect import bisect_right
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CameraFrame:
    """Quality at a frame acquisition time, including its model/count epoch."""

    stamp_s: float
    run_id: str
    legs_visible: bool
    model: str
    algorithm: str
    confirmed_steps: int = -1  # -1 for older/offline quality records without a counter


@dataclass(frozen=True)
class CameraStep:
    """Immutable camera event identified within its run."""

    stamp_s: float
    run_id: str
    event_id: int


@dataclass(frozen=True)
class CameraMetrics:
    """Camera counts over the same moving interval as the LiDAR summary."""

    valid: bool = False
    steps: int = 0
    cadence_spm: float = math.nan
    coverage: float = 0.0
    model: str = ''
    algorithm: str = ''


def _intersections(left, right):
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
    """Bounded acquisition-time history; accept cross-topic delivery in any order."""

    def __init__(self, stop_speed_mps=0.15, max_gap_s=0.25, min_coverage=0.9,
                 history_s=300.0, max_records=20000, max_context_gap_s=2.0):
        if not all(math.isfinite(x) and x > 0 for x in
                   (stop_speed_mps, max_gap_s, history_s, max_context_gap_s)):
            raise ValueError('camera history windows and speed must be positive')
        if not math.isfinite(min_coverage) or not 0 < min_coverage <= 1:
            raise ValueError('min_coverage must be in (0, 1]')
        if max_records < 2:
            raise ValueError('max_records must be at least 2')
        self.stop_speed_mps = stop_speed_mps
        self.max_gap_s = max_gap_s
        self.min_coverage = min_coverage
        self.history_s = history_s
        self.max_records = max_records
        self.max_context_gap_s = max_context_gap_s
        self.reset()

    def reset(self):
        """Discard all source-time history when replay/session time goes backward."""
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
        # Keep one sample before the boundary for interval interpolation.
        first = max(0, bisect_right(records, cutoff, key=lambda item: item.stamp_s) - 1)
        del records[:max(first, len(records) - self.max_records)]

    def add_frame(self, frame):
        """Store valid and invalid poses: invalid intervals count against coverage."""
        self._insert(self.frames, frame)

    def add_person(self, seen):
        """Store LiDAR movement context used by the session's moving-time rule."""
        self._insert(self.people, seen)

    def add_step(self, event):
        """Deduplicate retransmissions without confusing different detector epochs."""
        key = event.run_id, event.event_id
        if key in self._ids:
            return
        self._insert(self.events, event)
        self._ids = {(item.run_id, item.event_id) for item in self.events}

    def summarize(self, start_s, end_s, moving_s, count_from_s=None):
        """Use (start, end] for events so a turn never belongs to both walks.

        count_from_s, earlier than start_s, also gives the walk the steps just
        before the LiDAR noticed it: there the LiDAR has no speed yet, so those
        steps need only usable legs. From start_s on, steps also need movement,
        so stepping on the spot during a stop is not counted. Cadence comes from
        the times of the first and last step.
        """
        walk_start_s = start_s
        if count_from_s is not None and math.isfinite(count_from_s):
            start_s = min(start_s, count_from_s)
        if end_s <= start_s or moving_s <= 0:
            return CameraMetrics()
        moving = []
        for before, now in zip(self.people, self.people[1:]):
            if now.people_count == 1 and math.isfinite(now.speed_mps) \
                    and abs(now.speed_mps) >= self.stop_speed_mps:
                left = max(start_s, before.stamp_s, now.stamp_s - self.max_context_gap_s)
                right = min(end_s, now.stamp_s)
                if right > left:
                    moving.append((left, right))
        visible = []
        identities = set()
        for i, frame in enumerate(self.frames):
            next_s = self.frames[i + 1].stamp_s if i + 1 < len(self.frames) else end_s
            left = max(start_s, frame.stamp_s)
            right = min(end_s, next_s, frame.stamp_s + self.max_gap_s)
            if right <= left:
                continue
            identities.add((frame.run_id, frame.model, frame.algorithm))
            if frame.legs_visible:
                visible.append((left, right))
        covered = _intersections(moving, visible)
        coverage = min(1.0, sum(b - a for a, b in covered) / moving_s)
        lead = [(a, min(b, walk_start_s)) for a, b in visible if a < walk_start_s]
        times = sorted(event.stamp_s for event in self.events
                       if start_s < event.stamp_s <= end_s and
                       any(a < event.stamp_s <= b for a, b in covered + lead))
        steps = len(times)
        valid = len(identities) == 1 and coverage + 1e-9 >= self.min_coverage
        counters = [frame for frame in self.frames
                    if start_s <= frame.stamp_s <= end_s and frame.confirmed_steps >= 0]
        if len(counters) >= 2 and len(identities) == 1:
            first, last = counters[0], counters[-1]
            expected = last.confirmed_steps - first.confirmed_steps
            received = sum(event.run_id == last.run_id and
                           first.confirmed_steps < event.event_id <= last.confirmed_steps
                           for event in self.events)
            valid = valid and expected >= 0 and received == expected
        model = next(iter(identities))[1] if len(identities) == 1 else ''
        algorithm = next(iter(identities))[2] if len(identities) == 1 else ''
        cadence = math.nan
        if valid and steps >= 2 and times[-1] > times[0]:
            cadence = 60 * (steps - 1) / (times[-1] - times[0])
        return CameraMetrics(valid, steps, cadence, coverage, model, algorithm)
