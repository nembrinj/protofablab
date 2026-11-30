"""Causal ankle-lift candidates shared by ROS and standalone video processing.

Events are confirmed after the ankle falls from its highest point. Once emitted,
an event is immutable. These are lift candidates, not validated heel contacts.
"""

from collections import deque
from dataclasses import dataclass, fields
import math
import uuid


@dataclass(frozen=True)
class StreamConfig:
    """Normalized image distances and time windows in seconds."""

    min_visibility: float = 0.5
    min_prominence: float = 0.006
    confirmation_s: float = 0.05
    min_same_foot_s: float = 0.4
    min_step_s: float = 0.18
    max_gap_s: float = 0.25
    cadence_window_s: float = 6.0
    cadence_timeout_s: float = 2.5

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{field.name} must be finite and positive')
        if self.min_visibility > 1:
            raise ValueError('min_visibility must not exceed 1')


@dataclass(frozen=True)
class Step:
    """One confirmed lift, timed at its peak rather than confirmation."""

    stamp_s: float
    foot: str
    prominence: float
    event_id: int
    run_id: str


@dataclass(frozen=True)
class Gait:
    """Measurement at one acquisition timestamp; NaN denotes unknown cadence."""

    stamp_s: float
    pose_detected: bool
    legs_visible: bool
    steps: int
    cadence_spm: float
    time_since_last_step_s: float
    run_id: str


class _Lift:
    def __init__(self):
        self.low = None
        self.peak = None
        self.peak_s = None
        self.rising = False

    def update(self, stamp_s, value, config):
        if self.low is None:
            self.low = self.peak = value
            self.peak_s = stamp_s
        if not self.rising:
            self.low = min(self.low, value)
            if value - self.low >= config.min_prominence:
                self.rising = True
                self.peak, self.peak_s = value, stamp_s
            return None
        if value > self.peak:
            self.peak, self.peak_s = value, stamp_s
        if self.peak - value < config.min_prominence \
                or stamp_s - self.peak_s < config.confirmation_s:
            return None
        event = self.peak_s, self.peak - self.low
        self.rising = False
        self.low = self.peak = value
        return event


class StreamingGait:
    """Process a single, ordered stream of poses without importing an ML runtime."""

    algorithm = 'ankle_lift_v1'

    def __init__(self, config=None):
        self.config = config or StreamConfig()
        self.reset()

    def reset(self):
        """Start a new count epoch after a model change or time reset."""
        self.run_id = uuid.uuid4().hex
        self.steps = 0
        self._last_stamp = None
        self._clear_tracking()

    def _clear_tracking(self):
        self._feet = {foot: _Lift() for foot in ('L', 'R')}
        self._last_foot = {}
        self._last_step = None
        self._event_times = deque()

    def _usable(self, point):
        values = (point.x, point.y, point.visibility)
        return all(math.isfinite(v) for v in values) \
            and 0 <= point.x <= 1 and 0 <= point.y <= 1 \
            and point.visibility >= self.config.min_visibility

    def update(self, stamp_s, landmarks):
        """Return (frame measurement, newly confirmed events), exactly once per frame."""
        if not math.isfinite(stamp_s) or stamp_s < 0:
            raise ValueError('frame timestamp must be finite and nonnegative')
        if self._last_stamp is not None:
            if stamp_s <= self._last_stamp:
                raise ValueError('frame timestamps must strictly increase')
            if stamp_s - self._last_stamp > self.config.max_gap_s:
                self._clear_tracking()
        self._last_stamp = stamp_s
        pose = bool(landmarks)
        legs = pose and len(landmarks) >= 29 \
            and all(self._usable(landmarks[i]) for i in (25, 26, 27, 28))
        events = []
        if not legs:
            self._clear_tracking()
        else:
            candidates = []
            for foot, index in (('L', 27), ('R', 28)):
                candidate = self._feet[foot].update(stamp_s, -landmarks[index].y, self.config)
                if candidate:
                    candidates.append((*candidate, foot))
            # Simultaneous motion of both ankles produces at most one candidate.
            for time_s, prominence, foot in sorted(candidates, key=lambda c: (c[0], -c[1])):
                if time_s - self._last_foot.get(foot, -math.inf) < self.config.min_same_foot_s:
                    continue
                if self._last_step is not None \
                        and time_s - self._last_step < self.config.min_step_s:
                    continue
                self.steps += 1
                self._last_step = self._last_foot[foot] = time_s
                self._event_times.append(time_s)
                events.append(Step(time_s, foot, prominence, self.steps, self.run_id))
        while self._event_times and stamp_s - self._event_times[0] > self.config.cadence_window_s:
            self._event_times.popleft()
        since = stamp_s - self._last_step if self._last_step is not None else math.nan
        cadence = math.nan
        if len(self._event_times) >= 2 and since <= self.config.cadence_timeout_s:
            cadence = 60 * (len(self._event_times) - 1) / (
                self._event_times[-1] - self._event_times[0])
        return Gait(stamp_s, pose, bool(legs), self.steps, cadence, since, self.run_id), events
