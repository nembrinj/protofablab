"""Causal step events from the distance between the ankles, for ROS and video.

Seen from the side, the two ankles are furthest apart along the walking
direction when a foot lands and come together while one leg swings past the
other. One step is one "feet apart" moment between two "feet together" moments,
the same idea as the LiDAR step counter. The spread is divided by the walker's
leg length in the image, so the thresholds do not depend on the distance to the
camera, and its absolute value is used, so a left/right swap of the ankles by
the pose model does not count a step. Once emitted, an event is immutable.
"""

from collections import deque
from dataclasses import dataclass, fields
import math
import uuid

HIP, KNEE, ANKLE = (23, 24), (25, 26), (27, 28)


@dataclass(frozen=True)
class StreamConfig:
    """Spreads are fractions of the leg length (hip to ankle); times in seconds."""

    min_visibility: float = 0.5
    # Tuned for patients with small steps (from about 0.2 m for a 0.9 m leg).
    # For healthy walkers only, 0.25 and 0.15 ignore more keypoint jitter.
    spread_open: float = 0.18    # feet at least this far apart: a step is in progress
    min_rise: float = 0.10       # and opened by at least this much since they were closest
    smoothing_s: float = 0.08    # time constant of the smoothed spread
    peak_drop: float = 0.6       # confirm once the spread falls below this part of its peak,
                                 # or by min_rise from it
    hold_s: float = 0.6          # or once it stayed below its peak this long (stopped mid-stride)
    min_step_s: float = 0.25
    max_gap_s: float = 0.5       # longer without usable legs forgets the step in progress
    cadence_window_s: float = 6.0
    cadence_timeout_s: float = 2.5

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{field.name} must be finite and positive')
        if self.min_visibility > 1:
            raise ValueError('min_visibility must not exceed 1')
        if self.peak_drop >= 1:
            raise ValueError('peak_drop must be below 1')


@dataclass(frozen=True)
class Step:
    """One step, timed when the feet were furthest apart; prominence is that spread."""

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


class StreamingGait:
    """Process a single, ordered stream of poses without importing an ML runtime."""

    algorithm = 'ankle_spread_v2'

    def __init__(self, config=None):
        self.config = config or StreamConfig()
        self.reset()

    def reset(self):
        """Start a new count epoch after a model change or time reset."""
        self.run_id = uuid.uuid4().hex
        self.steps = 0
        self._last_stamp = None
        self._leg = None
        self._clear_tracking()

    def _clear_tracking(self):
        self._spread = None   # (smoothed spread, stamp)
        self._trough = None   # smallest spread since the last step
        self._peak = None     # (spread, stamp, foot) of the step in progress
        self._last_usable = None
        self._last_step = None
        self._event_times = deque()

    def _usable(self, point):
        values = (point.x, point.y, point.visibility)
        return all(math.isfinite(v) for v in values) \
            and 0 <= point.x <= 1 and 0 <= point.y <= 1 \
            and point.visibility >= self.config.min_visibility

    def _leg_length(self, landmarks, aspect):
        def dist(a, b):
            return math.hypot((a.x - b.x) * aspect, a.y - b.y)
        lengths = [dist(landmarks[h], landmarks[k]) + dist(landmarks[k], landmarks[a])
                   for h, k, a in zip(HIP, KNEE, ANKLE) if self._usable(landmarks[h])]
        if lengths:
            length = sum(lengths) / len(lengths)
            # Smoothed: the leg looks shorter while it bends, the walker stays the same.
            self._leg = length if self._leg is None else 0.8 * self._leg + 0.2 * length
        return self._leg

    def update(self, stamp_s, landmarks, aspect=1.0):
        """Return (frame measurement, newly confirmed events), exactly once per frame.

        aspect is the image width divided by its height, to compare x and y.
        """
        if not math.isfinite(stamp_s) or stamp_s < 0:
            raise ValueError('frame timestamp must be finite and nonnegative')
        if not math.isfinite(aspect) or aspect <= 0:
            raise ValueError('aspect must be finite and positive')
        if self._last_stamp is not None and stamp_s <= self._last_stamp:
            raise ValueError('frame timestamps must strictly increase')
        self._last_stamp = stamp_s
        pose = bool(landmarks)
        legs = pose and len(landmarks) >= 29 \
            and all(self._usable(landmarks[i]) for i in KNEE + ANKLE)
        events = []
        if self._last_usable is not None and stamp_s - self._last_usable > self.config.max_gap_s:
            # The walker left the image or was hidden mid-stride: the feet were
            # seen wide apart, so that step happened; keep it, then start over.
            if self._peak is not None:
                events.append(self._confirm())
            self._clear_tracking()
            events = [event for event in events if event is not None]
        leg = self._leg_length(landmarks, aspect) if legs else None
        if legs and leg:
            self._last_usable = stamp_s
            left, right = landmarks[ANKLE[0]], landmarks[ANKLE[1]]
            spread = abs(left.x - right.x) * aspect / leg
            foot = 'L' if left.x > right.x else 'R'
            event = self._track(stamp_s, spread, foot)
            if event is not None:
                events.append(event)
        while self._event_times and stamp_s - self._event_times[0] > self.config.cadence_window_s:
            self._event_times.popleft()
        since = stamp_s - self._last_step if self._last_step is not None else math.nan
        cadence = math.nan
        if len(self._event_times) >= 2 and since <= self.config.cadence_timeout_s:
            cadence = 60 * (len(self._event_times) - 1) / (
                self._event_times[-1] - self._event_times[0])
        return Gait(stamp_s, pose, bool(legs), self.steps, cadence, since, self.run_id), events

    def _track(self, stamp_s, spread, foot):
        config = self.config
        if self._spread is not None:
            # Over time, not frames: at a low frame rate the moment the feet pass
            # each other is only a frame or two and must not be smoothed away.
            previous, previous_s = self._spread
            weight = 1 - math.exp(-(stamp_s - previous_s) / config.smoothing_s)
            spread = weight * spread + (1 - weight) * previous
        self._spread = spread, stamp_s
        if self._peak is None:
            # A stride already open when tracking starts is not counted: its
            # start was not seen. The feet must first come closer, then open.
            self._trough = spread if self._trough is None else min(self._trough, spread)
            if spread >= config.spread_open and spread - self._trough >= config.min_rise:
                self._peak = (spread, stamp_s, foot)
            return None
        peak, peak_s, _ = self._peak
        if spread > peak:
            self._peak = (spread, stamp_s, foot)
            return None
        closing = spread <= max(peak * config.peak_drop, peak - config.min_rise)
        if not closing and stamp_s - peak_s < config.hold_s:
            return None
        # The feet were furthest apart at the peak and are closing again.
        self._trough = spread
        return self._confirm()

    def _confirm(self):
        peak, peak_s, peak_foot = self._peak
        self._peak = None
        if self._last_step is not None and peak_s - self._last_step < self.config.min_step_s:
            return None
        self.steps += 1
        self._last_step = peak_s
        self._event_times.append(peak_s)
        return Step(peak_s, peak_foot, peak, self.steps, self.run_id)
