"""Causal step events from foot motion relative to the floor, for ROS and video.

A foot on the ground moves exactly like the floor around it, even when the
camera (the robot) turns. A swinging foot does not. Each frame, dense optical
flow is measured in a small region around the feet (found by the pose model)
and the camera's own motion, the median flow of the image outside the person,
is subtracted. What remains is foot motion in shank lengths (knee to ankle) per
second. One step is one burst of that motion: it starts when a foot lifts and
ends when it is back on the ground.

The pose model only has to find the feet roughly. Its ankle points often jump
between the two feet from one frame to the next, which made the ankle-distance
counter (streaming.py) count steps while the walker stood still; the image
motion does not jump. Once emitted, an event is immutable.
"""

from collections import deque
from dataclasses import dataclass, fields
import math
import uuid

import cv2
import numpy as np

from .streaming import Gait, Step

KNEE, ANKLE = (25, 26), (27, 28)  # MediaPipe numbering, as PoseDetector returns them


@dataclass(frozen=True)
class FootMotionConfig:
    """Motion is in shank lengths per second; times in seconds."""

    min_score: float = 0.3      # keypoint score to use an ankle or knee
    flow_width: int = 320       # optical flow on frames scaled to this width
    region_side: float = 0.7    # foot region: ankles +- this many shanks sideways,
    region_up: float = 0.3      # this many above the ankles,
    region_down: float = 0.4    # and this many below
    person_pad: float = 0.3     # person box (from keypoints) padding, excluded from camera motion
    percentile: float = 90.0    # the fastest 10 % of pixels in the foot region
    motion_on: float = 1.0      # a foot is moving
    motion_off: float = 0.6     # ... and is still again below this
    min_peak: float = 1.2       # a burst must reach this to be a step
    settle_s: float = 0.5       # still for this long ends the burst (one slow swing may pause)
    dip_ratio: float = 0.4      # or a fall below this part of its peak (continuous walking:
                                # the next foot lifts before the motion is ever still)
    min_step_s: float = 0.5     # bursts closer than this are the same step (max 120 steps/min),
    min_step_ratio: float = 0.4   # or closer than this part of the usual step interval
    max_dt_s: float = 0.5       # frames further apart give no motion value
    cadence_window_s: float = 12.0
    cadence_timeout_s: float = 6.0  # slow walkers: patients may take 3 s per step

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{field.name} must be finite and positive')
        if self.motion_off >= self.motion_on:
            raise ValueError('motion_off must be below motion_on')
        if self.percentile > 100:
            raise ValueError('percentile must not exceed 100')
        if self.dip_ratio >= 1 or self.min_step_ratio >= 1:
            raise ValueError('dip_ratio and min_step_ratio must be below 1')


class FootMotionGait:
    """Process a single, ordered stream of frames and poses."""

    algorithm = 'foot_motion_v1'

    def __init__(self, config=None):
        self.config = config or FootMotionConfig()
        self.reset()

    def reset(self):
        """Start a new count epoch after a model change or time reset."""
        self.run_id = uuid.uuid4().hex
        self.steps = 0
        self._last_stamp = None
        self._prev_gray = None
        self._prev_ok = False
        self._shank = None
        self._burst = None       # [peak, last time above motion_on, motion near L, near R, start]
        self._last_step = None
        self._event_times = deque()
        self._intervals = deque(maxlen=6)
        self.motion = math.nan   # last foot motion value, for plots and the overlay
        self.region = None       # last foot region (x0, y0, x1, y1) in pixels

    def _usable(self, point):
        return math.isfinite(point.x) and math.isfinite(point.y) \
            and 0 <= point.x <= 1 and 0 <= point.y <= 1 and point.visibility >= self.config.min_score

    def update(self, stamp_s, frame, landmarks):
        """Return (frame measurement, newly confirmed events), exactly once per frame.

        frame is the BGR image the landmarks were found in.
        """
        if not math.isfinite(stamp_s) or stamp_s < 0:
            raise ValueError('frame timestamp must be finite and nonnegative')
        if self._last_stamp is not None and stamp_s <= self._last_stamp:
            raise ValueError('frame timestamps must strictly increase')
        config = self.config
        dt = stamp_s - self._last_stamp if self._last_stamp is not None else math.inf
        self._last_stamp = stamp_s
        height, width = frame.shape[:2]
        scale = config.flow_width / width
        gray = cv2.cvtColor(cv2.resize(frame, (config.flow_width, max(8, round(height * scale))),
                                       interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        pose = bool(landmarks)
        ankles = [landmarks[i] for i in ANKLE if pose and len(landmarks) > i and self._usable(landmarks[i])]
        legs = bool(ankles)
        self.motion, self.region = math.nan, None
        if legs:
            self._update_shank(landmarks, width, height)
        ok = legs and self._shank is not None
        if ok and self._prev_ok and self._prev_gray is not None and dt <= config.max_dt_s:
            self.motion = self._foot_motion(gray, landmarks, ankles, width, height, scale, dt)
        self._prev_gray, self._prev_ok = gray, ok
        events = [event for event in [self._track(stamp_s)] if event is not None]

        while self._event_times and stamp_s - self._event_times[0] > config.cadence_window_s:
            self._event_times.popleft()
        since = stamp_s - self._last_step if self._last_step is not None else math.nan
        cadence = math.nan
        if len(self._event_times) >= 2 and since <= config.cadence_timeout_s:
            cadence = 60 * (len(self._event_times) - 1) / (
                self._event_times[-1] - self._event_times[0])
        return Gait(stamp_s, pose, legs, self.steps, cadence, since, self.run_id), events

    def _update_shank(self, landmarks, width, height):
        lengths = [math.hypot((landmarks[k].x - landmarks[a].x) * width,
                              (landmarks[k].y - landmarks[a].y) * height)
                   for k, a in zip(KNEE, ANKLE)
                   if self._usable(landmarks[k]) and self._usable(landmarks[a])]
        if lengths:
            length = float(np.median(lengths))
            # Smoothed: the shank looks shorter when it tilts, the walker stays the same.
            self._shank = length if self._shank is None else 0.8 * self._shank + 0.2 * length

    def _foot_motion(self, gray, landmarks, ankles, width, height, scale, dt):
        config, shank = self.config, self._shank
        flow = cv2.calcOpticalFlowFarneback(self._prev_gray, gray, None, 0.5, 3, 15, 3, 5, 1.1, 0)
        fh, fw = flow.shape[:2]
        ax = [p.x * width for p in ankles]
        ay = [p.y * height for p in ankles]
        x0, x1 = min(ax) - config.region_side * shank, max(ax) + config.region_side * shank
        y0, y1 = min(ay) - config.region_up * shank, max(ay) + config.region_down * shank
        X0, X1 = int(np.clip(x0 * scale, 0, fw)), int(np.clip(x1 * scale, 0, fw))
        Y0, Y1 = int(np.clip(y0 * scale, 0, fh)), int(np.clip(y1 * scale, 0, fh))
        if X1 - X0 < 3 or Y1 - Y0 < 3:
            return math.nan
        self.region = (x0, y0, x1, y1)
        # Camera motion: the image outside the person (keypoints, padded, down to the feet).
        seen = [p for p in landmarks if self._usable(p)]
        bx0 = min(min(p.x for p in seen) * width - config.person_pad * shank, x0)
        bx1 = max(max(p.x for p in seen) * width + config.person_pad * shank, x1)
        keep = np.ones((fh, fw), bool)
        keep[:, int(np.clip(bx0 * scale, 0, fw)):int(np.clip(bx1 * scale, 0, fw))] = False
        region = flow[Y0:Y1, X0:X1].reshape(-1, 2)
        # Two estimates of the camera motion: the whole image beside the person, and the
        # floor beside the feet. Dark, textureless walls fool the first when the robot
        # shakes, the near floor's parallax the second when it drives. A planted foot
        # moves with the right one, so the smaller foot motion is the one to trust.
        motion, camera = math.inf, None
        for top in (0, Y0):
            part = flow[top:][keep[top:]]
            estimate = np.median(part if len(part) > 200 else flow.reshape(-1, 2), axis=0)
            value = float(np.percentile(np.linalg.norm(region - estimate, axis=1), config.percentile))
            if value < motion:
                motion, camera = value, estimate
        motion = motion / scale / shank / dt
        # Which foot moved: motion near each ankle point (labels may be swapped by the model).
        self._near = []
        for i in ANKLE:
            p = landmarks[i]
            if not self._usable(p):
                self._near.append(0.0)
                continue
            cx, cy, r = p.x * width * scale, p.y * height * scale, 0.35 * shank * scale
            a0, a1 = int(np.clip(cx - r, 0, fw)), int(np.clip(cx + r, 0, fw))
            b0, b1 = int(np.clip(cy - r, 0, fh)), int(np.clip(cy + r, 0, fh))
            patch = flow[b0:b1, a0:a1].reshape(-1, 2)
            self._near.append(float(np.percentile(np.linalg.norm(patch - camera, axis=1), 90))
                              if len(patch) else 0.0)
        return motion

    def _track(self, stamp_s):
        config, motion = self.config, self.motion
        if math.isfinite(motion) and motion >= config.motion_on:
            if self._burst is None:
                self._burst = [0.0, stamp_s, 0.0, 0.0, stamp_s]
            burst = self._burst
            burst[0], burst[1] = max(burst[0], motion), stamp_s
            burst[2] += self._near[0]
            burst[3] += self._near[1]
            return None
        if self._burst is None:
            return None
        still = not math.isfinite(motion) or motion < config.motion_off
        dipped = math.isfinite(motion) and motion < config.dip_ratio * self._burst[0]
        if not dipped and (not still or stamp_s - self._burst[1] < config.settle_s):
            return None
        # The foot is down: it landed when the burst last moved.
        peak, landed, near_left, near_right, _ = self._burst
        self._burst = None
        if peak < config.min_peak:
            return None
        if self._last_step is not None:
            interval = landed - self._last_step
            usual = float(np.median(self._intervals)) if self._intervals else 0.0
            if interval < max(config.min_step_s, config.min_step_ratio * usual):
                return None
            self._intervals.append(interval)
        self.steps += 1
        self._last_step = landed
        self._event_times.append(landed)
        foot = 'L' if near_left >= near_right else 'R'
        return Step(landed, foot, round(peak, 3), self.steps, self.run_id)
