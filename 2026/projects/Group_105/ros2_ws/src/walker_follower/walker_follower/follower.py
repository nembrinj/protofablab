"""
Drive the robot beside the walker, a little ahead of them, from what the LiDAR tracker says.

The walking path runs along the robot's side, so the robot only drives
straight, forward or backward; it does not steer. Its speed along the path:

    the walker's speed + gap_gain_per_s x (how far the walker is from where they should be)

The walker should be lead_m behind the robot, in the direction they walk.
The first part keeps the robot at the walker's speed without lagging
behind; the second closes the gap when it grows or shrinks. When the walker
turns round at the end of the path, the direction flips, and the robot
drives back past them, to be ahead of them again on the walk back.

The robot stands still:

- until the walker first walks, faster than walking_speed_mps;
- when the tracker does not follow the walker, or no longer does (lost);
- when the walker has not been seen for unseen_stop_s; for a shorter gap
  it keeps its speed.

The speed changes by at most max_accel_mps2 and stays within
max_speed_mps; a stop is immediate. The times come from the scans, so a
recording can be replayed.

This module has no ROS imports, so it can be tested without ROS.
"""

from dataclasses import dataclass
import math

# How far from straight to the robot's side the path may lie.
MAX_PATH_TILT_RAD = math.radians(10)
MAX_STEP_S = 0.25  # a longer gap between two messages counts as this long

NOT_FOLLOWING = 'not following'
UNSEEN = 'walker not seen'
WAITING = 'waiting'
BESIDE = 'beside'


@dataclass(frozen=True)
class FollowerConfig:
    """Settings of the follower; lengths in metres, times in seconds."""

    # The direction of the path in the scan, counter-clockwise from the
    # robot's front, as for the tracker: 1.5708 on its left, -1.5708 on its right.
    facing_angle_rad: float = math.pi / 2
    lead_m: float = 0.3
    gap_gain_per_s: float = 0.5
    max_speed_mps: float = 0.2
    max_accel_mps2: float = 0.4
    walking_speed_mps: float = 0.1
    unseen_stop_s: float = 0.5

    def __post_init__(self):
        for name in ['lead_m', 'gap_gain_per_s', 'max_speed_mps', 'max_accel_mps2',
                     'walking_speed_mps', 'unseen_stop_s']:
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be a positive number, got {value}')
        if not math.isfinite(self.facing_angle_rad) \
                or abs(math.cos(self.facing_angle_rad)) > math.sin(MAX_PATH_TILT_RAD):
            raise ValueError(
                "the path must run along the robot's side: facing_angle_rad 1.5708 with the "
                f'path on its left, -1.5708 on its right; got {self.facing_angle_rad}')


@dataclass(frozen=True)
class Seen:
    """What the tracker said in one message."""

    stamp_s: float
    following: bool
    people_count: int
    position_m: float  # along the path, from the robot
    speed_mps: float  # along the path, over the floor


@dataclass(frozen=True)
class Drive:
    """The robot's forward speed, and why."""

    speed_mps: float  # forward, positive ahead of the robot
    state: str  # one of NOT_FOLLOWING, UNSEEN, WAITING, BESIDE


def clamp(value, low, high):
    return max(low, min(high, value))


class WalkerFollower:
    """Turns the tracker's messages into the robot's forward speed."""

    def __init__(self, config=None):
        self._config = config or FollowerConfig()
        # How far the robot moves along the path when it drives 1 m forward.
        self._forward_along = -math.sin(self._config.facing_angle_rad)
        self._reset()

    def _reset(self):
        self._direction = 0  # the way the walker walks along the path, +1 or -1; 0 before
        self._speed_mps = 0.0
        self._stamp_s = None
        self._seen_s = None

    def stop(self):
        """Stand still from now on, until the next message says otherwise."""
        self._speed_mps = 0.0

    def update(self, seen):
        """Take one message of the tracker and return how the robot should drive."""
        config = self._config
        if not seen.following or (self._stamp_s is not None and seen.stamp_s < self._stamp_s):
            # Lost, or the time went back: a replay started again.
            self._reset()
        if not seen.following:
            return Drive(0.0, NOT_FOLLOWING)
        step_s = self._step_s(seen.stamp_s)
        if seen.people_count != 1 or not math.isfinite(seen.position_m):
            if self._seen_s is None or seen.stamp_s - self._seen_s > config.unseen_stop_s:
                self._speed_mps = 0.0
                return Drive(0.0, UNSEEN)
            return Drive(self._speed_mps, BESIDE if self._direction else WAITING)

        self._seen_s = seen.stamp_s
        # Right after the walker is found, their speed is not known yet.
        walker_mps = seen.speed_mps if math.isfinite(seen.speed_mps) else 0.0
        if abs(walker_mps) > config.walking_speed_mps:
            self._direction = 1 if walker_mps > 0 else -1
        if not self._direction:
            return Drive(0.0, WAITING)
        wanted_m = -self._direction * config.lead_m  # where the walker should be, from the robot
        along_mps = walker_mps + config.gap_gain_per_s * (seen.position_m - wanted_m)
        wanted_mps = clamp(along_mps / self._forward_along,
                           -config.max_speed_mps, config.max_speed_mps)
        change = config.max_accel_mps2 * step_s
        self._speed_mps = clamp(wanted_mps, self._speed_mps - change, self._speed_mps + change)
        return Drive(self._speed_mps, BESIDE)

    def _step_s(self, stamp_s):
        """Return the time since the last message, and remember this one's."""
        last_s, self._stamp_s = self._stamp_s, stamp_s
        if last_s is None:
            return 0.0
        return min(stamp_s - last_s, MAX_STEP_S)
