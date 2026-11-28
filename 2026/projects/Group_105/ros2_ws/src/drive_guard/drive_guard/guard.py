"""
Decide which speed command may reach the robot's wheels.

The TurtleBot3 driver keeps the last speed command it got, with no time
limit. A stop sent from the laptop over Wi-Fi can get lost, and the robot
then drives on. The guard runs on the robot, between the commands and the
driver, and stops the robot by itself:

- when no command has come for command_timeout_s;
- when no scan has come for scan_timeout_s, because then it cannot see
  what is in the way;
- when something is nearer than stop_distance_m in the direction the robot
  drives, on a strip as wide as the robot plus a margin. Only that direction
  is stopped: the robot can still back away, and turn on the spot.

It also caps the speeds at max_linear_mps and max_angular_rps.

This module has no ROS imports, so it can be tested without ROS.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GuardConfig:
    """Settings of the guard; lengths in metres, times in seconds."""

    command_timeout_s: float = 0.5
    scan_timeout_s: float = 0.5
    max_linear_mps: float = 0.22  # the TurtleBot3 Burger's own limit
    max_angular_rps: float = 1.0
    # The strip checked ahead of and behind the LiDAR. Points nearer than
    # ignore_within_m are the robot itself.
    stop_distance_m: float = 0.35
    half_width_m: float = 0.15
    ignore_within_m: float = 0.12

    def __post_init__(self):
        for name in ['command_timeout_s', 'scan_timeout_s', 'max_linear_mps', 'max_angular_rps',
                     'stop_distance_m', 'half_width_m', 'ignore_within_m']:
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be a positive number, got {value}')
        if self.ignore_within_m >= self.stop_distance_m:
            raise ValueError('ignore_within_m must be smaller than stop_distance_m')


@dataclass(frozen=True)
class Command:
    """A speed command, and why it differs from the one asked for."""

    linear_mps: float  # forward, positive ahead
    angular_rps: float  # counter-clockwise
    reason: str = ''  # empty when the command passes unchanged

    @property
    def moving(self):
        return self.linear_mps != 0 or self.angular_rps != 0


NO_COMMAND = 'no command'
NO_SCAN = 'no scan'
OVER_LIMIT = 'over the speed limit'


def nearest_in_strip(ranges, angle_min, angle_increment, range_min, range_max, config):
    """Return how near (m) the nearest point is on the strip ahead and behind the LiDAR."""
    ahead = behind = math.inf
    for index, distance in enumerate(ranges):
        if not math.isfinite(distance) or distance < max(range_min, config.ignore_within_m) \
                or distance > range_max:
            continue
        angle = angle_min + angle_increment * index
        x, y = distance * math.cos(angle), distance * math.sin(angle)
        if abs(y) > config.half_width_m:
            continue
        if x > 0:
            ahead = min(ahead, x)
        else:
            behind = min(behind, -x)
    return ahead, behind


class DriveGuard:
    """Takes speed commands and scans, and says what may reach the wheels."""

    def __init__(self, config=None):
        self._config = config or GuardConfig()
        self._command = None  # (time, linear, angular) of the last command
        self._scan = None  # (time, nearest ahead, nearest behind) of the last scan

    def take_command(self, now_s, linear_mps, angular_rps):
        """Take a speed command; raise ValueError on a value that is not a number."""
        if not (math.isfinite(linear_mps) and math.isfinite(angular_rps)):
            self._command = None
            raise ValueError('the speed command is not a number')
        self._command = (now_s, linear_mps, angular_rps)

    def take_scan(self, now_s, ranges, angle_min, angle_increment, range_min, range_max):
        """Take a LiDAR scan; raise ValueError when its angles are not usable."""
        if not (math.isfinite(angle_min) and math.isfinite(angle_increment)) \
                or angle_increment == 0:
            raise ValueError('the scan angles are not usable')
        ahead, behind = nearest_in_strip(ranges, angle_min, angle_increment, range_min,
                                         range_max, self._config)
        self._scan = (now_s, ahead, behind)

    def command(self, now_s):
        """Return the command that may reach the wheels now."""
        config = self._config
        if self._command is None or now_s - self._command[0] > config.command_timeout_s:
            return Command(0.0, 0.0, NO_COMMAND)
        _, linear, angular = self._command
        if self._scan is None or now_s - self._scan[0] > config.scan_timeout_s:
            return Command(0.0, 0.0, NO_SCAN)
        reasons = []
        capped_linear = max(-config.max_linear_mps, min(config.max_linear_mps, linear))
        capped_angular = max(-config.max_angular_rps, min(config.max_angular_rps, angular))
        if (capped_linear, capped_angular) != (linear, angular):
            reasons.append(OVER_LIMIT)
        _, ahead, behind = self._scan
        if capped_linear > 0 and ahead <= config.stop_distance_m:
            capped_linear = 0.0
            reasons.append(f'something {ahead:.2f} m ahead')
        elif capped_linear < 0 and behind <= config.stop_distance_m:
            capped_linear = 0.0
            reasons.append(f'something {behind:.2f} m behind')
        return Command(capped_linear, capped_angular, ', '.join(reasons))
