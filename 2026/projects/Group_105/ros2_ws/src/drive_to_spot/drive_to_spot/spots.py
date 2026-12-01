"""
Named places on a map, where the robot parks.

This module has no ROS imports, so it can be tested without ROS.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Spot:
    """A place in the map frame: metres, and the heading in radians."""

    x_m: float
    y_m: float
    yaw_rad: float

    def off_by(self, x_m, y_m, yaw_rad):
        """Return how far a pose is from the spot: metres, and radians from 0 to pi."""
        turn = math.remainder(yaw_rad - self.yaw_rad, 2 * math.pi)
        return math.hypot(x_m - self.x_m, y_m - self.y_m), abs(turn)


def read_spots(content):
    """Return the spots in the content of a spots.yaml file; raise ValueError on a bad one."""
    if not isinstance(content, dict) or not content:
        raise ValueError('a spots file is a list of names, each with x_m, y_m and yaw_deg')
    return {str(name): _spot(name, values) for name, values in content.items()}


def find_spot(spots, name):
    """Return the spot with this name; raise ValueError with the known names."""
    if name not in spots:
        raise ValueError(f'no spot {name!r}; known: {", ".join(sorted(spots))}')
    return spots[name]


def _spot(name, values):
    fields = ('x_m', 'y_m', 'yaw_deg')
    if not isinstance(values, dict) or set(values) != set(fields):
        raise ValueError(f'spot {name!r} needs exactly {", ".join(fields)}')
    for field in fields:
        value = values[field]
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value):
            raise ValueError(f'spot {name!r}: {field} must be a number, got {value!r}')
    return Spot(float(values['x_m']), float(values['y_m']), math.radians(values['yaw_deg']))


def yaw_to_quaternion(yaw_rad):
    """Return the z and w of the quaternion that turns by yaw_rad around the vertical."""
    return math.sin(yaw_rad / 2), math.cos(yaw_rad / 2)


def quaternion_to_yaw(z, w):
    """Return the heading of a quaternion that turns around the vertical only."""
    return math.remainder(2 * math.atan2(z, w), 2 * math.pi)
