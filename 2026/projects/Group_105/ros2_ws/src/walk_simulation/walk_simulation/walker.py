"""
Where the simulated walker and their feet are at each moment of a scenario.

A scenario is a list of legs: walk to a place at a speed, or wait. The feet
follow from how far the walker has come along the path: one foot stands
while the other swings from one step length behind it to one ahead of it,
and the body is the middle between the feet. So the feet close up and spread
out as in a real walk, and stand still when the walker does.

This module has no ROS imports, so it can be tested without ROS.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Leg:
    """One part of a scenario, from start to end; lengths in metres, times in seconds."""

    name: str
    start: tuple
    end: tuple
    duration_s: float


@dataclass(frozen=True)
class WalkerState:
    """The walker at one moment, in the world frame."""

    leg: str
    x_m: float  # the path runs along x
    y_m: float
    vx_mps: float
    vy_mps: float
    done: bool


def feet(x_m, step_length_m):
    """Return where the two feet are along the path when the body is at x_m."""
    steps = x_m / step_length_m
    whole = math.floor(steps)
    standing = (whole + 0.5) * step_length_m
    swinging = standing + (2 * (steps - whole) - 1) * step_length_m
    # The feet take turns, so each one swings on every second step.
    return (standing, swinging) if whole % 2 == 0 else (swinging, standing)


class Scenario:
    """The walker's legs, one after the other."""

    def __init__(self, start, legs):
        self._legs = []
        place = _place(start, 'start')
        names = set()
        for number, leg in enumerate(legs, 1):
            name = str(leg.get('name', '')).strip()
            if not name or name in names:
                raise ValueError(f'leg {number} needs a name of its own, got {name!r}')
            names.add(name)
            if ('to' in leg) == ('wait_s' in leg):
                raise ValueError(f'leg {name!r} needs either to and speed_mps, or wait_s')
            if 'to' in leg:
                end = _place(leg['to'], name)
                distance = math.dist(place, end)
                if distance == 0:
                    raise ValueError(f'leg {name!r} ends where it starts; use wait_s')
                duration = distance / _positive(leg.get('speed_mps'), f'{name}: speed_mps')
            else:
                end = place
                duration = _positive(leg['wait_s'], f'{name}: wait_s')
            self._legs.append(Leg(name, place, end, duration))
            place = end
        if not self._legs:
            raise ValueError('the scenario has no legs')

    @property
    def duration_s(self):
        return sum(leg.duration_s for leg in self._legs)

    @property
    def start(self):
        return self._legs[0].start

    def at(self, time_s):
        """Return the walker's state time_s after the start of the scenario."""
        begin = 0.0
        for leg in self._legs:
            if time_s < begin + leg.duration_s:
                share = max(0.0, time_s - begin) / leg.duration_s
                move = [end - start for start, end in zip(leg.start, leg.end)]
                return WalkerState(leg.name,
                                   leg.start[0] + share * move[0], leg.start[1] + share * move[1],
                                   move[0] / leg.duration_s, move[1] / leg.duration_s, False)
            begin += leg.duration_s
        last = self._legs[-1]
        return WalkerState(last.name, *last.end, 0.0, 0.0, True)


def _place(value, name):
    try:
        x, y = (float(part) for part in value)
    except (TypeError, ValueError):
        raise ValueError(f'{name}: a place is [x, y] in metres, got {value!r}') from None
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError(f'{name}: a place is [x, y] in metres, got {value!r}')
    return x, y


def _positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value) or value <= 0:
        raise ValueError(f'{name} must be a positive number, got {value!r}')
    return float(value)
