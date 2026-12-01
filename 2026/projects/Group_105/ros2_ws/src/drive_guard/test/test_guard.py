"""Checks of the drive guard on made-up commands and scans."""

import math

from drive_guard.guard import (AHEAD, BEHIND, BLIND_AHEAD, BLIND_BEHIND, DriveGuard,
                               GuardConfig, NO_COMMAND, NO_SCAN, OVER_LIMIT)
import pytest

BEAMS = 240  # like the robot's LDS-02
RANGE_MIN = 0.0  # what the driver of the LDS-02 sends, although it measures nothing so near
RANGE_MAX = 100.0
FAR = 5.0


def scan_with(points=()):
    """Return ranges of a room with walls far away and the given (x, y) points, one beam each."""
    ranges = [FAR] * BEAMS
    for x, y in points:
        angle = math.atan2(y, x) % (2 * math.pi)
        ranges[round(angle / (2 * math.pi / BEAMS)) % BEAMS] = math.hypot(x, y)
    return ranges


def guard_seeing(ranges, angle_min=0.0):
    guard = DriveGuard()
    guard.take_scan(0.0, ranges, angle_min, 2 * math.pi / BEAMS, RANGE_MIN, RANGE_MAX)
    return guard


def guard_with(points=()):
    return guard_seeing(scan_with(points))


def allowed(guard, linear_mps):
    """Return what is left of a forward or backward command."""
    guard.take_command(0.0, linear_mps, 0.0)
    return guard.command(0.0).linear_mps


def test_a_command_passes_unchanged():
    guard = guard_with()
    guard.take_command(0.0, 0.15, 0.2)
    command = guard.command(0.1)
    assert (command.linear_mps, command.angular_rps) == (0.15, 0.2)
    assert command.reason == ''


def test_speeds_are_capped():
    guard = guard_with()
    guard.take_command(0.0, 0.5, -3.0)
    command = guard.command(0.0)
    assert (command.linear_mps, command.angular_rps) == (0.22, -1.0)
    assert command.reason == OVER_LIMIT
    assert allowed(guard, -0.5) == -0.22
    guard.take_command(0.0, 0.0, 3.0)
    assert guard.command(0.0).angular_rps == 1.0


def test_stops_when_the_commands_stop():
    guard = guard_with()
    guard.take_command(0.0, 0.15, 0.0)
    guard.take_scan(0.4, scan_with(), 0.0, 2 * math.pi / BEAMS, RANGE_MIN, RANGE_MAX)
    assert guard.command(0.45).linear_mps == 0.15
    command = guard.command(0.55)
    assert (command.linear_mps, command.angular_rps) == (0.0, 0.0)
    assert command.reason == NO_COMMAND


def test_stops_without_a_command_yet():
    command = guard_with().command(0.0)
    assert not command.moving
    assert command.reason == NO_COMMAND


def test_stops_when_the_scans_stop():
    guard = guard_with()
    guard.take_command(0.6, 0.15, 0.3)
    command = guard.command(0.6)
    assert not command.moving
    assert command.reason == NO_SCAN


def test_does_not_drive_before_the_first_scan():
    guard = DriveGuard()
    guard.take_command(0.0, 0.1, 0.0)
    assert guard.command(0.0).reason == NO_SCAN


def test_stops_before_something_ahead_but_can_back_away_and_turn():
    guard = guard_with([(0.3, 0.05)])
    guard.take_command(0.0, 0.15, 0.4)
    command = guard.command(0.0)
    assert (command.linear_mps, command.angular_rps) == (0.0, 0.4)
    assert command.reason == AHEAD
    assert command.nearest_m == pytest.approx(0.3, abs=0.01)
    assert allowed(guard, -0.15) == -0.15


def test_stops_before_something_behind_when_driving_backward():
    guard = guard_with([(-0.3, -0.05)])
    guard.take_command(0.0, -0.15, 0.0)
    command = guard.command(0.0)
    assert command.linear_mps == 0.0
    assert command.reason == BEHIND
    assert allowed(guard, 0.15) == 0.15


@pytest.mark.parametrize('point', [
    (0.5, 0.0),  # ahead, further than the stop distance
    (0.2, 1.2),  # the walker, beside the robot
    (0.37, 0.0),  # ahead, just further than that
    (0.3, 0.2),  # beside the strip the robot drives on
    (0.08, 0.0),  # the robot itself
])
def test_drives_on_past_what_is_not_in_the_way(point):
    assert allowed(guard_with([point]), 0.15) == 0.15


@pytest.mark.parametrize('x, y', [(0.34, 0.0), (0.3, 0.14), (0.3, -0.14), (0.17, 0.0)])
def test_stops_anywhere_in_the_strip(x, y):
    assert allowed(guard_with([(x, y)]), 0.15) == 0.0
    assert allowed(guard_with([(-x, y)]), -0.15) == 0.0


def test_a_scan_may_start_in_any_direction():
    ranges = [FAR] * BEAMS
    ranges[BEAMS // 2] = 0.3  # straight ahead, in a scan that starts straight behind
    guard = guard_seeing(ranges, angle_min=-math.pi)
    assert allowed(guard, 0.15) == 0.0
    assert allowed(guard, -0.15) == -0.15


@pytest.mark.parametrize('nothing', [math.nan, math.inf, 0.0])
def test_something_too_near_for_the_lidar_still_stops_the_robot(nothing):
    # As in the recording of 2026-11-27: 0.33 m, 0.19 m, 0.16 m, then no readings.
    ranges = scan_with()
    ranges[:20] = ranges[-20:] = [nothing] * 20
    guard = guard_seeing(ranges)
    guard.take_command(0.0, 0.15, 0.3)
    command = guard.command(0.0)
    assert (command.linear_mps, command.angular_rps) == (0.0, 0.3)
    assert command.reason == BLIND_AHEAD
    assert allowed(guard, -0.15) == -0.15


def test_something_too_near_behind_stops_it_driving_backward():
    ranges = scan_with()
    ranges[100:140] = [math.nan] * 40
    guard = guard_seeing(ranges)
    guard.take_command(0.0, -0.15, 0.0)
    assert guard.command(0.0).reason == BLIND_BEHIND
    assert allowed(guard, 0.15) == 0.15


@pytest.mark.parametrize('ranges', [[], *([value] * BEAMS for value in (
    math.nan, math.inf, 0.0, 2 * RANGE_MAX))])
def test_a_scan_without_points_does_not_let_it_drive(ranges):
    guard = guard_seeing(ranges)
    assert allowed(guard, 0.15) == 0.0
    assert allowed(guard, -0.15) == 0.0


def scan_with_legs(legs, radius_m=0.05, blind_m=0.16):
    """Return ranges of a room with round legs at (x, y); nothing from nearer than blind_m."""
    ranges = []
    for beam in range(BEAMS):
        angle = beam * 2 * math.pi / BEAMS
        distance = FAR
        for x, y in legs:
            along = x * math.cos(angle) + y * math.sin(angle)
            beside = abs(y * math.cos(angle) - x * math.sin(angle))
            if along > 0 and beside < radius_m:
                distance = min(distance, along - math.sqrt(radius_m ** 2 - beside ** 2))
        ranges.append(distance if distance >= blind_m else math.nan)
    return ranges


@pytest.mark.parametrize('distance_m', [0.3, 0.25, 0.2, 0.15, 0.12, 0.1])
@pytest.mark.parametrize('legs', [(0.0,), (0.08, -0.08), (0.1, -0.1), (0.11,)])
def test_legs_in_the_way_stop_it_however_near(distance_m, legs):
    # One leg, feet on both sides of the robot's line, or one foot beside it.
    for way in (1, -1):
        guard = guard_seeing(scan_with_legs([(way * distance_m, y) for y in legs]))
        assert allowed(guard, way * 0.15) == 0.0


def test_a_leg_beside_the_robot_does_not_stop_it():
    assert allowed(guard_seeing(scan_with_legs([(0.0, 1.3), (0.2, 1.2)])), 0.15) == 0.15


def test_a_gap_as_wide_as_in_the_recordings_does_not_stop_it():
    ranges = scan_with()
    ranges[:16] = [math.nan] * 16  # 25 degrees
    assert allowed(guard_seeing(ranges), 0.15) == 0.15


def test_some_missing_readings_do_not_stop_it():
    # About one reading in seven is missing in our recordings.
    ranges = scan_with()
    ranges[::3] = [math.nan] * len(ranges[::3])
    assert allowed(guard_seeing(ranges), 0.15) == 0.15


def test_the_obstacle_stop_ends_when_the_way_is_clear():
    guard = guard_with([(0.3, 0.0)])
    assert allowed(guard, 0.15) == 0.0
    guard.take_scan(0.1, scan_with(), 0.0, 2 * math.pi / BEAMS, RANGE_MIN, RANGE_MAX)
    guard.take_command(0.1, 0.15, 0.0)
    assert guard.command(0.1).linear_mps == 0.15


def test_a_command_that_is_not_a_number_stops_the_robot():
    guard = guard_with()
    guard.take_command(0.0, 0.15, 0.0)
    with pytest.raises(ValueError):
        guard.take_command(0.1, math.nan, 0.0)
    assert guard.command(0.1).reason == NO_COMMAND


def test_a_scan_with_unusable_angles_is_refused():
    with pytest.raises(ValueError):
        DriveGuard().take_scan(0.0, scan_with(), 0.0, 0.0, RANGE_MIN, RANGE_MAX)


@pytest.mark.parametrize('settings', [
    {'command_timeout_s': 0.0},
    {'max_linear_mps': math.nan},
    {'stop_distance_m': -0.1},
    {'ignore_within_m': 0.4, 'stop_distance_m': 0.35},
])
def test_wrong_settings_are_refused(settings):
    with pytest.raises(ValueError):
        GuardConfig(**settings)
