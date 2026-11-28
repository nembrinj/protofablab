"""Checks of the drive guard on made-up commands and scans."""

import math

from drive_guard.guard import DriveGuard, GuardConfig, NO_COMMAND, NO_SCAN, OVER_LIMIT
import pytest

BEAMS = 240  # like the robot's LDS-02
RANGE_MIN = 0.16
RANGE_MAX = 8.0


def scan_with(points=()):
    """Return ranges seeing nothing but the given (x, y) points, one beam each."""
    ranges = [math.inf] * BEAMS
    for x, y in points:
        angle = math.atan2(y, x) % (2 * math.pi)
        ranges[round(angle / (2 * math.pi / BEAMS)) % BEAMS] = math.hypot(x, y)
    return ranges


def guard_with(points=(), now_s=0.0, config=None):
    guard = DriveGuard(config)
    guard.take_scan(now_s, scan_with(points), 0.0, 2 * math.pi / BEAMS, RANGE_MIN, RANGE_MAX)
    return guard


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
    guard.take_command(0.0, -0.5, 0.0)
    assert guard.command(0.0).linear_mps == -0.22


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
    assert 'ahead' in command.reason
    guard.take_command(0.0, -0.15, 0.0)
    assert guard.command(0.0).linear_mps == -0.15


def test_stops_before_something_behind_when_driving_backward():
    guard = guard_with([(-0.3, -0.05)])
    guard.take_command(0.0, -0.15, 0.0)
    command = guard.command(0.0)
    assert command.linear_mps == 0.0
    assert 'behind' in command.reason
    guard.take_command(0.0, 0.15, 0.0)
    assert guard.command(0.0).linear_mps == 0.15


@pytest.mark.parametrize('point', [
    (0.5, 0.0),  # ahead, further than the stop distance
    (0.2, 1.2),  # the walker, beside the robot
    (0.3, 0.2),  # beside the strip the robot drives on
    (0.08, 0.0),  # the robot itself
])
def test_drives_on_past_what_is_not_in_the_way(point):
    guard = guard_with([point])
    guard.take_command(0.0, 0.15, 0.0)
    assert guard.command(0.0).linear_mps == 0.15


def test_readings_below_the_lidar_minimum_are_not_obstacles():
    guard = DriveGuard()
    ranges = scan_with()
    ranges[0] = 0.0  # the LDS-02 reports 0 when it measures nothing
    guard.take_scan(0.0, ranges, 0.0, 2 * math.pi / BEAMS, RANGE_MIN, RANGE_MAX)
    guard.take_command(0.0, 0.15, 0.0)
    assert guard.command(0.0).linear_mps == 0.15


def test_the_obstacle_stop_ends_when_the_way_is_clear():
    guard = guard_with([(0.3, 0.0)])
    guard.take_command(0.0, 0.15, 0.0)
    assert guard.command(0.0).linear_mps == 0.0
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
