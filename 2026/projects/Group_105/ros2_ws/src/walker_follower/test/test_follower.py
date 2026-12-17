"""
Checks of the follower on made-up tracker messages.

A simple model of the robot and the walker on the path: the robot drives and
turns at the speeds it is asked for, at once, the tracker sees the walker
exactly, and the odometry the robot's heading. The robot can be made to turn
by itself while it drives, as the real one did. They show that the logic
works, not how well it drives the real robot.
"""

import math

import pytest
from walker_follower.follower import (BESIDE, FollowerConfig, NOT_FOLLOWING, READY, Seen,
                                      UNSEEN, WAITING, WalkerFollower)

PERIOD_S = 0.11  # one tracker message per scan, about 9 per second
LEFT = math.pi / 2  # the path on the robot's left: driving forward goes to negative positions
LEAD_M = FollowerConfig().lead_m
READY_AFTER_S = FollowerConfig().ready_after_s


class Path:
    """
    The robot and the walker along the path, over the floor, and the follower between them.

    By default the walker first stands beside the robot, so that it follows
    when they walk.
    """

    def __init__(self, walker_m=0.0, facing_angle_rad=LEFT, config=None, stand_first=True,
                 heading_rad=0.0, drift_deg_per_m=0.0):
        config = config or FollowerConfig(facing_angle_rad=facing_angle_rad)
        self.follower = WalkerFollower(config)
        self.forward_along = -math.sin(config.facing_angle_rad)
        self.time_s = 0.0
        self.robot_m = 0.0
        self.walker_m = walker_m
        self.path_heading_rad = heading_rad  # the robot starts parallel to the path
        self.heading_rad = heading_rad  # from the odometry
        self.heading_known = True
        self.drift_rad_per_m = math.radians(drift_deg_per_m)  # clockwise, while it drives
        self.side_m = 0.0  # how far the robot has moved off its line, sideways
        self.drives = []
        if stand_first:
            self.walk(0.0, READY_AFTER_S + 0.5)

    def walk(self, speed_mps, duration_s, seen=True, following=True):
        for _ in range(round(duration_s / PERIOD_S)):
            self.time_s += PERIOD_S
            self.walker_m += speed_mps * PERIOD_S
            position = self.walker_m - self.robot_m if seen else math.nan
            drive = self.follower.update(Seen(
                self.time_s, following, 1 if seen else 0, position,
                speed_mps if seen else math.nan,
                self.heading_rad if self.heading_known else math.nan))
            driven_m = drive.speed_mps * PERIOD_S
            self.robot_m += driven_m * self.forward_along * math.cos(self.off_rad)
            self.side_m += driven_m * math.sin(self.off_rad)
            self.heading_rad += drive.turn_rps * PERIOD_S - self.drift_rad_per_m * abs(driven_m)
            self.drives.append(drive)

    @property
    def off_rad(self):
        """How far the robot is turned from the path's direction."""
        return math.remainder(self.heading_rad - self.path_heading_rad, math.tau)

    @property
    def gap_m(self):
        """Where the walker is along the path, from the robot."""
        return self.walker_m - self.robot_m

    @property
    def last(self):
        return self.drives[-1]


def test_stands_still_until_the_walker_walks():
    path = Path()
    path.walk(0.0, 3.0)
    assert all(drive.speed_mps == 0 for drive in path.drives)
    assert path.last.state == READY


def test_waits_while_the_walker_walks_up_to_it_and_follows_once_they_stood_beside_it():
    path = Path(walker_m=2.0, stand_first=False)
    path.walk(-0.6, 3.0)  # walks up to the robot's middle
    assert all(drive.speed_mps == 0 and drive.state == WAITING for drive in path.drives)
    path.walk(0.0, READY_AFTER_S - 0.5)
    assert path.last.state == WAITING
    path.walk(0.0, 1.0)
    assert path.last.state == READY
    path.walk(-0.15, 1.0)
    assert path.last.state == BESIDE and path.last.speed_mps > 0


@pytest.mark.parametrize('walker_m, ready', [(-0.9, True), (0.0, True), (0.9, True),
                                             (-1.2, False), (1.2, False)])
def test_gets_ready_only_for_a_walker_standing_beside_its_middle(walker_m, ready):
    path = Path(walker_m=walker_m, stand_first=False)
    path.walk(0.0, READY_AFTER_S + 0.5)
    assert path.last.state == (READY if ready else WAITING)


def test_a_walker_not_seen_for_a_moment_has_to_stand_beside_it_again_in_full():
    path = Path(stand_first=False)
    path.walk(0.0, READY_AFTER_S - 0.5)
    path.walk(0.0, 0.33, seen=False)
    path.walk(0.0, READY_AFTER_S - 0.5)
    assert path.last.state == WAITING
    path.walk(0.0, 1.0)
    assert path.last.state == READY


def test_keeps_beside_the_walker_a_little_ahead():
    path = Path()
    path.walk(-0.15, 15.0)  # along the robot's front
    assert path.last.state == BESIDE
    assert path.last.speed_mps == pytest.approx(0.15, abs=0.01)
    assert path.gap_m == pytest.approx(LEAD_M, abs=0.05)  # behind the robot


def test_drives_backward_for_a_walker_walking_the_other_way():
    path = Path()
    path.walk(0.15, 15.0)
    assert path.last.speed_mps == pytest.approx(-0.15, abs=0.01)
    assert path.gap_m == pytest.approx(-LEAD_M, abs=0.05)


def test_path_on_the_right():
    path = Path(facing_angle_rad=-math.pi / 2)
    path.walk(0.15, 15.0)  # with the path on the right, positive is ahead of the robot
    assert path.last.speed_mps == pytest.approx(0.15, abs=0.01)
    assert path.gap_m == pytest.approx(-LEAD_M, abs=0.05)


def test_gets_ahead_again_after_the_walker_turns():
    path = Path()
    path.walk(-0.15, 15.0)
    path.walk(0.0, 1.0)
    path.walk(0.15, 5.0)
    assert path.last.speed_mps == pytest.approx(-0.2)  # catching up, at its top speed
    path.walk(0.15, 25.0)
    assert path.last.speed_mps == pytest.approx(-0.15, abs=0.01)
    assert path.gap_m == pytest.approx(-LEAD_M, abs=0.05)


def test_comes_to_a_stop_ahead_of_a_walker_who_stops():
    path = Path()
    path.walk(-0.15, 10.0)
    path.walk(0.0, 15.0)
    assert path.last.speed_mps == pytest.approx(0.0, abs=0.01)
    assert path.gap_m == pytest.approx(LEAD_M, abs=0.05)


def test_never_faster_than_the_limit():
    path = Path()
    path.walk(-0.4, 10.0)
    assert max(abs(drive.speed_mps) for drive in path.drives) == pytest.approx(0.2)
    assert path.gap_m < -2  # the walker is far ahead of the robot


def test_speeds_up_smoothly():
    path = Path()
    path.walk(-0.15, 5.0)
    speeds = [0.0] + [drive.speed_mps for drive in path.drives]
    assert max(abs(b - a) for a, b in zip(speeds, speeds[1:])) <= 0.4 * PERIOD_S + 1e-9


def test_keeps_its_speed_while_the_walker_is_not_seen_for_a_moment():
    path = Path()
    path.walk(-0.15, 10.0)
    speed = path.last.speed_mps
    path.walk(-0.15, 0.33, seen=False)
    assert all(drive.speed_mps == speed for drive in path.drives[-3:])


def test_stops_when_the_walker_is_not_seen_for_longer():
    path = Path()
    path.walk(-0.15, 10.0)
    path.walk(-0.15, 0.66, seen=False)
    assert path.last.speed_mps == 0
    assert path.last.state == UNSEEN


def test_starts_from_standing_when_the_walker_is_seen_again():
    path = Path()
    path.walk(-0.15, 10.0)
    path.walk(-0.15, 0.66, seen=False)
    path.walk(-0.15, 0.11)
    assert 0 < path.last.speed_mps <= 0.4 * PERIOD_S + 1e-9


def test_a_long_gap_between_messages_does_not_allow_a_jump_in_speed():
    path = Path()
    path.walk(-0.15, 10.0)
    path.follower.stop()
    drive = path.follower.update(Seen(path.time_s + 5.0, True, 1, 0.0, -0.15))
    assert 0 < drive.speed_mps <= 0.4 * 0.25 + 1e-9


def test_a_slow_shift_of_a_standing_walker_does_not_start_the_robot():
    path = Path()
    path.walk(-0.09, 3.0)
    assert all(drive.speed_mps == 0 for drive in path.drives)
    assert path.last.state == READY


def test_stops_at_once_when_the_walker_is_lost():
    path = Path()
    path.walk(-0.15, 10.0)
    path.walk(-0.15, 0.11, seen=False, following=False)
    assert path.last.speed_mps == 0
    assert path.last.state == NOT_FOLLOWING


def test_waits_again_for_the_walker_to_stand_beside_it_after_losing_them():
    path = Path()
    path.walk(-0.15, 10.0)
    path.walk(0.0, 0.11, following=False)
    path.walk(-0.15, 3.0)  # found again while walking
    assert path.last.state == WAITING
    assert all(drive.speed_mps == 0 for drive in path.drives[-27:])


def test_does_not_drive_without_the_walker_speed():
    follower = WalkerFollower()
    drive = follower.update(Seen(0.0, True, 1, 1.0, math.nan))
    assert drive == follower.update(Seen(0.1, True, 1, 1.0, math.nan))
    assert drive.speed_mps == 0 and drive.state == WAITING


def test_a_replay_that_starts_again_starts_from_standing():
    path = Path()
    path.walk(-0.15, 10.0)
    drive = path.follower.update(Seen(0.0, True, 1, 0.0, 0.0))
    assert drive.speed_mps == 0 and drive.state == WAITING


def test_after_a_restart_it_waits_for_the_walker_to_stand_beside_it_again():
    # As when the session on the laptop stops while the robot follows.
    path = Path()
    path.walk(-0.15, 10.0)
    path.follower.restart()
    path.walk(-0.15, 3.0)
    assert path.last.state == WAITING
    assert all(drive.speed_mps == 0 for drive in path.drives[-27:])
    path.walk(0.0, READY_AFTER_S + 0.5)
    path.walk(-0.15, 3.0)
    assert path.last.state == BESIDE and path.last.speed_mps != 0


def test_stop_stands_still():
    path = Path()
    path.walk(-0.15, 10.0)
    path.follower.stop()
    path.walk(-0.15, 0.11, seen=False)
    assert path.last.speed_mps == 0


@pytest.mark.parametrize('heading_rad', [0.0, 2.0, math.pi - 0.02])  # also across +-pi
def test_holds_its_heading_against_a_drift(heading_rad):
    path = Path(heading_rad=heading_rad, drift_deg_per_m=4.0)  # as the real robot
    path.walk(-0.15, 30.0)
    # It stays turned by about its tolerance of 1 degree: 8 cm off its line after 4.5 m.
    assert abs(math.degrees(path.off_rad)) < 1.5
    assert abs(path.side_m) < 0.1
    assert path.gap_m == pytest.approx(LEAD_M, abs=0.05)


def test_without_holding_the_heading_it_turns_with_the_drift():
    path = Path(config=FollowerConfig(facing_angle_rad=LEFT, hold_heading=False),
                drift_deg_per_m=4.0)
    path.walk(-0.15, 30.0)
    assert all(drive.turn_rps == 0 for drive in path.drives)
    assert math.degrees(path.off_rad) < -15
    assert abs(path.side_m) > 0.5


def test_turns_back_slowly_after_a_knock():
    path = Path()
    path.walk(-0.15, 5.0)
    path.heading_rad -= math.radians(20)
    path.walk(-0.15, 0.11)
    assert path.last.turn_rps == pytest.approx(0.1)  # its limit, counter-clockwise
    path.walk(-0.15, 10.0)
    assert max(abs(drive.turn_rps) for drive in path.drives) == pytest.approx(0.1)
    assert abs(math.degrees(path.off_rad)) <= 1


def test_sends_no_turn_within_a_degree():
    path = Path()
    path.walk(-0.15, 5.0)
    path.heading_rad -= math.radians(0.9)
    path.walk(-0.15, 3.0)
    assert all(drive.turn_rps == 0 for drive in path.drives)


def test_does_not_turn_before_it_follows():
    path = Path()  # stands, waits for the walker, gets ready
    path.heading_rad += 0.3  # knocked while it waits: the new heading counts
    path.walk(0.0, 1.0)
    path.walk(-0.15, 5.0)
    assert all(drive.turn_rps == 0 for drive in path.drives)


def test_does_not_turn_without_the_odometry():
    path = Path(drift_deg_per_m=4.0)
    path.heading_known = False
    path.walk(-0.15, 10.0)
    assert all(drive.turn_rps == 0 for drive in path.drives)


def test_stops_turning_when_it_stops_for_the_walker_or_loses_them():
    path = Path()
    path.walk(-0.15, 5.0)
    path.heading_rad -= math.radians(20)
    path.walk(-0.15, 0.66, seen=False)
    assert path.last.state == UNSEEN and path.last.turn_rps == 0
    path.walk(-0.15, 0.11, following=False)
    assert path.last.state == NOT_FOLLOWING and path.last.turn_rps == 0


@pytest.mark.parametrize('settings', [
    {'facing_angle_rad': 0.0},  # path in front of the robot
    {'facing_angle_rad': math.pi},  # behind it
    {'facing_angle_rad': math.nan},
    {'facing_angle_rad': LEFT + math.radians(12)},  # not along the robot's side
    {'lead_m': 0.0},
    {'max_speed_mps': -0.1},
    {'unseen_stop_s': math.inf},
    {'start_zone_m': 0.0},
    {'ready_after_s': math.nan},
    {'heading_gain_per_s': 0.0},
    {'max_turn_rps': -0.1},
    {'max_turn_rps': math.inf},
    {'heading_tolerance_rad': -0.01},
])
def test_wrong_settings_are_refused(settings):
    with pytest.raises(ValueError):
        FollowerConfig(**settings)
