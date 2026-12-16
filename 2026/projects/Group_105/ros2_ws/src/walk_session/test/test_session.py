"""Checks of the session logic on made-up tracker messages."""

import math

import pytest
from walk_session.session import Seen, SessionConfig, WalkSession

PERIOD_S = 0.11  # the tracker sends one message per scan, about 9 per second
STEPS_PER_S = 1.8


class Walker:
    """Sends what the tracker would say about one person, one message per scan."""

    def __init__(self, position_m=0.0, config=None, followed=False):
        self.session = WalkSession(config)
        # The robot drives beside them: from the robot, they stay where they are.
        self.followed = followed
        self.time_s = 0.0
        self.position_m = position_m
        self.steps = 0.0
        self.updates = []

    def walk(self, speed_mps, duration_s, steps_per_s=STEPS_PER_S):
        for _ in range(round(duration_s / PERIOD_S)):
            if not self.followed:
                self.position_m += speed_mps * PERIOD_S
            self.steps += steps_per_s * PERIOD_S
            self.send(1, speed_mps)

    def stand(self, duration_s):
        self.walk(0.0, duration_s, steps_per_s=0.0)

    def away(self, duration_s, people=0):
        for _ in range(round(duration_s / PERIOD_S)):
            self.send(people, math.nan)

    def send(self, people, speed_mps):
        self.time_s += PERIOD_S
        position_m = self.position_m if people == 1 else math.nan
        self.updates.append(self.session.update(
            Seen(self.time_s, people, position_m, speed_mps, math.floor(self.steps),
                 self.followed)))

    @property
    def walks(self):
        return [update.ended for update in self.updates if update.ended]

    @property
    def stops(self):
        return [index for index, update in enumerate(self.updates) if update.stopped]


def test_a_walk_through_the_zone():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 5.5)
    walker.away(3.0)
    [walk] = walker.walks
    assert walk.number == 1
    assert walk.measured
    assert walk.duration_s == pytest.approx(5.5, abs=0.2)
    assert walk.steps == pytest.approx(STEPS_PER_S * 5.5, abs=1)
    assert walk.cadence_spm == pytest.approx(STEPS_PER_S * 60, rel=0.1)
    assert walk.speed_mps == pytest.approx(0.8, abs=0.05)
    assert walk.stops == 0


def test_the_walk_starts_after_moving_one_way_for_a_while():
    walker = Walker()
    walker.walk(0.8, 0.8)
    assert not any(update.started for update in walker.updates)
    walker.walk(0.8, 0.4)
    assert [update.started for update in walker.updates if update.started] == [1]


def test_a_short_movement_is_not_a_walk():
    walker = Walker()
    walker.walk(0.8, 0.5)
    walker.stand(3.0)
    walker.away(3.0)
    assert walker.walks == []
    assert walker.session.walks == 0


def test_turning_ends_the_walk_and_starts_the_next():
    walker = Walker(position_m=-0.2)
    walker.walk(0.8, 3.0)
    walker.walk(-0.8, 5.5)
    walker.away(3.0)
    first, second = walker.walks
    assert (first.number, second.number) == (1, 2)
    # The walks meet where the walker turned.
    assert first.distance_m == pytest.approx(2.4, abs=0.15)
    assert second.distance_m == pytest.approx(-4.4, abs=0.15)
    assert first.duration_s == pytest.approx(3.0, abs=0.2)
    assert first.measured and second.measured
    assert first.steps + second.steps == pytest.approx(STEPS_PER_S * 8.5, abs=1)


def test_turning_on_the_spot_is_not_walking_time():
    walker = Walker(position_m=-0.2)
    walker.walk(0.8, 3.0)
    walker.stand(1.0)
    walker.walk(-0.8, 5.5)
    walker.away(3.0)
    first, second = walker.walks
    assert first.moving_s == pytest.approx(3.0, abs=0.2)
    assert second.duration_s == pytest.approx(6.5, abs=0.2)
    assert second.moving_s == pytest.approx(5.5, abs=0.2)
    assert second.cadence_spm == pytest.approx(STEPS_PER_S * 60, rel=0.1)
    assert second.speed_mps == pytest.approx(0.8, abs=0.05)
    assert first.stops == second.stops == 0


def test_a_stop_is_noticed_once_and_left_out_of_the_walking_time():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.0)
    stand_from = len(walker.updates)
    walker.stand(5.0)
    walker.walk(0.8, 3.5)
    walker.away(3.0)
    [stop] = walker.stops
    assert (stop - stand_from) * PERIOD_S == pytest.approx(3.0, abs=0.2)
    [walk] = walker.walks
    assert walk.stops == 1
    assert walk.duration_s == pytest.approx(10.5, abs=0.2)
    assert walk.moving_s == pytest.approx(5.5, abs=0.2)
    assert walk.cadence_spm == pytest.approx(STEPS_PER_S * 60, rel=0.1)
    assert walk.speed_mps == pytest.approx(0.8, abs=0.05)


def test_the_walk_in_progress_so_far():
    walker = Walker(position_m=-2.2)
    assert walker.session.progress is None
    walker.walk(0.8, 2.0)
    progress = walker.session.progress
    assert progress.number == 1
    assert progress.steps == pytest.approx(STEPS_PER_S * 2.0, abs=1)
    assert (progress.stops, progress.stopped) == (0, False)
    walker.stand(4.0)
    assert (walker.session.progress.stops, walker.session.progress.stopped) == (1, True)
    walker.walk(0.8, 1.0)
    assert (walker.session.progress.stops, walker.session.progress.stopped) == (1, False)
    walker.away(3.0)
    assert walker.session.progress is None


def test_a_short_pause_is_not_a_stop():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.0)
    walker.stand(2.0)
    walker.walk(0.8, 3.5)
    walker.away(3.0)
    assert walker.stops == []
    assert walker.walks[0].stops == 0


def test_slow_steps_are_not_a_stop():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.0)
    walker.walk(0.1, 5.0)
    assert walker.stops == []


def test_a_second_person_marks_the_walk_not_measured():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.5)
    walker.away(0.5, people=2)
    walker.walk(0.8, 3.0)
    walker.away(3.0)
    [walk] = walker.walks
    assert not walk.measured


def test_a_walker_lost_in_the_middle_is_not_measured():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.5)
    walker.away(3.0)
    [walk] = walker.walks
    assert not walk.measured
    assert walk.duration_s == pytest.approx(2.5, abs=0.2)


def test_a_short_loss_does_not_end_the_walk():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.5)
    walker.away(1.0)
    walker.walk(0.8, 3.0)
    walker.away(3.0)
    [walk] = walker.walks
    assert walk.measured


# The robot drives at most 0.22 m/s, so the walker walks slowly beside it.
def test_a_slow_walk_is_a_walk_only_beside_the_driving_robot():
    parked = Walker(position_m=-1.0)
    parked.walk(0.15, 10.0)
    parked.walk(-0.15, 3.0)
    assert parked.walks == []
    followed = Walker(position_m=0.3, followed=True)
    followed.walk(0.15, 10.0)
    followed.walk(-0.15, 3.0)
    [walk] = followed.walks
    assert walk.measured
    assert walk.speed_mps == pytest.approx(0.15, abs=0.01)


def test_a_stop_beside_the_driving_robot():
    walker = Walker(position_m=0.3, followed=True)
    walker.walk(0.15, 5.0)
    stand_from = len(walker.updates)
    for index in range(round(5.0 / PERIOD_S)):
        walker.send(1, 0.03 if index % 2 else -0.03)  # standing: the speed shakes a little
    walker.walk(0.15, 5.0)
    walker.walk(-0.15, 3.0)
    [stop] = walker.stops
    assert (stop - stand_from) * PERIOD_S == pytest.approx(3.0, abs=0.2)
    [walk] = walker.walks
    assert walk.stops == 1
    assert walk.moving_s == pytest.approx(10.0, abs=0.3)


def test_walks_there_and_back_beside_the_driving_robot():
    walker = Walker(position_m=0.3, followed=True)
    walker.walk(-0.15, 20.0)
    walker.stand(2.0)
    walker.walk(0.15, 20.0)
    walker.stand(2.0)
    walker.walk(-0.15, 3.0)
    there, back = walker.walks
    assert there.measured and back.measured
    assert there.distance_m == pytest.approx(-3.0, abs=0.1)
    assert back.distance_m == pytest.approx(3.0, abs=0.1)
    assert there.speed_mps == pytest.approx(0.15, abs=0.01)
    assert back.speed_mps == pytest.approx(0.15, abs=0.01)


def test_unseen_for_a_moment_beside_the_driving_robot():
    walker = Walker(position_m=0.3, followed=True)
    walker.walk(-0.15, 10.0)
    walker.away(0.5)
    walker.walk(-0.15, 10.0)
    walker.walk(0.15, 3.0)
    [walk] = walker.walks
    assert walk.measured
    assert walk.distance_m == pytest.approx(-3.0, abs=0.15)


def test_speed_not_known_yet_beside_the_driving_robot():
    walker = Walker(position_m=0.3, followed=True)
    for _ in range(3):
        walker.send(1, math.nan)
    walker.walk(-0.15, 10.0)
    walker.walk(0.15, 3.0)
    [walk] = walker.walks
    assert walk.distance_m == pytest.approx(-1.5, abs=0.1)


def test_a_followed_walker_who_is_lost_is_not_measured():
    # However far they are from the robot: it has no zone to leave while it drives.
    walker = Walker(position_m=2.2, followed=True)
    walker.walk(-0.15, 10.0)
    walker.away(1.0)
    walker.followed = False  # the tracker gave up
    walker.away(2.0)
    [walk] = walker.walks
    assert not walk.measured
    assert walk.distance_m == pytest.approx(-1.5, abs=0.1)


def test_found_again_from_the_parked_robot_is_not_measured():
    walker = Walker(position_m=0.3, followed=True)
    walker.walk(-0.15, 10.0)
    walker.followed = False
    walker.walk(-0.15, 10.0)
    walker.walk(0.4, 3.0)  # from the parked robot, the parked speeds count
    [walk] = walker.walks
    assert not walk.measured


def test_losing_one_walk_does_not_mark_the_next():
    walker = Walker(position_m=0.3, followed=True)
    walker.walk(-0.15, 10.0)
    walker.followed = False
    walker.away(4.0)
    walker.followed = True
    walker.walk(-0.15, 10.0)
    walker.walk(0.15, 3.0)
    lost, found = walker.walks
    assert not lost.measured
    assert found.measured
    assert found.distance_m == pytest.approx(-1.5, abs=0.1)


def test_steps_go_on_when_the_tracker_counts_again_from_zero():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.5)
    walker.steps = 0.0  # the tracker learned the empty room again
    walker.walk(0.8, 3.0)
    walker.away(3.0)
    [walk] = walker.walks
    assert walk.steps == pytest.approx(STEPS_PER_S * 5.5, abs=2)


def test_time_going_back_is_rejected():
    session = WalkSession()
    session.update(Seen(10.0, 0, math.nan, math.nan, 0))
    with pytest.raises(ValueError):
        session.update(Seen(9.0, 0, math.nan, math.nan, 0))
    with pytest.raises(ValueError):
        session.update(Seen(math.nan, 0, math.nan, math.nan, 0))


def test_forget_walk_drops_the_walk_in_progress():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.5)
    assert walker.session.walk_in_progress == 1
    walker.session.forget_walk()
    assert walker.session.walk_in_progress == 0
    walker.away(3.0)
    assert walker.walks == []


def test_the_session_ending_ends_the_walk_in_progress():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 3.0)
    walk = walker.session.finish()
    assert walk.number == 1
    assert walk.measured
    assert walk.duration_s == pytest.approx(3.0, abs=0.2)
    assert walk.steps == pytest.approx(STEPS_PER_S * 3.0, abs=1)
    assert walk.speed_mps == pytest.approx(0.8, abs=0.05)
    assert walker.session.walk_in_progress == 0
    assert walker.session.finish() is None


def test_standing_until_the_session_ends_is_not_a_stop():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 3.0)
    walker.stand(5.0)
    assert len(walker.stops) == 1  # the cue was said all the same
    walk = walker.session.finish()
    assert walk.stops == 0
    assert walk.duration_s == pytest.approx(3.0, abs=0.2)


def test_a_stop_before_the_session_ends_still_counts():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.0)
    walker.stand(5.0)
    walker.walk(0.8, 1.0)
    walk = walker.session.finish()
    assert walk.stops == 1
    assert walk.moving_s == pytest.approx(3.0, abs=0.2)


def test_the_way_back_beside_the_driving_robot_when_the_session_ends():
    walker = Walker(position_m=0.3, followed=True)
    walker.walk(-0.15, 10.0)
    walker.stand(2.0)
    walker.walk(0.15, 10.0)
    walker.stand(6.0)
    [there] = walker.walks
    back = walker.session.finish()
    assert there.measured and back.measured
    assert back.number == 2
    assert back.distance_m == pytest.approx(1.5, abs=0.1)
    assert back.stops == 0


def test_a_walk_not_measured_stays_so_when_the_session_ends():
    walker = Walker(position_m=-2.2)
    walker.walk(0.8, 2.0)
    walker.away(0.5, people=2)
    walker.walk(0.8, 1.0)
    assert not walker.session.finish().measured


def test_a_walk_that_has_only_just_started_is_not_sent_when_the_session_ends():
    walker = Walker()
    while not walker.session.walk_in_progress:
        walker.walk(0.8, PERIOD_S)
    assert walker.session.finish() is None
    assert walker.session.walk_in_progress == 0


@pytest.mark.parametrize('settings', [
    {'stop_s': 0.0},
    {'lost_s': math.nan},
    {'walk_speed_mps': -0.3},
    {'stop_speed_mps': 0.5, 'walk_speed_mps': 0.3},
    {'following_stop_speed_mps': 0.2, 'following_walk_speed_mps': 0.1},
])
def test_bad_settings_are_rejected(settings):
    with pytest.raises(ValueError):
        SessionConfig(**settings)
