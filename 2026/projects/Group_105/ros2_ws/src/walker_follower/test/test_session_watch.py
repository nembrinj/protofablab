"""Checks of when the follower takes the session as running, and when it ends itself."""

import math

import pytest
from walker_follower.session_watch import SessionWatch

TIMEOUT_S = 3.0
END_AFTER_S = 60.0
PERIOD_S = 0.2  # the session says that it runs five times a second


def watch(start_s=100.0):
    return SessionWatch(TIMEOUT_S, END_AFTER_S, start_s)


def say_running(session, from_s, to_s):
    """Say that the session runs, every PERIOD_S from from_s to to_s."""
    for tick in range(round((to_s - from_s) / PERIOD_S) + 1):
        session.heard(True, from_s + tick * PERIOD_S)


def test_does_not_run_before_the_session_says_so():
    session = watch()
    assert not session.runs(100.0)
    assert not session.runs(130.0)


def test_runs_while_the_session_says_so():
    session = watch()
    say_running(session, 101.0, 140.0)
    assert session.runs(140.0)
    assert not session.gone(140.0)


def test_rides_over_a_short_pause_of_the_wifi():
    session = watch()
    say_running(session, 101.0, 110.0)
    assert session.runs(110.0 + TIMEOUT_S)
    assert not session.runs(110.0 + TIMEOUT_S + 0.1)


def test_stops_at_once_when_the_session_ends():
    session = watch()
    say_running(session, 101.0, 110.0)
    session.heard(False, 110.1)
    assert not session.runs(110.1)


def test_runs_again_once_the_session_says_so_again():
    session = watch()
    say_running(session, 101.0, 110.0)
    session.heard(False, 110.1)
    session.heard(True, 150.0)
    assert session.runs(150.0)


def test_ends_a_minute_after_the_session_last_ran():
    # The demo at its end could not reach the robot: the last word was from
    # the running session, or that it ends; the minute counts from when it ran.
    for last_word in (True, False):
        session = watch()
        say_running(session, 101.0, 200.0)
        session.heard(last_word, 200.1)
        assert not session.gone(200.0 + END_AFTER_S)
        assert session.gone(200.0 + END_AFTER_S + 0.2)


def test_ends_a_minute_after_the_start_when_no_session_comes():
    session = watch(start_s=100.0)
    assert not session.gone(100.0 + END_AFTER_S)
    assert session.gone(100.0 + END_AFTER_S + 0.1)
    assert session.silent_s(100.0 + END_AFTER_S + 0.1) == pytest.approx(END_AFTER_S + 0.1)


def test_a_session_that_only_says_it_does_not_run_does_not_keep_it():
    session = watch(start_s=100.0)
    for tick in range(400):
        session.heard(False, 100.0 + tick * PERIOD_S)
    assert session.gone(100.0 + END_AFTER_S + 0.1)


def test_a_long_demo_does_not_end_it():
    session = watch()
    say_running(session, 101.0, 101.0 + 30 * 60)
    assert not session.gone(101.0 + 30 * 60 + TIMEOUT_S)


@pytest.mark.parametrize('timeout_s, end_after_s', [
    (0.0, 60.0), (-3.0, 60.0), (math.nan, 60.0), (math.inf, 60.0),
    (3.0, 0.0), (3.0, math.nan), (3.0, math.inf),
    (3.0, 3.0), (3.0, 2.0),  # it would end before it notices that the session stopped
])
def test_wrong_settings_are_refused(timeout_s, end_after_s):
    with pytest.raises(ValueError):
        SessionWatch(timeout_s, end_after_s, 0.0)
