"""Camera comparison uses source time, movement windows, coverage, and epochs."""

import math

import pytest

from walk_session.camera import CameraFrame, CameraHistory, CameraStep
from walk_session.session import Seen


def history(hidden=(), reverse=False, missing_event=None, **options):
    """Six steps in 6 s, one a second; the legs not seen from hidden[0] to hidden[1] s."""
    camera = CameraHistory(**options)
    frames = [CameraFrame(i / 10, 'run1', not (hidden and hidden[0] <= i / 10 < hidden[1]),
                          'lite', 'ankle_lift_v1') for i in range(61)]
    for frame in reversed(frames) if reverse else frames:
        camera.add_frame(frame)
    for index in range(61):
        camera.add_person(Seen(index / 10, 1, index / 10 * 0.8, 0.8, index // 10))
    for index in range(7):
        if index == missing_event:
            continue
        event = CameraStep(float(index), 'run1', index)
        camera.add_step(event)
        camera.add_step(event)
    return camera


def test_complete_coverage_uses_the_lidar_interval_and_deduplicates_events():
    metrics = history(reverse=True).summarize(0, 6, 6)
    assert metrics.valid
    assert metrics.steps == 6
    assert metrics.coverage == pytest.approx(1)
    assert metrics.cadence_spm == pytest.approx(60)


def test_turn_boundary_step_belongs_to_only_one_walk():
    camera = history()
    left = camera.summarize(0, 3, 3)
    right = camera.summarize(3, 6, 3)
    assert left.steps + right.steps == 6


def test_legs_seen_two_thirds_of_the_time_count_per_minute_of_that_time():
    metrics = history(hidden=(2, 4)).summarize(0, 6, 6)
    assert metrics.valid
    assert metrics.coverage == pytest.approx(2 / 3)
    assert metrics.steps == 4  # at 1, 2, 5 and 6 s; the steps at 3 and 4 s were not seen
    assert metrics.cadence_spm == pytest.approx(60)  # 4 steps in the 4 s the legs were seen


def test_legs_seen_less_than_half_the_time_make_camera_unmeasured():
    metrics = history(hidden=(1, 4.5)).summarize(0, 6, 6)
    assert not metrics.valid
    assert metrics.coverage == pytest.approx(2.5 / 6)
    assert math.isnan(metrics.cadence_spm)


def test_the_lowest_coverage_that_counts_can_be_set():
    assert not history(hidden=(2, 4), min_coverage=0.9).summarize(0, 6, 6).valid


def test_epoch_change_invalidates_a_walk_even_if_the_model_does_not_change():
    camera = history()
    camera.add_frame(CameraFrame(3.05, 'run2', True, 'lite', 'ankle_lift_v1'))
    assert not camera.summarize(0, 6, 6).valid


def test_stale_or_missing_frames_never_mean_zero_valid_steps():
    camera = CameraHistory()
    assert not camera.summarize(0, 6, 6).valid
    camera.add_frame(CameraFrame(0, 'run1', True, 'lite', 'ankle_lift_v1'))
    for index in range(61):
        camera.add_person(Seen(index / 10, 1, 0, 0.8, 0))
    metrics = camera.summarize(0, 6, 6)
    assert not metrics.valid
    assert metrics.coverage <= 0.25 / 6


def test_standing_steps_are_excluded_from_camera_walk_count():
    camera = history()
    camera.people.clear()
    for index in range(61):
        stamp = index / 10
        camera.add_person(Seen(stamp, 1, stamp, 0 if 2 <= stamp <= 4 else 0.8, 0))
    metrics = camera.summarize(0, 6, 3.9)
    assert metrics.valid
    assert metrics.steps == 3  # candidates at 1, 5 and 6; stop candidates excluded


def slow_walk(following):
    camera = CameraHistory()
    for index in range(61):
        camera.add_frame(CameraFrame(index / 10, 'run1', True, 'lite', 'ankle_lift_v1'))
        camera.add_person(Seen(index / 10, 1, 0.3, 0.12, index // 10, following))
    for index in range(7):
        camera.add_step(CameraStep(float(index), 'run1', index))
    return camera.summarize(0, 6, 6)


def test_a_slow_walker_moves_for_the_camera_only_beside_the_driving_robot():
    followed = slow_walk(following=True)
    assert followed.valid
    assert followed.steps == 6
    assert followed.coverage == pytest.approx(1)
    parked = slow_walk(following=False)
    assert not parked.valid
    assert parked.coverage == pytest.approx(0)


def test_history_is_bounded():
    camera = CameraHistory(max_records=5)
    for index in range(20):
        camera.add_frame(CameraFrame(index / 10, 'run1', True, 'lite', 'ankle_lift_v1'))
        camera.add_step(CameraStep(index / 10, 'run1', index))
    assert len(camera.frames) == len(camera.events) == 5


def test_missing_step_event_invalidates_camera_despite_complete_pose_coverage():
    camera = history(missing_event=3)
    camera.frames = [CameraFrame(i / 10, 'run1', True, 'lite', 'ankle_lift_v1', i // 10)
                     for i in range(61)]
    assert not camera.summarize(0, 6, 6).valid
    # Reliable delivery can be delayed relative to the state topic.
    camera.add_step(CameraStep(3.0, 'run1', 3))
    assert camera.summarize(0, 6, 6).valid
