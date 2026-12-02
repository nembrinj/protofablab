"""Camera comparison uses source time, movement windows, coverage, and epochs."""

import math

import pytest

from walk_session.camera import CameraFrame, CameraHistory, CameraStep
from walk_session.session import Seen


def history(hidden=False, reverse=False, missing_event=None):
    camera = CameraHistory()
    frames = [CameraFrame(i / 10, 'run1', not (hidden and 2 <= i / 10 < 4),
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


def test_pose_gaps_make_camera_unmeasured_without_changing_lidar_counts():
    metrics = history(hidden=True).summarize(0, 6, 6)
    assert not metrics.valid
    assert metrics.coverage == pytest.approx(2 / 3)
    assert math.isnan(metrics.cadence_spm)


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


def test_a_step_just_before_the_lidar_noticed_the_walk_is_counted():
    camera = history()
    camera.people.clear()
    for index in range(61):
        stamp = index / 10
        # No LiDAR speed in the first second: it was still measuring it.
        camera.add_person(Seen(stamp, 1, stamp, math.nan if stamp < 1 else 0.8, 0))
    without_lead = camera.summarize(1.0, 6, 5)
    with_lead = camera.summarize(1.0, 6, 5, count_from_s=0.2)
    assert with_lead.steps == without_lead.steps + 1  # the step at 1.0 s is inside
    assert camera.summarize(1.0, 6, 5, count_from_s=1.5).steps == without_lead.steps


def test_camera_cadence_comes_from_the_step_times():
    metrics = history().summarize(0, 6, 6)
    assert metrics.steps == 6  # steps at 1 ... 6 s
    assert metrics.cadence_spm == pytest.approx(60)  # five intervals of one second
