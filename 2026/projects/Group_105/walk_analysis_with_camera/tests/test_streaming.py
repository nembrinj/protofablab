"""Streaming events must stay immutable through gaps and later frames."""

import math
from types import SimpleNamespace

import pytest

from walk_analysis.streaming import StreamConfig, StreamingGait


def pose(left=0.7, right=0.7):
    points = [SimpleNamespace(x=0.5, y=0.5, visibility=1.0) for _ in range(33)]
    points[27].y, points[28].y = left, right
    return points


def test_alternating_lifts_have_source_times_unique_ids_and_stable_cadence():
    stream = StreamingGait()
    events = []
    for index in range(180):
        stamp = index / 30
        gait, new = stream.update(stamp, pose(
            0.7 + 0.04 * math.cos(2 * math.pi * stamp),
            0.7 - 0.04 * math.cos(2 * math.pi * stamp)))
        assert all(event.stamp_s < stamp for event in new)
        events.extend(new)
    assert 10 <= len(events) <= 12
    assert [event.event_id for event in events] == list(range(1, len(events) + 1))
    assert all(a.foot != b.foot for a, b in zip(events, events[1:]))
    assert gait.cadence_spm == pytest.approx(120, abs=2)
    assert gait.steps == len(events)


def test_stationary_and_missing_poses_do_not_produce_steps():
    stream = StreamingGait()
    for index in range(100):
        gait, events = stream.update(index / 30, pose() if index < 50 else [])
        assert not events
    assert gait.steps == 0 and not gait.pose_detected and not gait.legs_visible
    assert math.isnan(gait.cadence_spm)


def test_weak_or_off_image_leg_is_not_usable():
    stream = StreamingGait()
    for index in range(2):
        points = pose()
        if index == 0:
            points[25].visibility = 0.1
        else:
            points[28].x = 1.1
        gait, events = stream.update(index / 30, points)
        assert gait.pose_detected and not gait.legs_visible and not events


def test_gap_cancels_pending_peak_without_counting_the_reappearance():
    stream = StreamingGait()
    stream.update(0, pose(0.7))
    stream.update(0.1, pose(0.6))
    gait, events = stream.update(2, pose(0.7))
    assert gait.steps == 0 and not events
    assert math.isnan(gait.time_since_last_step_s)


def test_emitted_peak_is_not_replaced_by_a_stronger_later_peak():
    stream = StreamingGait(StreamConfig(confirmation_s=0.01))
    values = [0.7, 0.68, 0.65, 0.68, 0.7, 0.65, 0.60, 0.65, 0.7]
    events = []
    for index, value in enumerate(values):
        _, new = stream.update(index / 30, pose(value))
        events.extend(new)
    assert len(events) == 1
    assert events[0].stamp_s == pytest.approx(2 / 30)


def test_reset_changes_epoch_and_rejects_repeated_or_reversed_times():
    stream = StreamingGait()
    original = stream.run_id
    stream.update(1, [])
    for stamp in (1, 0.5, math.nan):
        with pytest.raises(ValueError):
            stream.update(stamp, [])
    stream.reset()
    assert stream.run_id != original
    assert stream.update(0, [])[0].steps == 0


@pytest.mark.parametrize('settings', [
    {'max_gap_s': 0}, {'min_step_s': math.nan}, {'min_visibility': 2},
])
def test_invalid_configuration(settings):
    with pytest.raises(ValueError):
        StreamConfig(**settings)
