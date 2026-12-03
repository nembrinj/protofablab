"""Steps from the ankle spread: one per "feet apart" moment, events immutable."""

import math
from types import SimpleNamespace

import pytest

from walk_analysis.streaming import StreamConfig, StreamingGait

LEG = 0.4  # hip to ankle, in image heights


def pose(left_x, right_x, scale=1.0, centre=0.5):
    """A side view: hips above the middle of the feet, knees halfway."""
    points = [SimpleNamespace(x=centre, y=0.5, visibility=1.0) for _ in range(33)]
    middle = centre + (left_x + right_x) / 2 * scale
    for side, foot_x in ((0, left_x), (1, right_x)):
        ankle = centre + foot_x * scale
        points[23 + side] = SimpleNamespace(x=middle, y=0.5, visibility=1.0)
        points[25 + side] = SimpleNamespace(
            x=(middle + ankle) / 2, y=0.5 + LEG * scale / 2, visibility=1.0)
        points[27 + side] = SimpleNamespace(x=ankle, y=0.5 + LEG * scale, visibility=1.0)
    return points


def walking(stamp, step_s=0.5, stride=0.3):
    """Ankles swing past each other: widest apart every step_s seconds."""
    half = stride / 2 * math.sin(math.pi * stamp / step_s)
    return half, -half


def run(frames, fps=15, **settings):
    stream = StreamingGait(StreamConfig(**settings))
    events, gait = [], None
    for index, points in enumerate(frames):
        gait, new = stream.update(index / fps, points)
        events.extend(new)
    return stream, gait, events


def test_steady_walk_counts_every_step_with_ids_and_cadence():
    frames = [pose(*walking(i / 15)) for i in range(15 * 6)]  # 6 s, a step every 0.5 s
    _, gait, events = run(frames)
    # Feet apart at 0.25, 0.75 ... 5.75 s; the clip ends with the feet closing again.
    assert len(events) == 12
    assert [event.event_id for event in events] == list(range(1, 13))
    assert all(a.foot != b.foot for a, b in zip(events, events[1:]))
    assert all(b.stamp_s - a.stamp_s == pytest.approx(0.5, abs=0.07)
               for a, b in zip(events, events[1:]))
    assert gait.cadence_spm == pytest.approx(120, abs=3)
    assert gait.steps == len(events)


def test_short_walk_from_standing_counts_all_four_steps():
    standing = [pose(0, 0)] * 15
    four_steps = [pose(*walking(i / 15)) for i in range(round(15 * 2.0))]
    stopped = [pose(0, 0)] * 15
    _, gait, events = run(standing + four_steps + stopped)
    assert len(events) == 4


def test_small_patient_steps_are_counted():
    # Feet about 0.24 leg lengths apart when a foot lands: about 0.2 m for a 0.9 m leg.
    frames = [pose(0, 0)] * 10 + [pose(*walking(i / 15, step_s=0.7, stride=0.1))
                                  for i in range(round(15 * 4.2))] + [pose(0, 0)] * 10
    _, _, events = run(frames)
    assert len(events) == 6


def test_standing_still_counts_nothing():
    frames = [pose(0.01 * math.sin(i), -0.01 * math.sin(i)) for i in range(100)]
    _, gait, events = run(frames)
    assert not events and gait.steps == 0 and gait.legs_visible
    assert math.isnan(gait.cadence_spm)


def test_shifting_weight_with_feet_apart_is_one_step_not_many():
    stepping_out = [pose(0, 0)] * 5 + [pose(0.1 * i / 5, -0.1 * i / 5) for i in range(6)]
    # Keypoint jitter of about 6 px per ankle every frame, legs about 190 px tall.
    swaying = [pose(0.1 + 0.01 * math.sin(i), -0.1 - 0.01 * math.sin(i)) for i in range(60)]
    _, _, events = run(stepping_out + swaying)
    assert len(events) == 1


def test_left_right_swap_by_the_model_does_not_add_steps():
    frames = []
    for i in range(15 * 4):
        left, right = walking(i / 15)
        if i % 7 == 3:
            left, right = right, left  # the model mixes up the ankles for one frame
        frames.append(pose(left, right))
    _, _, events = run(frames)
    assert len(events) == 8  # feet apart at 0.25, 0.75 ... 3.75 s


def test_one_unusable_frame_does_not_lose_the_step_in_progress():
    frames = [pose(*walking(i / 15)) for i in range(15 * 3)]
    for i in range(0, len(frames), 6):
        frames[i] = pose(*walking(i / 15))
        frames[i][27].visibility = 0.1
    _, _, events = run(frames)
    assert len(events) == 6  # feet apart at 0.25, 0.75 ... 2.75 s


def test_walking_out_of_the_image_mid_stride_keeps_that_step():
    # Feet apart at 0.25, 0.75 and 1.25 s; leaves at the third, then no pose at all.
    frames = [pose(*walking(i / 15)) for i in range(round(15 * 1.25) + 1)] + [[]] * 20
    _, gait, events = run(frames)
    assert len(events) == 3
    assert events[-1].stamp_s == pytest.approx(1.25, abs=0.07)
    assert not gait.pose_detected


def test_far_away_walker_counts_the_same_as_a_near_one():
    near = run([pose(*walking(i / 15)) for i in range(60)])[2]
    far = run([pose(*walking(i / 15), scale=0.3) for i in range(60)])[2]
    assert len(near) == len(far) == 8


def test_lower_frame_rate_still_counts_every_step():
    frames = [pose(*walking(i / 8)) for i in range(8 * 6)] + [pose(0, 0)] * 4  # then stands
    _, _, events = run(frames, fps=8)
    assert len(events) == 12


def test_missing_poses_do_not_produce_steps():
    _, gait, events = run([[]] * 50)
    assert not events and gait.steps == 0 and not gait.pose_detected
    assert math.isnan(gait.time_since_last_step_s)


def test_weak_or_off_image_leg_is_not_usable():
    stream = StreamingGait()
    for index in range(2):
        points = pose(0, 0)
        if index == 0:
            points[25].visibility = 0.1
        else:
            points[28].x = 1.1
        gait, events = stream.update(index / 30, points)
        assert gait.pose_detected and not gait.legs_visible and not events


def test_emitted_step_is_not_replaced_by_a_wider_later_stride():
    stream = StreamingGait()
    events = []
    spreads = [0, 0.05, 0.15, 0.2, 0.1, 0.02, 0.1, 0.25, 0.1, 0]
    for index, half in enumerate(spreads):
        events.extend(stream.update(index / 15, pose(half, -half))[1])
    assert len(events) == 2
    assert events[0].stamp_s == pytest.approx(3 / 15)


def test_reset_changes_epoch_and_rejects_repeated_or_reversed_times():
    stream = StreamingGait()
    original = stream.run_id
    stream.update(1, [])
    for stamp in (1, 0.5, math.nan):
        with pytest.raises(ValueError):
            stream.update(stamp, [])
    with pytest.raises(ValueError):
        stream.update(2, [], aspect=0)
    stream.reset()
    assert stream.run_id != original
    assert stream.update(0, [])[0].steps == 0


@pytest.mark.parametrize('settings', [
    {'max_gap_s': 0}, {'min_step_s': math.nan}, {'min_visibility': 2},
    {'peak_drop': 1.0}, {'smoothing_s': 0},
])
def test_invalid_configuration(settings):
    with pytest.raises(ValueError):
        StreamConfig(**settings)
