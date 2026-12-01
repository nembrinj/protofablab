import math

import pytest
from walk_simulation.report import LIDAR_BEHIND_M, Report, table


def run(position_error=0.0, seen=True):
    """Walk 10 s at 0.1 m/s and stand 5 s; the robot's LiDAR stays 0.3 m ahead, 1.3 m beside."""
    report = Report()
    for tick in range(301):
        time_s = tick * 0.05
        x = min(0.1 * time_s, 1.0)
        report.add_walker(time_s, x, 0.0, 'walks' if time_s < 10 else 'stands')
        report.add_robot(time_s, x + 0.3 + LIDAR_BEHIND_M, -1.3, 0.0)
        if tick % 2 == 0:
            report.add_state(time_s, 0.3 + position_error if seen else math.nan)
    return report.legs()


def test_one_report_per_leg_in_order():
    assert [leg.leg for leg in run()] == ['walks', 'stands']


def test_speeds_lead_and_distance():
    walks, stands = run()
    assert walks.walker_mps == pytest.approx(0.1, abs=0.01)
    assert walks.robot_mps == pytest.approx(0.1, abs=0.01)
    assert stands.walker_mps == pytest.approx(0.0, abs=0.01)
    assert walks.lead_m == pytest.approx(0.3, abs=1e-6)
    assert stands.lead_m == pytest.approx(0.3, abs=1e-6)
    assert walks.nearest_m == pytest.approx(math.hypot(0.3 + LIDAR_BEHIND_M, 1.3))


def test_tracker_error():
    assert run()[0].tracker_off_m == pytest.approx(0.0, abs=1e-6)
    assert run(position_error=-0.1)[0].tracker_off_m == pytest.approx(0.1)


def test_tracker_error_with_the_robot_turned_round():
    # The path is then on its right; the tracker's position keeps its sign.
    report = Report()
    for tick in range(101):
        time_s = tick * 0.1
        report.add_walker(time_s, -0.4, 0.0, 'stands')
        report.add_robot(time_s, -LIDAR_BEHIND_M, -1.3, math.pi)
        report.add_state(time_s, 0.4)
    assert report.legs()[0].tracker_off_m == pytest.approx(0.0, abs=1e-6)


def test_walker_not_seen():
    walks = run(seen=False)[0]
    assert math.isnan(walks.tracker_off_m)
    assert walks.seen == 0.0


def test_lead_counts_the_way_the_walker_walks():
    report = Report()
    for tick in range(101):
        time_s = tick * 0.1
        report.add_walker(time_s, -0.1 * time_s, 0.0, 'back')
        report.add_robot(time_s, -0.1 * time_s - 0.3 + LIDAR_BEHIND_M, -1.3, 0.0)
    assert report.legs()[0].lead_m == pytest.approx(0.3)


def test_nothing_seen_is_an_error():
    with pytest.raises(ValueError):
        Report().legs()


def test_table_has_a_line_per_leg():
    lines = table(run())
    assert len(lines) == 3
    assert len({len(line) for line in lines}) == 1
