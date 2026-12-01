import math
from pathlib import Path

from drive_to_spot.spots import (find_spot, quaternion_to_yaw, read_spots, Spot,
                                 yaw_to_quaternion)
import pytest

START = {'x_m': 1, 'y_m': -2.5, 'yaw_deg': 90}


def test_reads_spots():
    spots = read_spots({'start': START})
    assert spots == {'start': Spot(1.0, -2.5, pytest.approx(math.pi / 2))}


@pytest.mark.parametrize('content', [
    None, [], {}, {'start': None}, {'start': {'x_m': 1, 'y_m': 2}},
    {'start': {**START, 'z_m': 0}}, {'start': {**START, 'x_m': 'one'}},
    {'start': {**START, 'y_m': math.nan}}, {'start': {**START, 'yaw_deg': True}},
])
def test_bad_spots_are_refused(content):
    with pytest.raises(ValueError):
        read_spots(content)


def test_an_unknown_spot_names_the_known_ones():
    with pytest.raises(ValueError, match='start'):
        find_spot(read_spots({'start': START}), 'stat')


def test_off_by():
    distance, turn = Spot(0.0, 0.0, 0.0).off_by(0.3, 0.4, 0.1)
    assert distance == pytest.approx(0.5)
    assert turn == pytest.approx(0.1)


def test_the_turn_is_the_short_way_round():
    assert Spot(0.0, 0.0, math.radians(179)).off_by(0, 0, math.radians(-179))[1] \
        == pytest.approx(math.radians(2))


@pytest.mark.parametrize('yaw', [0.0, 1.0, -2.0, math.pi - 0.01])
def test_yaw_there_and_back(yaw):
    assert quaternion_to_yaw(*yaw_to_quaternion(yaw)) == pytest.approx(yaw)


def test_the_spots_of_each_map_are_usable():
    yaml = pytest.importorskip('yaml')
    folders = [path for path in (Path(__file__).parents[1] / 'maps').iterdir() if path.is_dir()]
    assert folders
    for folder in folders:
        spots = read_spots(yaml.safe_load((folder / 'spots.yaml').read_text()))
        assert {'start', 'home'} <= set(spots)
