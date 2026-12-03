"""Checks of the messages sent to the dashboard."""

import json
import math
from types import SimpleNamespace

import pytest
from session_reporter.reporter import walk_payload, walk_topic


def summary(**changes):
    values = {'session_id': '20261120-140301', 'walk': 3, 'measured': True,
              'duration_s': 4.4167, 'steps': 7, 'cadence_spm': 95.1234, 'speed_mps': 0.6789,
              'stops': 1}
    values.update(changes)
    return SimpleNamespace(**values)


def test_walk_payload_has_the_dashboard_fields():
    assert json.loads(walk_payload(summary())) == {
        'session_id': '20261120-140301', 'walk': 3, 'measured': True, 'duration_s': 4.42,
        'steps': 7, 'cadence_spm': 95.1, 'speed_mps': 0.68, 'stops': 1,
    }


def test_unknown_numbers_are_left_out():
    payload = json.loads(walk_payload(summary(cadence_spm=math.nan, speed_mps=math.inf)))
    assert 'cadence_spm' not in payload
    assert 'speed_mps' not in payload
    assert payload['steps'] == 7


def test_live_payload_includes_status_and_measurements():
    payload = json.loads(walk_payload(summary(), status='Measuring'))
    assert payload['status'] == 'Measuring'
    assert payload['steps'] == 7
    assert payload['cadence_spm'] == 95.1


def test_camera_values_are_kept_separate_from_lidar_values():
    payload = json.loads(walk_payload(summary(
        camera_valid=True, camera_steps=6, camera_cadence_spm=81.234,
        camera_coverage=0.98765, camera_model='lite', camera_algorithm='ankle_lift_v1')))
    assert payload['steps'] == 7
    assert payload['camera_steps'] == 6
    assert payload['camera_cadence_spm'] == 81.2
    assert payload['camera_coverage'] == 0.988


def test_missing_camera_measurement_is_not_reported_as_zero_steps():
    payload = json.loads(walk_payload(summary(
        camera_valid=False, camera_steps=0, camera_cadence_spm=math.nan,
        camera_coverage=0.0, camera_model='', camera_algorithm='')))
    assert payload['camera_valid'] is False
    assert 'camera_steps' not in payload
    assert 'camera_cadence_spm' not in payload


def test_walk_topic():
    assert walk_topic('p01') == 'rehab/p01/walk'


@pytest.mark.parametrize('patient_id', ['', 'p/01', 'p+', '#', 'p\n01'])
def test_bad_patient_ids_are_rejected(patient_id):
    with pytest.raises(ValueError):
        walk_topic(patient_id)


def test_live_payload_shows_camera_numbers_without_a_valid_walk():
    camera = dict(camera_valid=False, camera_steps=5, camera_cadence_spm=88.0,
                  camera_coverage=0.0, camera_model='yolov8n', camera_algorithm='ankle_spread_v2')
    live = json.loads(walk_payload(summary(**camera), live=True))
    assert live['camera_steps'] == 5 and live['camera_cadence_spm'] == 88.0
    final = json.loads(walk_payload(summary(**camera)))
    assert 'camera_steps' not in final
