import json

import pytest

from continuum_sdk.episode_calibration import (
    calibration_snapshot, episode_calibration, parse_episode_calibrations,
)


def test_episode_override_and_legacy_fallback(tmp_path):
    path = tmp_path / 'plane.json'
    path.write_text(json.dumps({'height_mm': 140}))
    override = calibration_snapshot(path)
    path.write_text(json.dumps({'height_mm': 200}))
    session = {'plane_calibration': {'height_mm': 100}, 'episodes': [
        {'episode_index': 0, 'status': 'discarded', 'plane_calibration': {'height_mm': 999}},
        {'episode_index': 0, 'status': 'saved', **override},
        {'episode_index': 1, 'status': 'saved'},
        {'episode_index': 2, 'status': 'saved', **calibration_snapshot(None)},
    ]}
    assert episode_calibration(session, 0)['plane_calibration']['height_mm'] == 140
    assert episode_calibration(session, 1)['plane_calibration']['height_mm'] == 100
    assert episode_calibration(session, 2)['plane_calibration'] is None
    assert len(override['calibration_sha256']) == 64


def test_parse_multiple_calibrations(tmp_path):
    path = tmp_path / 'plane file.json'
    path.write_text('{}')
    bindings = parse_episode_calibrations([f'0={path}', f'1={path}'])
    assert set(bindings) == {0, 1}
    with pytest.raises(ValueError, match='Duplicate'):
        parse_episode_calibrations([f'0={path}', f'0={path}'])
    with pytest.raises(ValueError, match='INDEX=PATH'):
        parse_episode_calibrations([str(path)])


def test_calibration_accepts_session_plane_directory_or_json(tmp_path):
    plane = tmp_path / 'plane'
    plane.mkdir()
    path = plane / 'plane_calibration.json'
    path.write_text('{"height_mm": 140}')
    expected = calibration_snapshot(path)
    assert calibration_snapshot(tmp_path) == expected
    assert calibration_snapshot(plane) == expected
    assert parse_episode_calibrations([f'0={tmp_path}'])[0] == expected


def test_calibration_rejects_missing_or_ambiguous_directory(tmp_path):
    with pytest.raises(ValueError, match='found 0'):
        calibration_snapshot(tmp_path)
    (tmp_path / 'plane').mkdir()
    (tmp_path / 'plane_calibration.json').write_text('{}')
    (tmp_path / 'plane' / 'plane_calibration.json').write_text('{}')
    with pytest.raises(ValueError, match='found 2'):
        calibration_snapshot(tmp_path)
