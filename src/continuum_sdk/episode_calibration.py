"""Snapshot and select plane calibration by saved episode index."""
import hashlib
import json
from pathlib import Path


def calibration_snapshot(path):
    if path is None:
        return {'plane_calibration': None, 'calibration_file': None, 'calibration_sha256': None}
    path = Path(path).resolve()
    if path.is_dir():
        candidates = [path / 'plane_calibration.json', path / 'plane' / 'plane_calibration.json']
        matches = [candidate for candidate in candidates if candidate.is_file()]
        if len(matches) != 1:
            raise ValueError(f'Expected one plane_calibration.json in {path} or its plane subdirectory; found {len(matches)}.')
        path = matches[0]
    content = path.read_bytes()
    calibration = json.loads(content)
    if not isinstance(calibration, dict):
        raise ValueError('Plane calibration must be a JSON object.')
    return {'plane_calibration': calibration, 'calibration_file': str(path),
            'calibration_sha256': hashlib.sha256(content).hexdigest()}


def parse_episode_calibrations(specifications):
    bindings = {}
    for specification in specifications:
        index, separator, filename = specification.partition('=')
        if not separator or not index.isdigit() or not filename:
            raise ValueError('Episode calibration requires INDEX=PATH, with a nonnegative index.')
        index = int(index)
        if index in bindings:
            raise ValueError(f'Duplicate calibration for episode {index}.')
        bindings[index] = calibration_snapshot(filename)
    return bindings


def episode_calibration(session, index):
    candidates = [episode for episode in session.get('episodes', [])
                  if episode['episode_index'] == index
                  and episode['status'] in ('saved', 'failed', 'interrupted')]
    if len(candidates) > 1:
        raise ValueError(f'Ambiguous calibration records for episode {index}.')
    source = candidates[0] if candidates and 'plane_calibration' in candidates[0] else session
    return {key: source.get(key) for key in (
        'plane_calibration', 'calibration_file', 'calibration_sha256')}
