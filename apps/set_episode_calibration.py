"""Bind a plane calibration snapshot to an existing completed acquisition episode."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from continuum_sdk.episode_calibration import calibration_snapshot
from record_modeling import write_json


def bind_calibration(root, episode_index, path):
    session_path = root / 'acquisition/session.json'
    session = json.loads(session_path.read_text(encoding='utf-8'))
    if session['status'] != 'completed':
        raise ValueError('Bind calibration after acquisition has completed.')
    episodes = [entry for entry in session['episodes']
                if entry['episode_index'] == episode_index and entry['status'] == 'saved']
    if len(episodes) != 1:
        raise ValueError('Expected exactly one saved episode with the specified index.')
    binding = calibration_snapshot(path)
    episodes[0].update(binding)
    write_json(session_path, session)
    print(f'Bound episode {episode_index} to {binding["calibration_file"]}')
    print('Regenerate existing exports and increment outputs to include this calibration snapshot.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--episode', type=int, required=True)
    parser.add_argument('--plane-calibration', type=Path, required=True)
    args = parser.parse_args()
    bind_calibration(args.root, args.episode, args.plane_calibration)
