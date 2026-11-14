"""Verify saved LeRobot modeling rows against raw robot data and RGB hashes."""
import argparse
import hashlib
import io
import json
from pathlib import Path

import numpy as np
from PIL import Image
import pyarrow.parquet as parquet


def verify(root):
    acquisition = root / 'acquisition'
    session = json.loads((acquisition / 'session.json').read_text(encoding='utf-8'))
    if session['status'] != 'completed':
        raise ValueError(f"Session status is {session['status']}; inspect session.json before using partial data.")
    saved = {episode['attempt'] for episode in session['episodes'] if episode['status'] == 'saved'}
    records = {}
    for line in (acquisition / 'frames.jsonl').read_text(encoding='utf-8').splitlines():
        record = json.loads(line)
        if record['attempt'] in saved:
            records[record['episode_index'], record['frame_index']] = record
    robot = {}
    with (acquisition / 'robot.jsonl').open(encoding='utf-8') as stream:
        metadata = json.loads(next(stream))['metadata']
        if metadata != session['robot']:
            raise ValueError('Robot metadata mismatch.')
        wanted = {record['control_sequence'] for record in records.values()}
        for line in stream:
            sample = json.loads(line)
            if sample['sequence'] in wanted:
                robot[sample['sequence']] = sample
    count = 0
    for path in sorted((root / 'data').rglob('*.parquet')):
        for batch in parquet.ParquetFile(path).iter_batches(batch_size=16):
            for row in batch.to_pylist():
                key = row['episode_index'], row['frame_index']
                record = records.pop(key)
                sample = robot[record['control_sequence']]
                for name, source in [('encoder_pulses', 'encoder_pulses'),
                                     ('target_pulses', 'target_pulses'), ('desired_joint', 'desired_joint')]:
                    if row['observation.' + name] != sample[source]:
                        raise ValueError(f'{key}: {name} differs from raw robot sample.')
                if row['acquisition.control_sequence'] != record['control_sequence']:
                    raise ValueError(f'{key}: control sequence mismatch.')
                if row['acquisition.camera_received_ns'] != record['camera_received_ns']:
                    raise ValueError(f'{key}: camera timestamp precision lost.')
                if row['acquisition.match_delta_ns'] != sample['published_ns'] - record['camera_received_ns']:
                    raise ValueError(f'{key}: matching timestamp mismatch.')
                image_value = row['observation.images.rgb']
                if image_value['bytes'] is None:
                    raise ValueError(f'{key}: expected an embedded lossless image.')
                with Image.open(io.BytesIO(image_value['bytes'])) as image:
                    if image.format != 'PNG':
                        raise ValueError(f'{key}: expected PNG.')
                    digest = hashlib.sha256(np.asarray(image).tobytes()).hexdigest()
                if digest != record['image_sha256']:
                    raise ValueError(f'{key}: RGB pixels differ from capture.')
                count += 1
    if records:
        raise ValueError(f'{len(records)} saved frame records have no dataset row.')
    print(f'Verified {count} frames in {len(saved)} episodes: exact joints, pulses, timestamps and RGB pixels.')
    return count


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    verify(parser.parse_args().root.resolve())
