import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

import numpy as np
import pytest
import zmq

from continuum_sdk.recording import RobotRecordingStream, build_dataset_frame


def test_motor_jog_recording_uses_actual_encoder_feedback(monkeypatch):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'apps'))
    import keyboard_reset_motor as jog
    messages = []

    class Publisher:
        def setsockopt(self, *args): pass
        def bind(self, *args): pass
        def close(self): pass
        def send_json(self, message, **kwargs): messages.append(message)

    class Context:
        def socket(self, *args): return Publisher()
        def term(self): pass

    class Robot:
        base_positions = [10, 20, 30, 40, 50]
        def __init__(self, config): pass
        def safe_boot_and_home(self): pass
        def move_pvt_stream(self, **kwargs): pass
        def read_positions(self): return [11, 22, 33, 44, 55]
        def stop_motion(self): pass
        def close(self): pass

    class Keyboard:
        pressed = set()
        def __enter__(self):
            return self
        def __exit__(self, *args): pass
        @property
        def stop_requested(self): return len(messages) >= 3

    monkeypatch.setattr(jog.zmq, 'Context', Context)
    monkeypatch.setattr(jog, 'PMACRobotController', Robot)
    monkeypatch.setattr(jog, 'KeyboardDevice', Keyboard)
    jog.main(['--execute', '--recording-port', '5559'])
    assert len(messages) == 3
    for message in messages:
        assert message['target_pulses'] == Robot.base_positions
        assert message['encoder_pulses'] == [11, 22, 33, 44, 55]
        assert message['desired_joint_source'] == 'motor_target_inverse'
        assert message['feedback_sequence'] > 0
        assert message['submit_end_ns'] <= message['published_ns']


def sample(sequence=7, published_ns=1000):
    return {
        'sequence': sequence, 'published_ns': published_ns,
        'feedback_sequence': 3, 'feedback_start_ns': 700, 'feedback_end_ns': 800,
        'desired_joint': [.1, .2, .3, .4, .5], 'desired_joint_source': 'ik',
        'target_pulses': [100000001, -200000003, 300000007, -400000009, 1234567],
        'encoder_pulses': [100000002, -200000004, 300000008, -400000010, 1234568],
    }


def test_acquisition_keeps_integer_precision_and_explicit_time():
    message = sample(published_ns=2**55 + 1)
    camera = {
        'image': np.zeros((8, 10, 3), dtype=np.uint8), 'frame_number': 100,
        'received_ns': 2**55 + 3, 'received_unix_ns': 1794000000000000001,
        'gap_count': 2, 'device_timestamp_ms': 1234.5, 'timestamp_domain': 'hardware_clock',
    }
    frame = build_dataset_frame(message, camera, 'modeling')
    assert frame['observation.encoder_pulses'].dtype == np.int64
    assert frame['observation.encoder_pulses'].tolist() == message['encoder_pulses']
    assert frame['acquisition.camera_received_unix_ns'][0] == 1794000000000000001
    assert frame['acquisition.match_delta_ns'][0] == -2
    assert 'timestamp' not in frame


def test_matching_uses_prior_publication_and_rejects_stale_encoder(tmp_path):
    stream = RobotRecordingStream('unused', tmp_path / 'raw.jsonl', simulated=True)
    stream.samples.extend([sample(1, 900), sample(2, 1100)])
    assert stream.match(1000, max_age_ns=500)['sequence'] == 1
    with pytest.raises(RuntimeError, match='No timestamped'):
        stream.match(850, max_age_ns=500)
    with pytest.raises(RuntimeError, match='Encoder feedback is stale'):
        stream.match(1200, max_age_ns=400)


def free_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def test_driver_recording_stream_preserves_held_targets_and_metadata(tmp_path):
    root = Path(__file__).resolve().parents[1]
    recording_port, command_port, state_port = free_port(), free_port(), free_port()
    archive = tmp_path / 'robot.jsonl'
    receiver = RobotRecordingStream(f'tcp://127.0.0.1:{recording_port}', archive, simulated=True)
    receiver.start()
    env = dict(os.environ, PYTHONPATH=str(root / 'src'))
    with (tmp_path / 'driver.log').open('w') as log:
        driver = subprocess.Popen([
            sys.executable, 'apps/continuum_driver_server.py', '--no-reset-keys',
            '--recording-port', str(recording_port), '--command-port', str(command_port),
            '--state-port', str(state_port),
        ], cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            metadata = receiver.wait_ready()
            assert metadata['axis_order'] == [1, 0, 2, 3, 4]
            assert metadata['axis_signs'] == [1, -1, -1, -1, 1]
            assert metadata['base_pulses'][4] == -7000000
            time.sleep(.15)
            before = receiver.match(time.perf_counter_ns(), max_age_ns=1_000_000_000)
            time.sleep(.1)
            after = receiver.match(time.perf_counter_ns(), max_age_ns=1_000_000_000)
            assert after['sequence'] > before['sequence']
            assert after['feedback_sequence'] > before['feedback_sequence']
            assert after['desired_joint_source'] == 'hold'
            assert after['target_pulses'] == before['target_pulses']
            assert after['encoder_pulses'] == after['target_pulses']
            assert after['cycle_ns'] <= after['submit_start_ns'] <= after['submit_end_ns'] <= after['published_ns']
            assert metadata['execute'] is False
        finally:
            driver.terminate()
            driver.wait(timeout=10)
            receiver.close()
    rows = [json.loads(line) for line in archive.read_text().splitlines()]
    assert rows[0]['metadata'] == metadata
    assert len(rows) > 2
