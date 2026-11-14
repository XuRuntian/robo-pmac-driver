"""Read-only robot acquisition and lossless LeRobot modeling features."""
from collections import deque
import json
import platform
from pathlib import Path
import threading
import time

import numpy as np
import zmq


INTEGER_FIELDS = (
    'control_sequence', 'feedback_sequence', 'cycle_ns', 'submit_start_ns',
    'submit_end_ns', 'feedback_start_ns', 'feedback_end_ns', 'published_ns',
    'camera_frame_number', 'camera_received_ns', 'camera_received_unix_ns',
    'match_delta_ns', 'feedback_age_ns', 'robot_gap_count', 'camera_gap_count',
    'recenter_count', 'straighten_count', 'holding', 'straighten_active',
    'ik_converged',
)


def dataset_features(height, width):
    features = {
        'observation.desired_joint': {
            'dtype': 'float64', 'shape': (5,),
            'names': ['d', 'theta_a', 'phi_a', 'theta_c', 'phi_c'],
        },
        'observation.target_pulses': {
            'dtype': 'int64', 'shape': (5,), 'names': ['p1', 'p2', 'p3', 'p4', 'p5'],
        },
        'observation.encoder_pulses': {
            'dtype': 'int64', 'shape': (5,), 'names': ['p1', 'p2', 'p3', 'p4', 'p5'],
        },
        'observation.images.rgb': {
            'dtype': 'image', 'shape': (height, width, 3), 'names': ['height', 'width', 'channels'],
        },
        'camera.device_timestamp_ms': {'dtype': 'float64', 'shape': (1,), 'names': None},
        'camera.timestamp_domain': {'dtype': 'string', 'shape': (1,), 'names': None},
        'desired_joint_source': {'dtype': 'string', 'shape': (1,), 'names': None},
    }
    for name in INTEGER_FIELDS:
        features['acquisition.' + name] = {'dtype': 'int64', 'shape': (1,), 'names': None}
    return features


def build_dataset_frame(message, camera, task):
    values = {name: message.get(name, 0) for name in INTEGER_FIELDS}
    values.update(
        control_sequence=message['sequence'],
        camera_frame_number=camera['frame_number'],
        camera_received_ns=camera['received_ns'],
        camera_received_unix_ns=camera['received_unix_ns'],
        match_delta_ns=message['published_ns'] - camera['received_ns'],
        feedback_age_ns=camera['received_ns'] - message['feedback_end_ns'],
        camera_gap_count=camera['gap_count'],
    )
    frame = {
        'task': task,
        'observation.desired_joint': np.asarray(message['desired_joint'], dtype=np.float64),
        'observation.target_pulses': np.asarray(message['target_pulses'], dtype=np.int64),
        'observation.encoder_pulses': np.asarray(message['encoder_pulses'], dtype=np.int64),
        'observation.images.rgb': camera['image'],
        'camera.device_timestamp_ms': np.array([camera['device_timestamp_ms']], dtype=np.float64),
        'camera.timestamp_domain': camera['timestamp_domain'],
        'desired_joint_source': message['desired_joint_source'],
    }
    for name, value in values.items():
        frame['acquisition.' + name] = np.array([value], dtype=np.int64)
    return frame


class RobotRecordingStream:
    """Archive every received message and retain a short matching window.

    PUB/SUB loss is observable through sequence gaps. The raw JSONL archive keeps
    all received control samples, including samples between camera frames.
    """

    def __init__(self, endpoint, archive: Path, *, simulated=False):
        self.endpoint = endpoint
        self.archive = archive
        self.simulated = simulated
        self.samples = deque(maxlen=3000)
        self.condition = threading.Condition()
        self.stop = threading.Event()
        self.error = None
        self.metadata = None
        self.gaps = 0
        self.thread = threading.Thread(target=self._receive, name='robot-recording', daemon=True)

    def start(self):
        self.thread.start()

    def _receive(self):
        try:
            with zmq.Context() as context, self.archive.open('x', encoding='utf-8') as archive:
                socket = context.socket(zmq.SUB)
                socket.setsockopt(zmq.LINGER, 0)
                socket.setsockopt(zmq.RCVHWM, 10000)
                socket.setsockopt(zmq.SUBSCRIBE, b'')
                socket.connect(self.endpoint)
                previous = None
                try:
                    while not self.stop.is_set():
                        if not socket.poll(100):
                            continue
                        message = socket.recv_json()
                        if message.get('kind') != 'continuum_recording' or message.get('version') != 1:
                            raise ValueError('Unsupported driver recording message.')
                        metadata = message.pop('metadata')
                        if self.metadata is None:
                            if metadata['hostname'] != platform.node():
                                raise ValueError('Acquisition requires driver and camera on the same host.')
                            if metadata['execute'] == self.simulated:
                                raise ValueError('Use --simulate with a dry-run driver; real capture requires --execute.')
                            self.metadata = metadata
                            archive.write(json.dumps({'metadata': metadata}) + '\n')
                        elif metadata != self.metadata:
                            raise ValueError('Driver session/configuration changed. Start a new dataset.')
                        sequence = message['sequence']
                        if previous is not None:
                            if sequence <= previous:
                                raise ValueError('Driver recording sequence is not increasing.')
                            self.gaps += sequence - previous - 1
                        previous = sequence
                        message['robot_gap_count'] = self.gaps
                        message['collector_received_ns'] = time.perf_counter_ns()
                        archive.write(json.dumps(message) + '\n')
                        archive.flush()
                        with self.condition:
                            self.samples.append(message)
                            self.condition.notify_all()
                finally:
                    socket.close()
        except Exception as exc:
            with self.condition:
                self.error = exc
                self.condition.notify_all()

    def check(self):
        if self.error is not None:
            raise RuntimeError(f'Robot recording failed: {self.error}') from self.error

    def wait_ready(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        with self.condition:
            while not self.samples:
                self.check()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('No recording stream. Start driver with --recording-port 5559.')
                self.condition.wait(min(remaining, .1))
        self.check()
        return self.metadata

    def match(self, received_ns, *, max_age_ns):
        # Choose the latest publication at/before camera delivery. Using a
        # causal sample avoids associating a later motor command with an image.
        with self.condition:
            self.check()
            candidates = [sample for sample in self.samples
                          if sample['published_ns'] <= received_ns and sample['feedback_sequence'] > 0]
            if not candidates:
                raise RuntimeError('No timestamped robot feedback precedes this camera frame.')
            sample = candidates[-1]
            if received_ns - sample['published_ns'] > max_age_ns:
                raise RuntimeError('Robot control stream is stale at the camera frame.')
            if received_ns - sample['feedback_start_ns'] > max_age_ns:
                raise RuntimeError('Encoder feedback is stale at the camera frame.')
            return dict(sample)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=5)
        if self.thread.is_alive():
            raise RuntimeError('Robot archive writer did not stop.')
