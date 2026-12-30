"""Latest-only local subscriber and exact pairing with real acquisition snapshots."""

from collections import deque
from dataclasses import dataclass
import json

import numpy as np
import zmq


@dataclass(frozen=True)
class Observation:
    image_ns: int
    stream: str
    sequence: int
    feedback_sequence: int
    axes: tuple
    position: np.ndarray
    axis: np.ndarray


def _array(value, shape):
    a = np.asarray(value)
    if a.shape != shape or a.dtype.kind not in "iuf" or not np.isfinite(a).all():
        raise ValueError("invalid_numeric_field")
    return a.astype(float, copy=False)


class ShapeInbox:
    """No control state or IK. Ignore unconsumed estimator internals."""

    def __init__(self, run_ns, base_offset_m, max_age_ms, max_skew_ms):
        self.run_ns = run_ns
        self.base_offset = np.asarray(base_offset_m)
        self.max_age_ns = round(max_age_ms * 1e6)
        self.max_skew_ns = round(max_skew_ms * 1e6)
        self.samples = deque(maxlen=128)
        self.reset()

    def reset(self):
        self.samples.clear()
        self.latest = None
        self.last_image = 0
        self.last_sequence = -1
        self.stream = None
        self.status = "waiting"

    def record(self, row):
        st = row["status"]
        if (
            row["run_ns"] == self.run_ns
            and st["execute"]
            and st["feedback_valid"]
            and st["feedback_new"]
        ):
            self.samples.append((st["feedback_sequence"], st["feedback_end_ns"], tuple(row["axes"])))

    def _decode(self, packet, now):
        if (
            not isinstance(packet, dict)
            or packet.get("kind") != "continuum_shape_feedback"
            or type(packet.get("version")) is not int
            or packet["version"] != 2
            or packet.get("source") != "live"
            or packet.get("frame") != "robot"
        ):
            raise ValueError("wrong_source")
        keys = (
            "run_ns",
            "feedback_sequence",
            "feedback_end_ns",
            "image_ns",
            "received_ns",
            "published_ns",
            "sequence",
        )
        if any(type(packet.get(k)) is not int or packet[k] < 0 for k in keys):
            raise ValueError("bad_header")
        run, seq, end, image, received, published, frame = (packet[k] for k in keys)
        stream = packet["stream"]
        if run != self.run_ns or not isinstance(stream, str) or not stream:
            raise ValueError("wrong_run")
        if not run <= end <= image <= received <= published <= now:
            raise ValueError("clock")
        if now - image > self.max_age_ns or image - end > self.max_skew_ns:
            raise ValueError("stale")
        if image <= self.last_image or (stream == self.stream and frame <= self.last_sequence):
            raise ValueError("out_of_order")
        axes = next((a for s, t, a in reversed(self.samples) if s == seq and t == end), None)
        if axes is None or not np.array_equal(_array(packet["axes"], (5,)), axes):
            raise ValueError("unpaired")
        if not np.allclose(_array(packet["base_offset_m"], (3,)), self.base_offset, atol=1e-9, rtol=0):
            raise ValueError("wrong_base")
        if (
            packet["observation_status"] != "both"
            or packet["accepted"] != [True, True]
            or not all(v is True for v in packet["accepted"])
        ):
            raise ValueError("lost_marker")
        p = _array(packet["tip_position_m"], (3,))
        rot = _array(packet["tip_rotation"], (3, 3))
        if (
            np.linalg.norm(p - self.base_offset - [0, 0, axes[4]]) > 0.1
            or not np.allclose(rot.T @ rot, np.eye(3), atol=1e-7, rtol=0)
            or np.linalg.det(rot) < 0
        ):
            raise ValueError("bad_pose")
        return Observation(image, stream, frame, seq, axes, p, rot[:, 2])

    def poll(self, socket, now):
        """Return a new sample at most once. Keep a separate freshness indicator."""
        try:
            raw = socket.recv(flags=zmq.NOBLOCK)
        except zmq.Again:
            if self.latest and now - self.latest.image_ns > self.max_age_ns:
                self.latest = None
                self.status = "stale"
            return None
        try:
            obs = self._decode(json.loads(raw), now)
        except (ValueError, TypeError, KeyError, OverflowError, RecursionError) as exc:
            self.status = str(exc) if type(exc) is ValueError and str(exc).isidentifier() else "invalid"
            self.latest = None
            return None
        self.latest = obs
        self.last_image = obs.image_ns
        self.stream = obs.stream
        self.last_sequence = obs.sequence
        self.status = "paired"
        return obs


def subscribe(context, port):
    socket = context.socket(zmq.SUB)
    socket.setsockopt(zmq.LINGER, 0)
    socket.setsockopt(zmq.CONFLATE, 1)
    socket.setsockopt(zmq.MAXMSGSIZE, 65536)
    socket.setsockopt(zmq.SUBSCRIBE, b"")
    socket.connect(f"tcp://127.0.0.1:{port}")
    return socket
