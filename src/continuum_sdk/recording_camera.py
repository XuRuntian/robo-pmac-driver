"""Timestamp RGB frames on receipt, before dataset encoding or disk writes."""
import queue
import threading
import time

import numpy as np


class RecordingCamera:
    def __init__(self, *, width=1280, height=720, fps=30, serial=None, simulated=False):
        self.width, self.height, self.fps = width, height, fps
        self.serial = serial
        self.simulated = simulated
        self.frames = queue.Queue(maxsize=90)
        self.active = threading.Event()
        self.stop = threading.Event()
        self.thread = None
        self.pipeline = None
        self.error = None
        self.metadata = None
        self.gaps = 0

    def start(self):
        if self.simulated:
            self.metadata = {'simulated': True, 'width': self.width, 'height': self.height, 'fps': self.fps}
        else:
            import pyrealsense2 as rs
            context = rs.context()
            devices = list(context.query_devices())
            if self.serial is None and len(devices) != 1:
                raise RuntimeError('Connect one RealSense or select it with --camera-serial.')
            self.pipeline = rs.pipeline(context)
            config = rs.config()
            if self.serial:
                config.enable_device(self.serial)
            config.enable_stream(rs.stream.color, self.width, self.height, rs.format.rgb8, self.fps)
            try:
                profile = self.pipeline.start(config)
                stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
                intrinsics = stream.get_intrinsics()
                sensor = profile.get_device().first_color_sensor()
                settings = {}
                for name in ('enable_auto_exposure', 'exposure', 'gain'):
                    option = getattr(rs.option, name)
                    if sensor.supports(option):
                        settings[name] = sensor.get_option(option)
                self.metadata = {
                    'simulated': False,
                    'serial': profile.get_device().get_info(rs.camera_info.serial_number),
                    'width': intrinsics.width, 'height': intrinsics.height, 'fps': stream.fps(),
                    'format': 'rgb8', 'settings_at_start': settings,
                    'pixel_space': 'native raw Color; full frame',
                    'intrinsics': {'rgb': {
                        'width': intrinsics.width, 'height': intrinsics.height,
                        'K': [[intrinsics.fx, 0, intrinsics.ppx], [0, intrinsics.fy, intrinsics.ppy], [0, 0, 1]],
                        'distortion_model': str(intrinsics.model).split('.')[-1],
                        'distortion_coefficients': list(intrinsics.coeffs),
                    }},
                }
            except Exception:
                try:
                    self.pipeline.stop()
                except RuntimeError:
                    pass
                self.pipeline = None
                raise
        self.thread = threading.Thread(target=self._capture, name='rgb-recording', daemon=True)
        self.thread.start()

    def _capture(self):
        previous = None
        frame_number = 0
        deadline = time.perf_counter()
        try:
            while not self.stop.is_set():
                if self.simulated:
                    deadline += 1.0 / self.fps
                    if self.stop.wait(max(0, deadline - time.perf_counter())):
                        break
                    frame_number += 1
                    received_ns = time.perf_counter_ns()
                    unix_ns = time.time_ns()
                    image = np.zeros((self.height, self.width, 3), dtype=np.uint8)
                    image[:, :, 0] = frame_number % 256
                    image[:, :, 1] = np.arange(self.width, dtype=np.uint8)
                    device_ms = received_ns / 1e6
                    domain = 'simulated_host_monotonic'
                else:
                    frames = self.pipeline.wait_for_frames(2000)
                    received_ns = time.perf_counter_ns()
                    unix_ns = time.time_ns()
                    color = frames.get_color_frame()
                    if not color:
                        continue
                    frame_number = color.get_frame_number()
                    device_ms = color.get_timestamp()
                    domain = str(color.get_frame_timestamp_domain())
                    image = np.asanyarray(color.get_data()).copy()
                if previous is not None:
                    if frame_number <= previous:
                        raise RuntimeError('Camera frame numbers stopped increasing.')
                    self.gaps += frame_number - previous - 1
                previous = frame_number
                if self.active.is_set():
                    self.frames.put_nowait({
                        'image': image, 'frame_number': frame_number,
                        'received_ns': received_ns, 'received_unix_ns': unix_ns,
                        'device_timestamp_ms': device_ms, 'timestamp_domain': domain,
                        'gap_count': self.gaps,
                    })
        except queue.Full:
            self.error = RuntimeError('RGB queue overflow: dataset writer cannot keep up with camera frames.')
        except Exception as exc:
            self.error = exc

    def begin_episode(self):
        self.active.clear()
        while True:
            try:
                self.frames.get_nowait()
            except queue.Empty:
                break
        start_ns = time.perf_counter_ns()
        self.active.set()
        return start_ns

    def get(self):
        if self.error is not None:
            raise RuntimeError(f'Camera capture failed: {self.error}') from self.error
        try:
            return self.frames.get(timeout=.1)
        except queue.Empty:
            return None

    def close(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join(timeout=5)
        if self.pipeline is not None:
            self.pipeline.stop()
        if self.thread is not None and self.thread.is_alive():
            raise RuntimeError('Camera capture thread did not stop.')
