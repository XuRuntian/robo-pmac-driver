"""Record driver feedback and RealSense RGB into a local LeRobot dataset.

Run with the LeRobot Python environment. Interactive console commands require
Enter and are local to this terminal: Enter starts/saves, d discards, q exits.
"""
from contextlib import ExitStack
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))

from continuum_sdk.recording import RobotRecordingStream, build_dataset_frame, dataset_features
from continuum_sdk.recording_camera import RecordingCamera
from continuum_sdk.episode_calibration import calibration_snapshot, parse_episode_calibrations


def write_json(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False), encoding='utf-8')
    temporary.replace(path)


def source_revision(root):
    result = subprocess.run(['git', '-C', str(root), 'rev-parse', 'HEAD'],
                            capture_output=True, text=True, check=False)
    status = subprocess.run(['git', '-C', str(root), 'status', '--porcelain'],
                            capture_output=True, text=True, check=False)
    return {'commit': result.stdout.strip(), 'dirty': bool(status.stdout.strip())}


def console_commands(commands):
    while True:
        try:
            commands.put(input().strip().lower())
        except EOFError:
            commands.put('q')
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True, help='New local dataset directory.')
    parser.add_argument('--repo-id', default='local/continuum_modeling')
    parser.add_argument('--task', default='Planar continuum robot modeling')
    parser.add_argument('--endpoint', default='tcp://127.0.0.1:5559')
    parser.add_argument('--episodes', type=int, default=1)
    parser.add_argument('--episode-seconds', type=float, default=30)
    parser.add_argument('--auto-start', action='store_true')
    parser.add_argument('--simulate', action='store_true', help='Synthetic RGB and dry-run driver only.')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--camera-serial')
    parser.add_argument('--max-sample-age-ms', type=float, default=300)
    parser.add_argument('--robot-wait-seconds', type=float, default=120,
                        help='Time allowed for starting the robot recording publisher.')
    parser.add_argument('--image-writer-threads', type=int, default=4,
                        help='LeRobot asynchronous PNG writer threads.')
    parser.add_argument('--plane-calibration', type=Path, help='Calibration directory or plane_calibration.json to snapshot.')
    parser.add_argument('--episode-calibration', action='append', default=[], metavar='INDEX=PATH',
                        help='Override calibration for a saved episode index; repeat for multiple episodes.')
    args = parser.parse_args()
    if min(args.episodes, args.width, args.height, args.fps) <= 0:
        parser.error('Episodes, dimensions and fps must be positive.')
    if not 0 < args.episode_seconds < float('inf') or not 0 < args.max_sample_age_ms < float('inf'):
        parser.error('Duration and maximum sample age must be finite and positive.')
    if not 0 < args.robot_wait_seconds < float('inf') or args.image_writer_threads < 1:
        parser.error('Robot wait must be finite and positive; image writer threads must be positive.')
    args.root = args.root.resolve()
    if args.root.exists():
        parser.error('Dataset directory already exists. Choose a new --root.')
    default_calibration = calibration_snapshot(args.plane_calibration)
    episode_calibrations = parse_episode_calibrations(args.episode_calibration)

    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    import lerobot

    dataset = LeRobotDataset.create(
        repo_id=args.repo_id, root=args.root, fps=args.fps,
        robot_type='continuum_pmac_modeling',
        features=dataset_features(args.height, args.width), use_videos=False,
        image_writer_threads=args.image_writer_threads,
    )
    acquisition = args.root / 'acquisition'
    acquisition.mkdir()
    session = {
        'schema_version': 1, 'status': 'starting', 'simulated': args.simulate,
        'started_unix_ns': time.time_ns(), 'started_monotonic_ns': time.perf_counter_ns(),
        'arguments': {key: str(value) if isinstance(value, Path) else value for key, value in vars(args).items()},
        'driver_repository': source_revision(Path(__file__).resolve().parents[1]),
        'lerobot_version': importlib.metadata.version('lerobot'),
        'lerobot_module': str(Path(lerobot.__file__).resolve()),
        'matching': 'latest robot publication at/before host camera receipt',
        'timestamp_definition': {
            'lerobot_timestamp': 'nominal frame_index / fps',
            'camera_received_ns': 'host perf_counter_ns immediately after frame delivery; before image copy',
            'device_timestamp_ms': 'RealSense device timestamp with per-frame domain',
            'encoder_time': 'feedback request start/end bracket, host perf_counter_ns',
        },
        **default_calibration,
        'episodes': [],
    }
    write_json(acquisition / 'session.json', session)
    commands = queue.Queue()
    if not args.auto_start:
        threading.Thread(target=console_commands, args=(commands,), daemon=True).start()
    failure = None
    pending_episode = None
    save_in_progress = False
    try:
        with ExitStack() as cleanup:
            robot = RobotRecordingStream(args.endpoint, acquisition / 'robot.jsonl', simulated=args.simulate)
            robot.start()
            cleanup.callback(robot.close)
            print(f'Waiting up to {args.robot_wait_seconds:g}s for robot data on {args.endpoint}...', flush=True)
            session['robot'] = robot.wait_ready(timeout=args.robot_wait_seconds)
            camera = RecordingCamera(width=args.width, height=args.height, fps=args.fps,
                                     serial=args.camera_serial, simulated=args.simulate)
            cleanup.callback(camera.close)
            camera.start()
            session['camera'] = camera.metadata
            session['status'] = 'recording'
            write_json(acquisition / 'session.json', session)
            frames_file = cleanup.enter_context((acquisition / 'frames.jsonl').open('x', encoding='utf-8'))
            quit_requested = False
            for attempt in range(args.episodes):
                robot.check()
                if not args.auto_start:
                    print('Ready. Enter starts an episode; q exits.', flush=True)
                    if commands.get() == 'q':
                        break
                start_ns = camera.begin_episode()
                pending_episode = {
                    'attempt': attempt, 'episode_index': dataset.num_episodes,
                    'start_ns': start_ns, 'frames': 0, 'status': 'recording',
                    **episode_calibrations.get(dataset.num_episodes, default_calibration),
                }
                session['episodes'].append(pending_episode)
                write_json(acquisition / 'session.json', session)
                controls = (f'Automatically saves after {args.episode_seconds:g}s.' if args.auto_start
                            else 'Enter saves; d discards; q saves and exits.')
                print(f'Recording episode {dataset.num_episodes}. {controls}', flush=True)
                deadline_ns = start_ns + int(args.episode_seconds * 1e9)
                disposition = 'saved'
                while True:
                    robot.check()
                    try:
                        command = commands.get_nowait()
                    except queue.Empty:
                        command = None
                    if command in ('', 's', 'd', 'q'):
                        disposition = 'discarded' if command == 'd' else 'saved'
                        quit_requested = command == 'q'
                        deadline_ns = min(deadline_ns, time.perf_counter_ns())
                    frame = camera.get()
                    if frame is None or frame['received_ns'] < start_ns:
                        continue
                    if frame['received_ns'] >= deadline_ns:
                        break
                    message = robot.match(frame['received_ns'], max_age_ns=int(args.max_sample_age_ms * 1e6))
                    frame_index = pending_episode['frames']
                    dataset.add_frame(build_dataset_frame(message, frame, args.task))
                    frames_file.write(json.dumps({
                        'attempt': attempt, 'episode_index': pending_episode['episode_index'],
                        'frame_index': frame_index, 'camera_frame_number': frame['frame_number'],
                        'camera_received_ns': frame['received_ns'], 'control_sequence': message['sequence'],
                        'image_sha256': hashlib.sha256(frame['image'].tobytes()).hexdigest(),
                    }) + '\n')
                    frames_file.flush()
                    pending_episode['frames'] += 1
                camera.active.clear()
                pending_episode['end_ns'] = time.perf_counter_ns()
                if disposition == 'discarded':
                    dataset.clear_episode_buffer()
                elif dataset.has_pending_frames():
                    save_in_progress = True
                    dataset.save_episode()
                    save_in_progress = False
                else:
                    disposition = 'empty'
                pending_episode['status'] = disposition
                write_json(acquisition / 'session.json', session)
                print(f"Episode {disposition}: {pending_episode['frames']} frames.", flush=True)
                pending_episode = None
                if quit_requested:
                    break
            robot.check()
            session['robot_gap_count'] = robot.gaps
            session['camera_gap_count'] = camera.gaps
            session['status'] = 'completed'
    except (Exception, KeyboardInterrupt) as exc:
        failure = exc
        session['status'] = 'interrupted' if isinstance(exc, KeyboardInterrupt) else 'failed'
        session['error'] = str(exc) or type(exc).__name__
        if pending_episode is not None:
            pending_episode['status'] = session['status']
            pending_episode['end_ns'] = time.perf_counter_ns()
    finally:
        try:
            if not save_in_progress and dataset.has_pending_frames():
                dataset.save_episode()
        except Exception as exc:
            session['status'] = 'failed'
            session['episode_save_error'] = str(exc)
            failure = exc
        try:
            dataset.finalize()
        except Exception as exc:
            session['status'] = 'failed'
            session['finalization_error'] = str(exc)
            failure = exc
        session['finished_unix_ns'] = time.time_ns()
        write_json(acquisition / 'session.json', session)
    print(f"Dataset {session['status']}: {args.root}", flush=True)
    if failure is not None:
        raise SystemExit(f'Acquisition ended: {failure or type(failure).__name__}')


if __name__ == '__main__':
    main()
