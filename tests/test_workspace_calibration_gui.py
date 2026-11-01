import json
import queue
import threading
import time
from types import SimpleNamespace

import pytest
import math

from apps import calibrate_workspace as calibration
from apps.calibrate_workspace_gui import CalibrationWindow, SessionWorker


def arguments():
    return SimpleNamespace(config='config/continuum.yaml', interface_config='config/robot_interface.yaml',
                           execute=False, confirm_neutral=False, pmac_ip='unused', margin=.9,
                           reference_tolerance_pulses=100, step_rad=.02)


def event(worker, expected, timeout=3):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        kind, value = worker.events.get(timeout=max(.01, deadline-time.monotonic()))
        if kind in ('fatal', 'closed') and kind != expected:
            pytest.fail(f'Unexpected worker event: {kind}: {value}')
        if kind == expected:
            return value
    pytest.fail(f'Timed out waiting for {expected}')


def test_worker_dry_run_full_record_and_recoverable_rejection(tmp_path, monkeypatch):
    monkeypatch.setattr(calibration, 'PMACRobotController', lambda _: pytest.fail('dry-run hardware access'))
    worker = SessionWorker(arguments())
    worker.start()
    try:
        event(worker, 'ready')
        for segment in ('A', 'C'):
            for direction in (0, 90, 180, 270):
                for op, value in (('select', (segment, direction)), ('jog', '+')):
                    worker.jobs.put((op, value)); event(worker, 'done')
                worker.jobs.put(('select', ('A', 0)))
                event(worker, 'rejected')  # Must return neutral, session stays usable.
                worker.jobs.put(('capture', False)); event(worker, 'done')
                worker.jobs.put(('jog', 'zero')); event(worker, 'done')
        path = tmp_path/'gui.json'
        worker.jobs.put(('save', str(path)))
        data, note = event(worker, 'done')
        assert data['record']['scales'] is not None
        assert len(json.loads(path.read_text())['boundaries']) == 8
    finally:
        worker.stop()
        worker.thread.join(timeout=3)
    assert not worker.thread.is_alive()


def test_worker_interruption_closes_from_owner_thread():
    entered = threading.Event()
    closed = []
    owner = []

    class FakeSession:
        closed = False
        def __init__(self, args): pass
        def open(self): owner.append(threading.get_ident())
        def snapshot(self): return {}
        def keepalive(self): pass
        def jog(self, operation):
            entered.set()
            assert self.stop_requested.wait(3)
            raise InterruptedError('partial jog')
        def close(self):
            self.closed = True
            closed.append(threading.get_ident())

    worker = SessionWorker(arguments(), FakeSession)
    worker.start()
    event(worker, 'ready')
    worker.jobs.put(('jog', '+'))
    assert entered.wait(2)
    worker.stop()
    worker.thread.join(3)
    assert not worker.thread.is_alive()
    assert closed == owner
    assert [kind for kind, _ in list(worker.events.queue)] == ['stopping', 'closed']


def test_worker_startup_failure_cleans_up():
    closed = []
    class FailedSession:
        def __init__(self, args): pass
        def open(self): raise RuntimeError('startup failed')
        def close(self): closed.append(True)
    worker = SessionWorker(arguments(), FailedSession)
    worker.start()
    assert event(worker, 'fatal') == 'startup failed'
    event(worker, 'closed')
    worker.thread.join(3)
    assert closed == [True]


def test_partial_motion_failure_prevents_reuse(monkeypatch):
    session = calibration.CalibrationSession(arguments())
    session.open()
    session.select('A', 0)
    closed, sent = [], []
    def move(**kwargs):
        sent.append(kwargs)
        raise ValueError('wire failure')
    session.robot = SimpleNamespace(move_pvt_stream=move, close=lambda: closed.append(True))
    with pytest.raises(ValueError, match='wire failure'):
        session.jog('+')
    assert session.closed and session.faulted and len(sent) == 1 and closed == [True]
    with pytest.raises(InterruptedError):
        session.jog('-')


@pytest.fixture(scope='module')
def tk_application():
    tk = pytest.importorskip('tkinter')
    try:
        window = tk.Tk()
    except tk.TclError as exc:
        pytest.skip(f'No graphical display available: {exc}')
    window.withdraw()
    yield window
    window.destroy()


@pytest.fixture
def root(tk_application):
    import tkinter as tk
    window = tk.Toplevel(tk_application)
    window.withdraw()
    yield window
    try:
        for timer in window.tk.call('after', 'info'):
            window.after_cancel(timer)
        window.destroy()
    except tk.TclError:
        pass


def drive_ui(root, predicate):
    deadline = time.monotonic() + 3
    while not predicate() and time.monotonic() < deadline:
        root.update()
        time.sleep(.01)
    assert predicate()


def test_window_opens_without_session_and_locks_duplicate_actions(root, monkeypatch):
    monkeypatch.setattr(calibration, 'PMACRobotController', lambda _: pytest.fail('unexpected hardware'))
    ui = CalibrationWindow(root)
    assert ui.worker is None
    assert ui.save_button.instate(['disabled'])
    ui.start()
    try:
        drive_ui(root, lambda: ui.active)
        ui.submit('select', ('A', 0))
        assert all(button.instate(['disabled']) for button in ui.direction_buttons)
        ui.submit('jog', '+')  # Ignored while selection is pending.
        drive_ui(root, lambda: not ui.busy)
        assert ui.snapshot['current'][1] == 0
        ui.submit('jog', '+')
        drive_ui(root, lambda: not ui.busy)
        assert ui.snapshot['current'][1] == .02
        assert all(button.instate(['disabled']) for button in ui.direction_buttons)
        assert ui.save_button.instate(['disabled'])
        assert '离线演练' in ui.feedback_text.get()
        ui.stop()
        drive_ui(root, lambda: ui.worker is None)
        assert ui.start_button.instate(['!disabled'])
    finally:
        if ui.worker:
            ui.worker.stop(); ui.worker.thread.join(3)


def test_execute_window_requires_neutral_confirmation_without_opening_hardware(root, monkeypatch):
    from apps import calibrate_workspace_gui as gui
    errors = []
    monkeypatch.setattr(gui.messagebox, 'showerror', lambda *a, **kw: errors.append(a))
    monkeypatch.setattr(calibration, 'PMACRobotController', lambda _: pytest.fail('hardware opened'))
    ui = CalibrationWindow(root, execute=True)
    assert ui.worker is None
    ui.start()
    assert errors and ui.worker is None


@pytest.mark.parametrize('segment', ['A', 'C'])
@pytest.mark.parametrize('phi', [0, 90, 180, 270])
def test_continuous_section_speed_matches_motor_jog_and_holds_on_release(segment, phi):
    session = calibration.CalibrationSession(arguments())
    session.open()
    session.select(segment, phi)
    previous = session.target()
    frames = []
    robot = SimpleNamespace(move_pvt_stream=lambda **kw: frames.append(kw), close=lambda: None)
    session.robot = robot
    try:
        session.hold_tick(1)
        logical_delta = session.axes.pulses_to_logical(previous, frames[-1]['target_pulses'])
        # 5 deg/s * 20 ms, allowing for integer pulse quantization.
        assert max(abs(x) for x in logical_delta[:4]) == pytest.approx(math.radians(5)*.02, abs=2/session.pmac.pulses_per_rad)
        assert frames[-1]['move_time'] == 20
        assert frames[-1]['velocities'] == [0.]*5
        assert frames[-1]['target_pulses'][4] == previous[4]
        assert session.current[3 if segment == 'A' else 1] == 0
        held = session.target()
        session.hold_tick(0)
        assert frames[-1]['target_pulses'] == held
        theta = session.current[1 if segment == 'A' else 3]
        session.hold_tick(1, scale=.2)
        assert session.current[1 if segment == 'A' else 3] - theta == pytest.approx(theta*.2)
        session.hold_tick(-1, scale=2.)
        assert session.is_neutral()
        cap = session.geometry.curvature_caps(session.d)[0 if segment == 'A' else 1]
        session.current = calibration.boundary_joint(session.d, segment, phi, cap)
        session.hold_tick(1)
        assert session.current[1 if segment == 'A' else 3] == cap
    finally:
        session.close()


def test_worker_release_finishes_without_queued_movement():
    worker = SessionWorker(arguments())
    worker.start()
    try:
        event(worker, 'ready')
        worker.jobs.put(('select', ('A', 0))); event(worker, 'done')
        worker.set_hold(1)
        worker.jobs.put(('hold', None))
        event(worker, 'progress')
        worker.set_hold(0)
        data, _ = event(worker, 'done')
        theta = data['current'][1]
        assert theta > 0
        time.sleep(.08)
        assert worker.jobs.empty() and worker.events.empty()
        worker.jobs.put(('capture', False))
        snapshot, _ = event(worker, 'done')
        assert snapshot['record']['boundaries']['A:0']['theta_rad'] == theta
    finally:
        worker.stop(); worker.thread.join(3)


def test_ui_hold_modifiers_release_and_focus_loss(root, monkeypatch):
    ui = CalibrationWindow(root)
    ui.start()
    try:
        drive_ui(root, lambda: ui.active)
        ui.submit('select', ('A', 0))
        drive_ui(root, lambda: not ui.busy)
        ui.pressed = {'w', 'Control_L', 'Shift_L'}
        ui.apply_hold()
        assert ui.holding and ui.busy
        assert ui.worker.hold_value == (1, .2)  # Shift wins over Ctrl.
        assert ui.save_button.instate(['disabled'])
        assert all(b.instate(['disabled']) for b in ui.direction_buttons)
        monkeypatch.setattr(root, 'focus_get', lambda: None)
        ui.check_focus()
        assert ui.worker.hold_value == (0, 1.)
        drive_ui(root, lambda: not ui.busy)
        ui.pressed = {'w', 'space'}
        ui.apply_hold()
        assert not ui.holding
        ui.stop()
        drive_ui(root, lambda: ui.worker is None)
    finally:
        if ui.worker:
            ui.worker.stop(); ui.worker.thread.join(3)


def test_ui_record_then_explicit_return_requires_fresh_section_and_direction(root):
    ui = CalibrationWindow(root)
    ui.start()
    try:
        drive_ui(root, lambda: ui.active)
        assert ui.phase == 'choose_segment'
        assert ui.direction_choice.get() == ''
        assert all(b.instate(['disabled']) for b in ui.direction_buttons)
        ui.choose_segment('A')
        assert ui.phase == 'choose_direction'
        assert all(b.instate(['!disabled']) for b in ui.direction_buttons)
        # Choosing a section alone does not arm the keyboard.
        ui.pressed = {'w'}; ui.apply_hold()
        assert not ui.holding
        ui.release_all()
        ui.choose_direction(90)
        drive_ui(root, lambda: not ui.busy)
        assert ui.phase == 'adjust' and ui.snapshot['selected'] == ('A', 90)
        assert ui.direction_choice.get() == '90'
        assert ui.direction_buttons[1].instate(['selected'])
        assert all(b.instate(['!selected']) for i,b in enumerate(ui.direction_buttons) if i != 1)
        ui.submit('jog', '+')
        drive_ui(root, lambda: not ui.busy)
        boundary_target = ui.snapshot['target'].copy()
        ui.submit('capture', False)
        drive_ui(root, lambda: not ui.busy)
        assert ui.phase == 'return'
        assert ui.direction_buttons[1].instate(['selected'])
        assert ui.snapshot['target'] == boundary_target  # Recording does not return/move.
        assert ui.snapshot['record']['boundaries']['A:90']['status'] == 'confirmed'
        assert ui.return_button.instate(['!disabled'])
        assert all(b.instate(['disabled']) for b in ui.hold_buttons+ui.segment_buttons+ui.direction_buttons)
        ui.pressed = {'w'}; ui.apply_hold()
        assert not ui.holding
        ui.submit('select', ('C', 0))  # Cannot bypass explicit return.
        assert not ui.busy
        ui.submit('jog', 'zero')
        drive_ui(root, lambda: not ui.busy)
        assert ui.phase == 'choose_segment' and ui.segment_choice.get() == ''
        assert ui.direction_choice.get() == ''
        assert all(b.instate(['!selected']) for b in ui.direction_buttons)
        assert ui.snapshot['selected'] is None
        assert ui.snapshot['current'][1] == 0
        assert 'A:90' in ui.snapshot['record']['boundaries']  # Returning does not erase observations.
        assert all(b.instate(['disabled']) for b in ui.direction_buttons+ui.hold_buttons)
        ui.choose_segment('C'); ui.choose_direction(180)
        drive_ui(root, lambda: not ui.busy)
        assert ui.snapshot['selected'] == ('C', 180) and ui.phase == 'adjust'
        assert ui.direction_buttons[2].instate(['selected'])
    finally:
        if ui.worker:
            ui.worker.stop(); ui.worker.thread.join(3)


def test_worker_keeps_pvt_alive_during_human_pause_recording_and_return(tmp_path):
    writes, owners, sessions = [], [], []
    class WatchdogSession(calibration.CalibrationSession):
        def open(self):
            super().open()  # Dry-run setup; no hardware constructor.
            sessions.append(self)
            last = [None]
            def submit(**frame):
                now = time.monotonic()
                if last[0] is not None and now-last[0] > .5:
                    raise RuntimeError('PMAC PVT fault 3')
                last[0] = now
                assert frame['velocities'] == [0.]*5
                owners.append(threading.get_ident())
                writes.append(frame['target_pulses'].copy())
            self.robot = SimpleNamespace(move_pvt_stream=submit,
                read_positions=lambda: self.target(), close=lambda: None)
    worker = SessionWorker(arguments(), WatchdogSession)
    worker.start()
    try:
        initial = event(worker, 'ready')
        time.sleep(.65)  # Longer than the PLC's 0.5 s timeout.
        assert len(writes) >= 10
        assert all(target == initial['target'] for target in writes)
        worker.jobs.put(('select', ('A', 0))); event(worker, 'done')
        worker.jobs.put(('jog', '+')); event(worker, 'done')
        writes.clear()
        worker.jobs.put(('capture', False)); captured, _ = event(worker, 'done')
        assert len(writes) >= 3  # Stability check itself emits holding frames.
        assert all(target == captured['target'] for target in writes)
        worker.jobs.put(('jog', 'zero')); returned, _ = event(worker, 'done')
        writes.clear()
        assert returned['selected'] is None
        time.sleep(.65)
        assert len(writes) >= 10 and all(target == returned['target'] for target in writes)
        worker.jobs.put(('save', str(tmp_path/'observations.json'))); event(worker, 'done')
        assert len(set(owners)) == 1  # PVT and feedback stay on the same owner.
    finally:
        worker.stop(); worker.thread.join(3)
    count = len(writes)
    time.sleep(.05)
    assert len(writes) == count and not worker.thread.is_alive()


def test_console_input_wait_also_maintains_pvt(monkeypatch):
    waiting = threading.Event()
    count = []
    def read(_):
        assert waiting.wait(2)
        return 'select A 0'
    def keepalive():
        count.append(True)
        if len(count) >= 3:
            waiting.set()
    monkeypatch.setattr('builtins.input', read)
    assert calibration.read_command(SimpleNamespace(keepalive=keepalive)) == ['select', 'A', '0']
    assert len(count) >= 3
