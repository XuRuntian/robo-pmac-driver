import importlib.util
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
import zmq

from continuum_sdk.control.axis_mapper import ContinuumAxisMapper
from continuum_sdk.control.pvt_mapper import ContinuumPVTMapper
from continuum_sdk.core.config_loader import load_continuum_config
from continuum_sdk.core.factory import build_continuum_ik, build_tendon_mapper
from continuum_sdk.kinematics.dls_ik import u_to_qu
from continuum_sdk.kinematics.joint_motor_model import JointSpace
from pmac_sdk.core.config_model import PMACConfig

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('driver_server', ROOT / 'apps/continuum_driver_server.py')
server = importlib.util.module_from_spec(spec)
spec.loader.exec_module(server)


def test_mapper_commits_clipped_command_as_next_ik_seed():
    cfg = load_continuum_config(ROOT / 'config/continuum.yaml')
    pmac = PMACConfig()
    ik = build_continuum_ik(cfg)
    tendon = build_tendon_mapper(cfg)
    axes = ContinuumAxisMapper(pmac.pulses_per_rad, pmac.pulses_per_meter, pmac.axis_order, pmac.axis_signs)
    mapper = ContinuumPVTMapper(ik, tendon, axes, [0] * 5, .02, 8)
    requested = np.array([.02, .8, .3, .4, -.2])
    ik.reset(requested)
    pulses = axes.logical_to_pulses([0] * 5, tendon.to_axis_targets(requested))
    pulses[pmac.axis_order[4]] = 3000
    mapper.commit_pulses(pulses)
    assert abs(ik.u[0] - 3000 / pmac.pulses_per_meter) < 1e-12
    assert abs(ik.u[1] - requested[1]) < 2e-6
    # The next IK seed must preserve both bends after insertion clipping.
    np.testing.assert_allclose(u_to_qu(ik.u)[1:], u_to_qu(requested)[1:], atol=4e-6, rtol=0.)
    assert np.allclose(mapper._prev_axis_targets, axes.pulses_to_logical([0] * 5, pulses))


def test_absolute_insertion_reference_preserves_startup_and_allows_retreat():
    cfg = load_continuum_config(ROOT / 'config/continuum.yaml')
    pmac = PMACConfig()
    axes = ContinuumAxisMapper(pmac.pulses_per_rad, pmac.pulses_per_meter, pmac.axis_order, pmac.axis_signs)
    current = [68660356, 502364671, -139170067, 404644625, 1058379]
    base = current.copy()
    base[pmac.axis_order[4]] = 0
    ik = build_continuum_ik(cfg)
    mapper = ContinuumPVTMapper(ik, build_tendon_mapper(cfg), axes, base, .02, 8)
    mapper.commit_pulses(current)
    assert ik.u[0] == pytest.approx(1058379 / pmac.pulses_per_meter)
    center, rotation = ik.fk_tip()
    stationary = mapper.build_command(center, z_goal=rotation[:, 2])
    assert np.max(np.abs(np.array(stationary.target_pulses) - current)) <= 1
    retreat = mapper.build_command(center - np.array([0, 0, .001]), z_goal=rotation[:, 2])
    assert 0 < retreat.target_pulses[4] < current[4]
    mapper.commit_pulses(retreat.target_pulses)
    assert ik.u[0] == pytest.approx(retreat.target_pulses[4] / pmac.pulses_per_meter)


def test_reference_rejection_during_startup_closes_robot(monkeypatch):
    args = SimpleNamespace(
        acquisition_port=0, visual_state_port=0, live_debug=False, latency_csv=None,
        watchdog_timeout=.2, feedback_hz=10,
        shape_debug_hz=0, motor_debug_hz=0, motor_debug_min_tip_mm=.5,
        motor_debug_min_rotation_rad=.01, motor_debug_change_pulses=1000,
        config=str(ROOT/'config/continuum.yaml'), interface_config=str(ROOT/'config/robot_interface.yaml'),
        pmac_ip='unused', execute=True,
    )
    robot = SimpleNamespace(safe_boot_and_home=lambda: None, base_positions=[0]*5)
    closed = []
    robot.close = lambda: closed.append(True)
    monkeypatch.setattr(server, 'parse_args', lambda: args)
    monkeypatch.setattr(server, 'PMACRobotController', lambda _: robot)
    with pytest.raises(RuntimeError, match='all-zero'):
        server.main()
    assert closed == [True]


def _free_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


@pytest.mark.parametrize('explicit_hold', [False, True])
def test_dry_run_holds_motor_targets_and_exits_on_sigterm(explicit_hold):
    cmd_port, state_port = _free_port(), _free_port()
    env = os.environ.copy()
    env['PYTHONPATH'] = str(ROOT / 'src')
    proc = subprocess.Popen([
        sys.executable, '-u', str(ROOT/'apps/continuum_driver_server.py'),
        '--command-port', str(cmd_port), '--state-port', str(state_port),
        '--watchdog-timeout', '.1',
    ], cwd=ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    context = zmq.Context()
    command = context.socket(zmq.PUSH)
    command.setsockopt(zmq.LINGER, 0)
    command.connect(f'tcp://127.0.0.1:{cmd_port}')
    state = context.socket(zmq.PULL)
    state.setsockopt(zmq.LINGER, 0)
    state.connect(f'tcp://127.0.0.1:{state_port}')
    try:
        assert state.poll(5000), 'driver startup timed out'
        state.recv_json()
        action = dict.fromkeys(['tip_delta_x','tip_delta_y','tip_delta_z','tip_delta_rx','tip_delta_ry','tip_delta_rz'], 0.)
        action.update(tip_delta_x=.03, tip_delta_z=.03, tip_delta_rx=.4)
        for _ in range(5):
            command.send_json(dict(protocol_version=1, kind='command', action=action))
            time.sleep(.03)
        if explicit_hold:
            command.send_json(dict(protocol_version=1, kind='hold'))
        held = []
        moved = False
        deadline = time.monotonic() + 3
        while len(held) < 12 and time.monotonic() < deadline:
            if not state.poll(100):
                continue
            msg = state.recv_json()
            status = msg['status']
            if not status['watchdog_holding']:
                moved = True
                held.clear()
            elif moved:
                held.append(status['target_pulses'])
        assert moved and len(held) == 12
        assert all(values == held[0] for values in held)
        proc.send_signal(signal.SIGTERM)
        out, err = proc.communicate(timeout=5)
        if sys.platform == 'win32':
            # Popen.send_signal(SIGTERM) uses TerminateProcess on Windows;
            # it cannot exercise Python's graceful signal handler.
            assert proc.returncode == 1 and not err, (out, err)
        else:
            assert proc.returncode == 0, (out, err)
            assert 'server stopped' in out
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.communicate()
        command.close()
        state.close()
        context.term()
