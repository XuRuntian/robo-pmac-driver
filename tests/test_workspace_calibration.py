from dataclasses import replace
import json
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from apps.calibrate_workspace import plan_jog
from continuum_sdk.control.axis_mapper import ContinuumAxisMapper
from continuum_sdk.control.rotary_target_guard import RotaryTargetGuard, RotaryTargetJump
from continuum_sdk.control.workspace_calibration import (
    DIRECTIONS, boundary_joint, calculate_scales, new_record, validate_record, validate_reference,
)
from continuum_sdk.core.config_loader import load_continuum_config
from continuum_sdk.core.factory import build_continuum_ik, build_tendon_mapper
from continuum_sdk.core.interface_config import load_robot_interface_config
from continuum_sdk.kinematics.joint_motor_model import MotorAngles
from pmac_sdk.core.config_model import PMACConfig


@pytest.fixture
def setup():
    cfg = load_continuum_config()
    interface = load_robot_interface_config()
    pmac = PMACConfig()
    axes = ContinuumAxisMapper(pmac.pulses_per_rad, pmac.pulses_per_meter, pmac.axis_order, pmac.axis_signs)
    neutral = [10000, 20000, 30000, 40000, 0]
    base = neutral.copy()
    base[axes.axis_order[4]] = interface.initial_position.insertion_zero_pulses
    d = axes.pulses_to_logical(base, neutral)[4]
    record = new_record(cfg, interface, pmac, neutral, d, .9, 10, simulated=False)
    tendon = build_tendon_mapper(cfg)
    for s,cap in zip(('A', 'C'), build_continuum_ik(cfg).geometry.curvature_caps(d)):
        for direction, fraction in zip(DIRECTIONS, (.7, .8, .6, .75)):
            u = boundary_joint(d, s, direction, cap*fraction)
            target = axes.logical_to_pulses(base, tendon.to_axis_targets(u))
            record['boundaries'][f'{s}:{direction}'] = dict(
                status='confirmed', theta_rad=cap*fraction, joint_command=u.tolist(),
                target_pulses=target, feedback_pulses=target.copy())
    record['scales'] = list(calculate_scales(record, cfg))
    return cfg, interface, pmac, axes, base, json.loads(json.dumps(record))


def test_coefficients_and_reference_checks(setup):
    cfg, interface, pmac, axes, base, record = setup
    assert validate_record(record, cfg, interface, pmac, execute=True) == pytest.approx((.54, .54))
    validate_reference(record, base, record['neutral_pulses'], axes, confirmed=True)
    with pytest.raises(ValueError, match='Explicitly confirm'):
        validate_reference(record, base, record['neutral_pulses'], axes, confirmed=False)
    current = record['neutral_pulses'].copy()
    current[0] += 11
    with pytest.raises(ValueError, match='mismatch'):
        validate_reference(record, base, current, axes, confirmed=True)
    badbase = base.copy(); badbase[axes.axis_order[4]] += 100
    with pytest.raises(ValueError, match='insertion mismatch'):
        validate_reference(record, badbase, record['neutral_pulses'], axes, confirmed=True)


@pytest.mark.parametrize('fault', ['missing', 'truncated', 'cap', 'scale', 'config', 'feedback', 'target', 'simulated', 'nan'])
def test_reject_invalid_records(setup, fault):
    cfg, interface, pmac, axes, base, record = setup
    item = record['boundaries']['A:0']
    if fault == 'missing': del record['boundaries']['A:0']
    elif fault == 'truncated': item['status'] = 'model_truncated'
    elif fault == 'cap': item['theta_rad'] = cfg.geometry.theta_a_max_rad
    elif fault == 'scale': record['scales'][0] = 1.1
    elif fault == 'config': record['context']['interface']['initial_position']['insertion_zero_pulses'] += 1
    elif fault == 'feedback': item['feedback_pulses'][0] += 11
    elif fault == 'target': item['target_pulses'][0] += 1
    elif fault == 'simulated': record['simulated'] = True
    elif fault == 'nan': item['theta_rad'] = float('nan')
    with pytest.raises(ValueError):
        validate_record(record, cfg, interface, pmac, execute=True)


@pytest.mark.parametrize('scales', [(0, 1), (1.1, 1), (float('nan'), 1), (1,), (True, 1)])
def test_reject_invalid_scales(scales):
    with pytest.raises(ValueError):
        build_continuum_ik(load_continuum_config(), bend_limit_scales=scales)


def test_identity_and_independent_instances_and_sheath():
    cfg = load_continuum_config()
    original = build_continuum_ik(cfg)
    identity = build_continuum_ik(cfg, bend_limit_scales=(1., 1.))
    u = np.array([.1, .5, .2, .3, -.4])
    np.testing.assert_array_equal(original.fk_tip(u)[0], identity.fk_tip(u)[0])
    cfg = replace(cfg, geometry=replace(cfg.geometry, use_sheath=True, d_min_m=-.1))
    unscaled = build_continuum_ik(cfg)
    scaled = build_continuum_ik(cfg, bend_limit_scales=(.5, .6))
    for d in (-.02, 0, .1):
        np.testing.assert_allclose(scaled.geometry.curvature_caps(d),
                                   np.array(unscaled.geometry.curvature_caps(d)) * [.5, .6])
    assert original.geometry.theta_a_max == cfg.geometry.theta_a_max_rad


@pytest.mark.parametrize('segment', ['A', 'C'])
@pytest.mark.parametrize('direction', DIRECTIONS)
def test_jog_preserves_other_section_and_insertion(setup, segment, direction):
    cfg, interface, pmac, axes, base, record = setup
    tendon = build_tendon_mapper(cfg)
    start = boundary_joint(record['insertion_m'], segment, direction, 0.)
    end = boundary_joint(record['insertion_m'], segment, direction, .1)
    frames = plan_jog(start, end, tendon, axes, base, RotaryTargetGuard(axes, 5.2))
    for pulses in frames:
        logical = axes.pulses_to_logical(base, pulses)
        joint = tendon.model.motor_angles_to_joint(MotorAngles(*logical[:4]))
        assert logical[4] == start[0]
        # Four integer pulse roundings propagate through the coupled inverse.
        quantization_bound = 4 / (tendon.model.K * pmac.pulses_per_rad)
        assert (joint.theta_c if segment == 'A' else joint.theta_a) < quantization_bound
    with pytest.raises(RotaryTargetJump):
        plan_jog(start, end, tendon, axes, base, RotaryTargetGuard(axes, .00001))


@pytest.mark.parametrize('segment_index', [1, 3])
def test_scaled_boundary_blocks_outward_and_allows_retreat(segment_index):
    cfg = load_continuum_config()
    ik = build_continuum_ik(cfg, bend_limit_scales=(.25, .3))
    # Fix insertion for a reproducible angular-boundary test.
    ik.geometry = replace(ik.geometry, d_min=.1, d_max=.1)
    cap = ik.geometry.curvature_caps(.1)[0 if segment_index == 1 else 1]
    u = np.array([.1, 0., 0., 0., 0.]); u[segment_index] = cap
    ik.reset(u)
    outside = u.copy(); outside[segment_index] += .2
    p,r = ik._fk_tip_geometry(outside)
    for _ in range(10):
        result = ik.solve(p, z_goal=r[:,2], max_steps=8)
        assert result.u[1] <= ik.geometry.theta_a_max + 1e-12
        assert result.u[3] <= ik.geometry.theta_c_max + 1e-12
    inside = u.copy(); inside[segment_index] = cap*.5
    p,r = ik.fk_tip(inside)
    before = np.linalg.norm(ik._task_u(ik.u, p, None, r[:,2]))
    for _ in range(20):
        result = ik.solve(p, z_goal=r[:,2], max_steps=8)
    assert result.u[segment_index] < cap-.01
    assert np.linalg.norm(result.error) < before


def test_tool_dry_run_generates_reviewable_record_without_hardware(tmp_path, monkeypatch):
    from apps import calibrate_workspace as app
    commands = []
    for segment in ('A', 'C'):
        for direction in DIRECTIONS:
            commands += [f'select {segment} {direction}', '+', 'record', 'zero']
    commands += ['save', 'quit']
    iterator = iter(commands)
    monkeypatch.setattr('builtins.input', lambda _: next(iterator))
    monkeypatch.setattr(app, 'PMACRobotController', lambda _: pytest.fail('dry-run opened hardware'))
    output = tmp_path/'calibration.json'
    app.main(['--margin', '.9', '--reference-tolerance-pulses', '100', '--output', str(output)])
    record = json.loads(output.read_text())
    assert record['simulated'] is True
    assert len(record['boundaries']) == 8
    assert record['scales'] is not None
    validate_record(record, load_continuum_config(), load_robot_interface_config(), PMACConfig(), execute=False)


def test_driver_applies_scales_only_after_reference_validation(setup, tmp_path, monkeypatch):
    from apps import continuum_driver_server as server
    cfg, interface, pmac, axes, base, record = setup
    output = tmp_path/'calibration.json'
    output.write_text(json.dumps(record))
    monkeypatch.setattr(sys, 'argv', ['driver', '--workspace-calibration', str(output),
                                     '--confirm-calibration-reference', '--no-reset-keys'])
    monkeypatch.setattr(server, 'PMACRobotController', lambda _: pytest.fail('dry-run opened hardware'))
    class Initialized(Exception): pass
    def inspect_mapper(**kwargs):
        assert kwargs['ik'].geometry.theta_a_max == pytest.approx(cfg.geometry.theta_a_max_rad*.54)
        assert kwargs['base_pulses'] == base
        raise Initialized
    monkeypatch.setattr(server, 'ContinuumPVTMapper', inspect_mapper)
    with pytest.raises(Initialized):
        server.main()


def test_driver_mismatched_reference_exits_without_motion(setup, tmp_path, monkeypatch):
    from apps import continuum_driver_server as server
    cfg, interface, pmac, axes, base, record = setup
    output = tmp_path/'calibration.json'
    output.write_text(json.dumps(record))
    monkeypatch.setattr(sys, 'argv', ['driver', '--workspace-calibration', str(output),
                                     '--confirm-calibration-reference', '--no-reset-keys', '--execute'])
    shifted = record['neutral_pulses'].copy(); shifted[0] += 11
    closed = []
    robot = SimpleNamespace(base_positions=shifted, safe_boot_and_home=lambda: None,
                            close=lambda: closed.append(True))
    monkeypatch.setattr(server, 'PMACRobotController', lambda _: robot)
    monkeypatch.setattr(server, 'ContinuumPVTMapper', lambda **_: pytest.fail('mismatch accepted'))
    with pytest.raises(ValueError, match='mismatch'):
        server.main()
    assert closed == [True]
