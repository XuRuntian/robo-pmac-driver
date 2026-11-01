"""Observed joint-command limits, not a validated physical safe workspace."""
from dataclasses import asdict
from datetime import datetime, timezone
import math

import numpy as np

from continuum_sdk.core.factory import build_continuum_ik


DIRECTIONS = (0, 90, 180, 270)  # Local public phi; not assumed WORLD directions.


def context_snapshot(cfg, interface, pmac):
    return dict(continuum=asdict(cfg), interface=asdict(interface),
                axis_order=list(pmac.axis_order), axis_signs=list(pmac.axis_signs),
                pulses_per_rad=pmac.pulses_per_rad, pulses_per_meter=pmac.pulses_per_meter)


def pulse_vector(value):
    if (not isinstance(value, list) or len(value) != 5
            or any(type(x) is not int for x in value)):
        raise ValueError('Expected five integer encoder counts.')
    return value


def positive(value, name, maximum=None):
    if (isinstance(value, bool) or not isinstance(value, (float, int))
            or not math.isfinite(value) or value <= 0
            or (maximum is not None and value > maximum)):
        raise ValueError(f'Invalid {name}.')
    return value


def new_record(cfg, interface, pmac, neutral, insertion, margin, tolerance, *, simulated):
    positive(margin, 'margin', 1)
    if type(tolerance) is not int or tolerance < 0:
        raise ValueError('Reference tolerance must be a nonnegative integer.')
    return dict(version=1, kind='observed_joint_command_limits',
                created_utc=datetime.now(timezone.utc).isoformat(), simulated=simulated,
                context=context_snapshot(cfg, interface, pmac),
                neutral_pulses=pulse_vector(list(neutral)), insertion_m=float(insertion),
                neutral_joint=[float(insertion), 0., 0., 0., 0.],
                margin=margin, reference_tolerance_pulses=tolerance,
                boundaries={}, scales=None,
                combinations_validated=False)


def boundary_joint(insertion, segment, direction, theta):
    if segment not in ('A', 'C') or direction not in DIRECTIONS:
        raise ValueError('Select A/C and local phi 0/90/180/270.')
    u = np.array([insertion, 0., 0., 0., 0.])
    i = 1 if segment == 'A' else 3
    u[i:i+2] = theta, math.radians(direction)
    return u


def calculate_scales(record, cfg):
    positive(record['margin'], 'margin', 1)
    caps = build_continuum_ik(cfg).geometry.curvature_caps(record['insertion_m'])
    scales = []
    expected = {f'{s}:{d}' for s in ('A', 'C') for d in DIRECTIONS}
    if set(record['boundaries']) != expected:
        raise ValueError('All eight confirmed boundaries are required.')
    for segment, cap in zip(('A', 'C'), caps):
        positive(cap, 'base cap')
        angles = []
        for direction in DIRECTIONS:
            item = record['boundaries'][f'{segment}:{direction}']
            if item['status'] != 'confirmed':
                raise ValueError('Model-truncated/unconfirmed boundaries cannot produce scales.')
            theta = positive(item['theta_rad'], 'boundary angle', cap)
            if theta >= cap - 1e-9:
                raise ValueError('Boundary at the model cap must be marked model_truncated.')
            expected_joint = boundary_joint(record['insertion_m'], segment, direction, theta)
            if not np.array_equal(item['joint_command'], expected_joint):
                raise ValueError('Boundary joint command does not match its segment/direction.')
            pulse_vector(item['target_pulses'])
            pulse_vector(item['feedback_pulses'])
            angles.append(theta)
        scales.append(min(1., record['margin'] * min(angles) / cap))
    return tuple(scales)


def validate_record(record, cfg, interface, pmac, *, execute):
    # Canonical JSON also normalizes dataclass tuples to saved lists.
    import json
    if (record['version'] != 1 or record['kind'] != 'observed_joint_command_limits'
            or type(record['simulated']) is not bool or record['combinations_validated'] is not False):
        raise ValueError('Unsupported calibration record.')
    if execute and record['simulated']:
        raise ValueError('Dry-run calibration cannot be used with --execute.')
    if record['context'] != json.loads(json.dumps(context_snapshot(cfg, interface, pmac))):
        raise ValueError('Calibration configuration/mapping is incompatible; recalibrate.')
    pulse_vector(record['neutral_pulses'])
    if type(record['reference_tolerance_pulses']) is not int or record['reference_tolerance_pulses'] < 0:
        raise ValueError('Invalid reference tolerance.')
    insertion = record['insertion_m']
    if not math.isfinite(insertion) or not cfg.geometry.d_min_m <= insertion <= cfg.geometry.d_max_m:
        raise ValueError('Invalid calibration insertion.')
    if record['neutral_joint'] != [insertion, 0., 0., 0., 0.]:
        raise ValueError('Calibration requires a neutral joint reference.')
    scales = calculate_scales(record, cfg)
    if record['scales'] != list(scales):
        raise ValueError('Stored scales do not match confirmed observations.')
    from continuum_sdk.control.axis_mapper import ContinuumAxisMapper
    from continuum_sdk.core.factory import build_tendon_mapper
    axes = ContinuumAxisMapper(pmac.pulses_per_rad, pmac.pulses_per_meter,
                               pmac.axis_order, pmac.axis_signs)
    base = record['neutral_pulses'].copy()
    if interface.initial_position.insertion_zero_pulses is not None:
        base[axes.axis_order[4]] = interface.initial_position.insertion_zero_pulses
    if abs(axes.pulses_to_logical(base, record['neutral_pulses'])[4] - insertion) > 1e-12:
        raise ValueError('Recorded insertion does not match neutral encoder/reference.')
    tendon = build_tendon_mapper(cfg)
    for item in record['boundaries'].values():
        target = axes.logical_to_pulses(base, tendon.to_axis_targets(item['joint_command']))
        if item['target_pulses'] != target or any(
                abs(a-b) > record['reference_tolerance_pulses']
                for a,b in zip(item['feedback_pulses'], target)):
            raise ValueError('Recorded target/feedback is inconsistent with calibration reference.')
    return scales


def validate_reference(record, base, current, axis_mapper, *, confirmed):
    if not confirmed:
        raise ValueError('Explicitly confirm the same physical neutral pose and unchanged encoder coordinates.')
    neutral = record['neutral_pulses']
    tolerance = record['reference_tolerance_pulses']
    pulse_vector(list(base))
    pulse_vector(list(current))
    # Check both capture_current and configured_reference without moving/rebasing.
    if (any(abs(a-b) > tolerance for a,b in zip(current, neutral))
            or any(abs(base[i]-neutral[i]) > tolerance for i in axis_mapper.axis_order[:4])):
        raise ValueError('Calibration neutral/reference mismatch; result not loaded.')
    insertion = axis_mapper.pulses_to_logical(base, current)[4]
    if abs(insertion-record['insertion_m']) > tolerance / axis_mapper.pulses_per_meter + 1e-12:
        raise ValueError('Calibration insertion mismatch; result not loaded.')
