import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'apps'))
from keyboard_continuum_joint import parse_args, update_joint, resolve_joint_limits
from continuum_sdk.core.config_loader import load_continuum_config


def configured_args(argv):
    return resolve_joint_limits(parse_args(argv), load_continuum_config().geometry)


def test_joint_keyboard_preserves_planes_and_limits():
    args = configured_args(['--phi-a-deg', '90', '--phi-c-deg', '180'])
    joint = np.array([0., 0., math.pi / 2, 0., math.pi])
    result = update_joint(joint, {'w', 's', 'v'}, args, 100.)
    np.testing.assert_allclose(result, [.255, math.pi, math.pi / 2, math.pi / 2, math.pi])
    result = update_joint(result, {'q', 'a', 'c'}, args, 100.)
    np.testing.assert_allclose(result, joint)


def test_joint_keyboard_hold_slow_and_opposites():
    args = configured_args([])
    joint = np.zeros(5)
    np.testing.assert_equal(update_joint(joint, {'space', 'w'}, args, 1.), joint)
    np.testing.assert_equal(update_joint(joint, {'q', 'w', 'a', 's', 'c', 'v'}, args, 1.), joint)
    slow = update_joint(joint, {'shift', 'w'}, args, 1.)
    assert np.isclose(slow[1], math.radians(7.))
    np.testing.assert_equal(joint, np.zeros(5))


def test_default_speed_stays_below_motor_jog_at_zero_planes():
    from continuum_sdk.core.config_loader import load_continuum_config
    from continuum_sdk.core.factory import build_tendon_mapper
    args = configured_args([])
    mapper = build_tendon_mapper(load_continuum_config())
    joint = np.array([.005, .2, 0., .2, 0.])
    interval = 1. / args.rate_hz
    for keys in ({'w'}, {'s'}, {'w', 's'}, {'w', 'a'}):
        target = update_joint(joint, keys, args, interval)
        rate = (np.asarray(mapper.to_axis_targets(target)) - mapper.to_axis_targets(joint)) / interval
        assert np.max(np.abs(np.degrees(rate[:4]))) < 20.
    assert args.insertion_mm_per_s == 5.


def test_explicit_limits_override_defaults_within_config():
    args = configured_args(['--max-theta-a-deg', '70', '--max-theta-c-deg', '60', '--max-d-mm', '0'])
    result = update_joint(np.zeros(5), {'w', 's', 'v'}, args, 100.)
    np.testing.assert_allclose(result, [0, math.radians(70), 0, math.radians(60), 0])
    with pytest.raises(ValueError, match='exceeds'):
        configured_args(['--max-theta-c-deg', '91'])
