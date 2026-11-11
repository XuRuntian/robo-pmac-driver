import sys

import numpy as np
import pytest

from apps import debug_full_chain as app
from continuum_sdk.core.config_loader import load_continuum_config
from continuum_sdk.core.factory import build_continuum_ik
from continuum_sdk.kinematics.dls_ik import rotvec_to_matrix


@pytest.mark.parametrize('option,translation,rotation', [
    ('--dx', [0, -0.001, 0], [0, 0, 0]),
    ('--dy', [0, 0, 0.001], [0, 0, 0]),
    ('--dz', [-0.001, 0, 0], [0, 0, 0]),
    ('--rx', [0, 0, 0], [0, 1, 0]),
    ('--rz', [0, 0, 0], [1, 0, 0]),
])
def test_debug_uses_baseline_frame_without_opening_hardware(
    monkeypatch, option, translation, rotation,
):
    ik = build_continuum_ik(load_continuum_config())
    center, orientation = ik.fk_tip()
    solve = ik.solve
    calls = []

    def inspect(goal, *, z_goal, max_steps):
        calls.append(goal)
        np.testing.assert_allclose(goal, center + translation, atol=1e-12)
        expected = orientation @ rotvec_to_matrix(np.deg2rad(rotation))
        np.testing.assert_allclose(z_goal, expected[:, 2], atol=1e-12)
        return solve(goal, z_goal=z_goal, max_steps=max_steps)

    monkeypatch.setattr(ik, 'solve', inspect)
    monkeypatch.setattr(app, 'build_continuum_ik', lambda _: ik)
    monkeypatch.setattr(app, 'PMACRobotController',
                        lambda _: pytest.fail('dry-run opened hardware'))
    monkeypatch.setattr(sys, 'argv', ['debug_full_chain', option, '1'])
    app.main()
    assert len(calls) == 1
