"""No PMAC. Validate the independent pose loop and v2 live-only contract."""

import json
from pathlib import Path

import numpy as np
import pytest
import zmq

from continuum_sdk.control.pose_feedback import FeedbackConfig, GoalLimiter, PoseCompensator, swing
from continuum_sdk.core.config_loader import load_continuum_config
from continuum_sdk.core.factory import build_continuum_ik, build_tendon_mapper
from continuum_sdk.core.interface_config import load_robot_interface_config
from continuum_sdk.kinematics.dls_ik import rotvec_to_matrix as R
from continuum_sdk.shape_loop import ShapeLoop

ROOT = Path(__file__).resolve().parents[1]
Z = np.eye(3)[:, 2]
ZERO = np.zeros(3)
CFG = load_continuum_config(ROOT / "config/continuum.yaml")
INTERFACE = load_robot_interface_config(ROOT / "config/robot_interface.yaml")


def test_position_and_tilt_inverse_gain_reference_and_reset():
    c = PoseCompensator(FeedbackConfig(position_gain=(1.0, 0.0, 1.0), tilt_gain=1.0, settle_samples=1))
    c.observe(np.array([0.001, 0, 0]), R([0.07, 0, 0]) @ Z, ZERO, Z)
    p, z = c.step(Z, Z, 0.02)
    np.testing.assert_allclose(p, Z)
    np.testing.assert_allclose(z, Z, atol=1e-12)
    c.observe(np.array([0.002, 0.001, 0]), R([0.09, 0, 0]) @ Z, ZERO, Z)
    dp, dr = c.target(Z)
    np.testing.assert_allclose(dp, [-0.001, 0, 0], atol=1e-12)
    np.testing.assert_allclose(dr, [-0.02, 0, 0], atol=1e-12)
    p, z = c.step(Z, Z, 0.02)
    assert np.linalg.norm(p - Z) == pytest.approx(0.00004)
    assert np.linalg.norm(swing(Z, z)) == pytest.approx(0.001)
    c.reset()
    np.testing.assert_allclose(c.step(Z, Z, 0.02), [Z, Z])


def test_no_twist_compensation_or_euler_subtraction():
    c = PoseCompensator(FeedbackConfig(tilt_gain=1.0, settle_samples=1))
    enc = R([0.2, -0.1, 0.1])
    observed = R([0, 0.08, 0]) @ enc
    for roll in (0.0, 2.0, -3.14):
        z = (observed @ R([0, 0, roll]))[:, 2]
        c.observe(Z, z, Z, enc[:, 2])
        np.testing.assert_allclose(c.target(Z)[1], ZERO, atol=1e-12)
    assert c.step(Z, None, 0.02)[1] is None
    with pytest.raises(ValueError):
        swing(Z, -Z)


def test_relative_swing_order_with_noncommuting_rotations():
    c = PoseCompensator(FeedbackConfig(tilt_gain=1.0, max_tilt_rad=0.4, settle_samples=1))
    a, b = R([0.1, 0, 0]), R([0, 0.1, 0])
    c.observe(Z, a @ Z, Z, Z)
    c.observe(Z, b @ Z, Z, Z)
    target = R([0.3, 0.2, 0]) @ Z
    _, correction = c.target(target)
    np.testing.assert_allclose(R(correction) @ target, a @ b.T @ target, atol=1e-12)


def test_combined_speed_caps_and_nonidentity_center():
    limiter = GoalLimiter(INTERFACE.command, INTERFACE.frame, 0.02)
    center = R([0.1, 0.2, 0.3])
    p, z = limiter.apply(Z, center, Z + 0.1, center @ R([0.2, -0.3, 0]) @ Z)
    np.testing.assert_allclose(p - Z, [0.0002] * 3, atol=1e-12)
    np.testing.assert_allclose(z, center @ R([0.01, -0.01, 0]) @ Z, atol=1e-12)
    assert np.linalg.norm(z) == pytest.approx(1.0)


def test_jump_and_gradual_fade():
    c = PoseCompensator(FeedbackConfig(settle_samples=1))
    c.observe(Z, Z, Z, Z)
    c.observe(Z + 0.001, R([0.12, 0, 0]) @ Z, Z, Z)
    for _ in range(10):
        c.step(Z, Z, 0.02)
    prev = c.rotation.copy()
    assert not c.observe(Z + 0.1, Z, Z, Z)
    c.step(Z, Z, 0.02)
    assert c.reference is None
    assert np.linalg.norm(c.rotation) == pytest.approx(np.linalg.norm(prev) - 0.001)
    for _ in range(30):
        c.step(Z, Z, 0.02)
    np.testing.assert_allclose(c.position, ZERO, atol=1e-12)
    np.testing.assert_allclose(c.rotation, ZERO, atol=1e-12)


class Receiver:
    raw = None

    def recv(self, flags):
        assert flags == zmq.NOBLOCK
        if self.raw is None:
            raise zmq.Again()
        data, self.raw = self.raw, None
        return data


def setup_loop(mode="active"):
    ik = build_continuum_ik(CFG)
    motor = build_tendon_mapper(CFG).model
    return ShapeLoop(mode, FeedbackConfig(settle_samples=1), Receiver(), 1, INTERFACE, ik, motor)


def sample(loop, i, delta=0.0, **changes):
    now = i * 30_000_000
    axes = [0.0, 0.0, 0.0, 0.0, 0.1]
    status = dict(
        execute=True,
        feedback_valid=True,
        feedback_new=True,
        feedback_sequence=i,
        feedback_end_ns=now - 3,
    )
    loop.inbox.record(dict(run_ns=1, status=status, axes=axes))
    p, _ = loop.ik.fk_tip(np.asarray([0.1, 0, 0, 0, 0]))
    msg = dict(
        kind="continuum_shape_feedback",
        version=2,
        source="live",
        stream="A",
        sequence=i,
        run_ns=1,
        image_ns=now - 2,
        received_ns=now - 2,
        published_ns=now - 1,
        feedback_sequence=i,
        feedback_end_ns=now - 3,
        frame="robot",
        axes=axes,
        base_offset_m=list(loop.ik.geometry.base_offset),
        tip_position_m=(p + [delta, 0, 0]).tolist(),
        tip_rotation=R([delta * 40, 0, 0]).tolist(),
        accepted=[True, True],
        observation_status="both",
    )
    msg.update(changes)
    loop.socket.raw = json.dumps(msg).encode()
    return now


def tick(loop, now):
    return loop.correct(Z, np.eye(3), Z, Z, now_ns=now)


@pytest.mark.parametrize("mode", ["active", "observe"])
def test_mode_reanchor_staleness_and_no_change_to_ik_seed(mode):
    loop = setup_loop(mode)
    seed = loop.ik.u.copy()
    tick(loop, sample(loop, 1))
    p, z = tick(loop, sample(loop, 2, 0.001))
    assert loop.diagnostic["candidate_delta_m"][0] < 0
    assert loop.diagnostic["candidate_z"][1] > 0
    assert loop.diagnostic["state"] == "tracking"
    if mode == "observe":
        assert p is Z and z is Z
    else:
        assert p[0] < 0 and z[1] > 0
    np.testing.assert_array_equal(seed, loop.ik.u)
    tick(loop, 70_000_000)
    assert loop.diagnostic["state"] == "tracking"
    tick(loop, 200_000_000)
    assert loop.diagnostic["state"] == "stale"
    loop.reset()
    np.testing.assert_allclose(tick(loop, sample(loop, 8, 0.001)), [Z, Z], atol=1e-12)


@pytest.mark.parametrize(
    "change",
    [
        dict(version=1, source="replay"),
        dict(source="replay"),
        dict(frame="camera"),
        dict(feedback_sequence=999),
        dict(feedback_end_ns=1),
        dict(run_ns=10),
        dict(axes=[0.0] * 5),
        dict(accepted=[True, False]),
        dict(accepted=[1, 1]),
        dict(tip_rotation=np.diag([1.0, 1.0, -1.0]).tolist()),
        dict(tip_position_m=[np.nan] * 3),
        dict(published_ns=10**10),
        dict(base_offset_m=[0.0] * 3),
    ],
)
def test_invalid_packets_do_not_affect_goals(change):
    loop = setup_loop()
    now = sample(loop, 1, **change)
    np.testing.assert_allclose(tick(loop, now), [Z, Z])
    assert loop.inbox.latest is None
    assert loop.compensator.reference is None


def test_old_sequence_pre_reset_packet_and_malformed_json():
    loop = setup_loop()
    now = sample(loop, 1)
    raw = loop.socket.raw
    tick(loop, now)
    loop.socket.raw = raw
    tick(loop, now + 1)
    assert loop.diagnostic["state"] == "out_of_order"
    loop.reset()
    loop.socket.raw = raw
    tick(loop, now + 1)
    assert loop.diagnostic["state"] == "unpaired"
    loop.socket.raw = b"{broken"
    tick(loop, now + 2)
    assert loop.diagnostic["state"] == "invalid"


@pytest.mark.parametrize(
    "kwargs",
    [
        dict(position_gain=[-1] * 3),
        dict(tilt_gain=2.0),
        dict(max_age_ms=float("nan")),
        dict(settle_samples=0),
    ],
)
def test_invalid_config(kwargs):
    with pytest.raises(ValueError):
        FeedbackConfig(**kwargs)


def test_hold_samples_reference_without_advancing_output():
    loop = setup_loop()
    loop.hold(now_ns=sample(loop, 1))
    loop.hold(now_ns=sample(loop, 2, 0.001))
    np.testing.assert_array_equal(loop.compensator.position, ZERO)
    np.testing.assert_array_equal(loop.compensator.rotation, ZERO)
    assert loop.diagnostic["observation"] == "tracking"
    tick(loop, 65_000_000)
    assert loop.compensator.position[0] < 0
    assert loop.compensator.rotation[0] < 0
    loop.hold(now_ns=250_000_000)
    assert loop.diagnostic["observation"] == "stale"
    assert loop.compensator.reference is None


def test_feedback_config_and_ports():
    from types import SimpleNamespace
    from continuum_sdk.shape_loop import configure_feedback

    args = SimpleNamespace(
        shape_feedback="observe",
        acquisition_port=0,
        shape_feedback_port=5561,
        command_port=5555,
        state_port=5556,
        visual_state_port=5557,
        shape_feedback_config=ROOT / "config/shape_feedback.yaml",
    )
    cfg = configure_feedback(args)
    assert cfg.tilt_gain == FeedbackConfig().tilt_gain and args.acquisition_port == 5559
    for port in [5555, 5556, 5557, 5559, 5560]:
        args.shape_feedback_port = port
        with pytest.raises(ValueError):
            configure_feedback(args)


def test_stop_priority_sync_does_not_reapply_bias():
    loop = setup_loop()
    tick(loop, sample(loop, 1))
    tick(loop, sample(loop, 2, 0.001))
    hold_p = Z + [0.01, 0.005, 0.0]
    hold_z = R([0.2, -0.1, 0.0]) @ Z
    loop.sync_hold_origin(Z, np.eye(3), hold_p, hold_z)
    p, z = loop.correct(Z, np.eye(3), hold_p, hold_z, now_ns=sample(loop, 3, 0.001))
    np.testing.assert_allclose(p, hold_p)
    np.testing.assert_allclose(z, hold_z)


def test_constrained_position_and_tilt_correction_with_synthetic_plant():
    # Constant bias changes after initialization. Synthetic plant reports corrected
    # nominal pose + bias, exactly the local assumption used in scheme A.
    c = PoseCompensator(FeedbackConfig(position_gain=[1, 1, 1], tilt_gain=1, settle_samples=1))
    base = np.array([0.05, 0.02, 0.6])
    c.observe(base, Z, base, Z)
    target = base.copy()
    axis = Z.copy()
    for _ in range(60):
        c.observe(target + [0.001, 0, 0], R([0, -0.02, 0]) @ axis, target, axis)
        target, axis = c.step(base, Z, 0.02)
    np.testing.assert_allclose(target + [0.001, 0, 0], base, atol=1e-12)
    np.testing.assert_allclose(R([0, -0.02, 0]) @ axis, Z, atol=1e-12)


def test_restarted_observer_removes_initial_bias():
    loop = setup_loop()
    tick(loop, sample(loop, 1))
    p, z = tick(loop, sample(loop, 2, .003, stream="new", sequence=0))
    np.testing.assert_allclose([p, z], [Z, Z], atol=1e-12)
    assert loop.compensator.reference is not None


def test_encoder_limit_is_not_interpreted_as_bias():
    loop = setup_loop()
    now = sample(loop, 1)
    msg = json.loads(loop.socket.raw)
    msg["axes"][-1] = .3
    msg["tip_position_m"][2] += .2
    loop.inbox.samples[-1] = (1, now - 3, tuple(msg["axes"]))
    loop.socket.raw = json.dumps(msg).encode()
    tick(loop, now)
    assert loop.diagnostic["state"] == "encoder_out_of_range"
    assert loop.compensator.reference is None
