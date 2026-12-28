from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from apps import keyboard_continuum_joint as jog
from apps import keyboard_reset_motor as reset
from continuum_sdk.core.config_loader import load_continuum_config
from continuum_sdk.core.factory import build_tendon_mapper


@pytest.mark.parametrize("keys,expected", [
    ("q", (-1, 0)), ("w", (1, 0)), ("a", (0, -1)), ("s", (0, 1)),
    ("wa", (1, -1)), ("qs", (-1, 1)), ("qwas", (0, 0)), ("cv", (0, 0)),
])
def test_keys(keys, expected):
    assert jog.step_bends((0, 0), set(keys), 1, (90, 90)) == expected


@pytest.mark.parametrize("modifiers,rate", [
    (set(), 20), ({"shift"}, 4), ({"ctrl"}, 40), ({"ctrl", "shift"}, 4),
])
def test_one_second_bend_rates_match_motor_jog_settings(modifiers, rate):
    args = jog.parse_args([])
    motor = reset.parse_args([])
    assert (args.bend_deg_per_s, args.fine_scale, args.coarse_scale) == (
        motor.deg_per_s, motor.fine_scale, motor.coarse_scale)
    bends = (0, 0)
    for _ in range(50):
        bends = jog.step_bends(bends, {"w", "a"} | modifiers, args.bend_deg_per_s / 50, (None, None))
    assert bends == pytest.approx((rate, -rate))


@pytest.mark.parametrize("letter", "qwash")
def test_ctrl_letter_released_after_modifier_change(letter):
    from pynput.keyboard import KeyCode
    keyboard = jog.JointKeyboard()
    vk = ord(letter.upper())
    normal = KeyCode(vk=vk, char=letter)
    modified = KeyCode(vk=vk, char=chr(vk - 64))
    for press, release in [(modified, normal), (normal, modified)]:
        keyboard._on_press(press)
        assert keyboard.pressed == {letter}
        keyboard._on_release(release)
        assert not keyboard.pressed


def test_hold_return_fine_step_and_independent_limits():
    limits = (15, 20)
    assert jog.step_bends((15, -20), {"w", "a"}, 1, limits) == (15, -20)
    assert jog.step_bends((0, 0), {"q", "s"}, 1, (0, 20)) == (0, 1)
    assert jog.step_bends((2, -1), {"q", "s", "shift"}, 1, limits) == (1.8, -0.8)
    assert jog.step_bends((2, -1), {"h", "space"}, 1, limits) == (2, -1)
    assert jog.step_bends((2, -0.5), {"h", "w"}, 1, limits) == (1, 0)
    assert jog.step_bends((0.4, -0.4), {"q", "s"}, 1, limits) == (0, 0)


def test_negative_bend_uses_opposite_direction_for_each_section():
    target = jog.joint_target((-10, 25), (90, 0))
    np.testing.assert_allclose(np.degrees(target), [0, 10, -90, 25, 0])
    target = jog.joint_target((10, -25), (90, -90))
    np.testing.assert_allclose(np.degrees(target), [0, 10, 90, 25, 90])


@pytest.mark.parametrize("plane", [0., 90.])
@pytest.mark.parametrize("key,old_key", [("q", "q"), ("w", "w"), ("a", "s"), ("s", "a")])
def test_half_turn_reverses_only_c_keys(plane, key, old_key):
    cfg = load_continuum_config()

    def logical(letter, offset):
        actuation = replace(cfg.actuation, phi_c_offset_deg=offset)
        mapper = build_tendon_mapper(replace(cfg, actuation=actuation))
        bends = jog.step_bends((0., 0.), {letter}, 5., (None, None))
        return mapper.to_axis_targets(jog.joint_target(bends, (plane, plane)))

    np.testing.assert_allclose(logical(key, 180.), logical(old_key, 0.), atol=1e-12)


@pytest.mark.parametrize("planes", [(90, 90), (0, 0), (90, 0), (45, -30)])
def test_motors_are_continuous_across_zero_in_both_directions(planes):
    tendon = build_tendon_mapper(load_continuum_config())
    angles = (90, -90)
    motors = []
    for _ in range(901):
        motors.append(tendon.to_axis_targets(jog.joint_target(angles, planes)))
        angles = jog.step_bends(angles, {"q", "s"}, 0.2, (90, 90))
    np.testing.assert_allclose(motors[450], np.zeros(5), atol=1e-12)
    np.testing.assert_allclose(motors[0], -np.array(motors[-1]), atol=1e-12)
    # A constant signed bend rate must yield constant motor increments even at zero.
    np.testing.assert_allclose(np.diff(motors, n=2, axis=0), 0, atol=1e-12)


def simulate_keys(monkeypatch, sequence):
    states = iter(sequence)

    class Keyboard:
        listener = SimpleNamespace(is_alive=lambda: True)

        @property
        def stop_requested(self):
            self.pressed = next(states, None)
            return self.pressed is None

    keyboard = MagicMock()
    keyboard.return_value.__enter__.return_value = Keyboard()
    monkeypatch.setattr(jog, "JointKeyboard", keyboard)
    monkeypatch.setattr(jog.time, "sleep", lambda dt: None)
    controller = MagicMock()
    monkeypatch.setattr(jog, "PMACRobotController", controller)
    return controller


def test_dry_run_never_opens_hardware(monkeypatch, capsys):
    controller = simulate_keys(monkeypatch, [{"q"}, {"w"}, {"w"}, set()])
    jog.main([])
    controller.assert_not_called()
    output = capsys.readouterr().out
    assert "[2, 1, 3, 4, 5] signs [1, -1, -1, -1, 1]" in output
    assert f"C tendon offset: {load_continuum_config().actuation.phi_c_offset_deg:g} deg" in output
    assert "-0.40 deg" in output and "+0.40 deg" in output


def test_custom_rates_in_control_loop(monkeypatch, capsys):
    controller = simulate_keys(monkeypatch, [{"w", "ctrl"}, {"s", "shift"}, {"shift", "ctrl", "s"}])
    jog.main(["--bend-deg-per-s", "10", "--fine-scale", "0.5", "--coarse-scale", "3"])
    controller.assert_not_called()
    assert "A   +0.60 deg  C   +0.20 deg" in capsys.readouterr().out


@pytest.mark.parametrize("keys,sign", [({"w", "a"}, 1), ({"q", "s"}, -1)])
def test_default_can_pass_model_bounds_in_both_directions(monkeypatch, capsys, keys, sign):
    controller = simulate_keys(monkeypatch, [keys] * 455 + [set()])
    jog.main([])
    controller.assert_not_called()
    output = capsys.readouterr().out
    assert output.count("no angle stop") == 2
    assert f"A {182 * sign:+7.2f} deg  C {-182 * sign:+7.2f} deg" in output
    assert "WARNING outside model range A,C" in output


def test_optional_limit_only_affects_selected_section():
    args = jog.parse_args(["--max-theta-c-deg", "95"])
    limits = (args.max_theta_a_deg, args.max_theta_c_deg)
    assert jog.step_bends((95, -95), {"w", "a"}, 1, limits) == (96, -95)


def test_fake_pmac_holds_insertion_and_compensates_distal_motors(monkeypatch):
    controller = simulate_keys(monkeypatch, [{"w"}, set(), {"q"}, {"q"}, {"h"}])
    robot = controller.return_value
    base = [10000, -20000, 30000, 40000, -5000000]
    robot.base_positions = base
    jog.main(["--execute", "--phi-a-deg", "90", "--max-theta-c-deg", "0"])
    calls = robot.move_pvt_stream.call_args_list
    positions = np.array([call.kwargs["target_pulses"] for call in calls])
    assert all(call.kwargs["move_time"] == 20 for call in calls)
    assert all(call.kwargs["velocities"][4] == 0 for call in calls)
    assert np.all(positions[:, 4] == base[4])
    assert np.all(positions[0, 2:4] != base[2:4])
    np.testing.assert_array_equal(positions[0], positions[1])
    np.testing.assert_array_equal(positions[2], base)
    np.testing.assert_array_equal(positions[-1], base)
    np.testing.assert_allclose(positions[0] - base, base - positions[3], atol=1)
    robot.close.assert_called_once()


@pytest.mark.parametrize("options", [
    ["--max-theta-c-deg", "-1"], ["--max-theta-a-deg", "-1"],
    ["--phi-a-deg", "nan"], ["--bend-deg-per-s", "0"],
    ["--fine-scale", "0"], ["--fine-scale", "1.1"], ["--coarse-scale", "0.9"],
])
def test_invalid_arguments_before_connection(monkeypatch, options):
    controller = simulate_keys(monkeypatch, [])
    with pytest.raises(SystemExit):
        jog.main(["--execute", *options])
    controller.assert_not_called()
