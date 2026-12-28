"""Jog proximal and distal bends in preset planes. Dry-run unless --execute is set."""
import argparse
from contextlib import ExitStack
import math
import time

import numpy as np

from continuum_sdk.control.axis_mapper import ContinuumAxisMapper
from continuum_sdk.control.rotary_target_guard import RotaryTargetGuard
from continuum_sdk.core.config_loader import load_continuum_config
from continuum_sdk.core.factory import build_tendon_mapper
from continuum_sdk.core.interface_config import load_robot_interface_config
from pmac_sdk.controller.robot_api import PMACRobotController
from pmac_sdk.core.config_model import PMACConfig

if __package__:
    from .keyboard_reset_motor import KeyboardDevice
else:
    from keyboard_reset_motor import KeyboardDevice


FINE_SCALE = 0.2
COARSE_SCALE = 2.0


class JointKeyboard(KeyboardDevice):
    @staticmethod
    def key_name(key):
        # Windows can deliver Ctrl+letter as a control character. Resolve the
        # same key on press and release even if Ctrl changes in between.
        vk = getattr(key, "vk", None)
        if vk is not None and 65 <= vk <= 90 and chr(vk) in "QWASH":
            return chr(vk).lower()
        return KeyboardDevice.key_name(key)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", help="Use PMAC after checking the dry-run mapping")
    parser.add_argument("--pmac-ip", default=PMACConfig.ip)
    parser.add_argument("--bend-deg-per-s", type=float, default=20.0,
                        help="Commanded bend rate per section in deg/s (default 20)")
    parser.add_argument("--fine-scale", type=float, default=FINE_SCALE, help="Shift multiplier (default 0.2)")
    parser.add_argument("--coarse-scale", type=float, default=COARSE_SCALE, help="Ctrl multiplier (default 2)")
    for section in ("a", "c"):
        parser.add_argument(f"--phi-{section}-deg", type=float, default=90.0,
                            help="Direction for positive bend in degrees (default 90)")
        parser.add_argument(f"--max-theta-{section}-deg", type=float,
                            help="Optional symmetric bend limit in degrees (default off, 0 locks this section)")
    args = parser.parse_args(argv)
    if any(isinstance(x, float) and not math.isfinite(x) for x in vars(args).values()):
        parser.error("Angles and speed must be finite")
    if args.bend_deg_per_s <= 0:
        parser.error("Bend speed must be positive")
    if not 0 < args.fine_scale <= 1 or args.coarse_scale < 1:
        parser.error("Require 0 < fine-scale <= 1 and coarse-scale >= 1")
    if any(limit is not None and limit < 0 for limit in (args.max_theta_a_deg, args.max_theta_c_deg)):
        parser.error("Bend limits must be non-negative")
    return args


def step_bends(bends, keys, step_deg, limits, *, fine_scale=FINE_SCALE, coarse_scale=COARSE_SCALE):
    """Signed degrees relative to the startup reference. Always pass through zero."""
    if "space" in keys:
        return bends
    scale = fine_scale if "shift" in keys else coarse_scale if "ctrl" in keys else 1.0
    step = step_deg * scale

    def update(angle, limit, minus, plus):
        if "h" in keys:
            return angle - math.copysign(step, angle) if abs(angle) > step + 1e-10 else 0.0
        delta = step * (int(plus in keys) - int(minus in keys))
        target = angle + delta
        if limit is not None:
            target = max(-limit, min(limit, target))
        if angle * target < 0 or abs(target) < 1e-10:
            return 0.0
        return target

    return update(bends[0], limits[0], "q", "w"), update(bends[1], limits[1], "a", "s")


def joint_target(bends, planes):
    """A negative bend is a positive magnitude along the opposite ray of the plane."""
    joint = [0.0]  # no change in insertion from the startup encoder position
    for angle, phi in zip(bends, planes):
        direction = phi + (180.0 if angle < 0 else 0.0)
        direction = (direction + 180.0) % 360.0 - 180.0
        joint.extend((math.radians(abs(angle)), math.radians(direction)))
    return np.array(joint)


def main(argv=None):
    args = parse_args(argv)
    cfg = load_continuum_config()
    interface = load_robot_interface_config()
    planes = (args.phi_a_deg, args.phi_c_deg)
    limits = (args.max_theta_a_deg, args.max_theta_c_deg)
    model_bounds = (cfg.geometry.theta_a_max_rad, cfg.geometry.theta_c_max_rad)
    if not 2 <= interface.control_hz < 200:
        raise SystemExit("Control frequency must be within [2, 200) Hz for PVT")
    dt = 1.0 / interface.control_hz
    tendon = build_tendon_mapper(cfg)
    pmac = PMACConfig(ip=args.pmac_ip)
    axis = ContinuumAxisMapper(pmac.pulses_per_rad, pmac.pulses_per_meter, pmac.axis_order, pmac.axis_signs)
    guard = RotaryTargetGuard(axis, interface.rotary_target_stop_rad_s)
    print("EXECUTE" if args.execute else "DRY-RUN", "| logical alpha1..4,d -> PMAC",
          [i + 1 for i in axis.axis_order], "signs", axis.axis_signs)
    print(f"C tendon offset: {cfg.actuation.phi_c_offset_deg:g} deg (config/continuum.yaml)", flush=True)
    rate = args.bend_deg_per_s
    print(f"Fixed phi A/C {planes} deg | bend {rate:g} deg/s "
          f"(Shift {rate * args.fine_scale:g}, Ctrl {rate * args.coarse_scale:g})")
    for section, limit in zip("AC", limits):
        label = "OFF (no angle stop)" if limit is None else f"+/- {limit:g} deg"
        print(f"Section {section} bend limit {label}")
    print("Q/W proximal A -/+ | A/S distal C -/+ | Shift slow | Ctrl fast | Space hold | hold H to return | Esc exit")
    print("Global keys. Commanded angles relative to startup. Insertion held. No automatic return on exit.",
          flush=True)

    with ExitStack() as cleanup:
        robot = None
        base = [0] * 5
        if args.execute:
            robot = PMACRobotController(pmac)
            cleanup.callback(robot.close)
            robot.safe_boot_and_home()
            base = list(robot.base_positions)
        keyboard = cleanup.enter_context(JointKeyboard())
        bends = (0.0, 0.0)
        previous = base
        velocity = [0.0] * 5
        deadline = time.perf_counter()
        next_print = 0.0
        last_keys = None
        while not keyboard.stop_requested:
            if not keyboard.listener.is_alive():
                raise RuntimeError("Keyboard listener stopped")
            keys = keyboard.pressed.copy()
            bends = step_bends(bends, keys, rate * dt, limits,
                               fine_scale=args.fine_scale, coarse_scale=args.coarse_scale)
            joint = joint_target(bends, planes)
            target = axis.logical_to_pulses(base, tendon.to_axis_targets(joint))
            speeds = [(end - start) / (dt * 1000) for start, end in zip(previous, target)]
            guard.check(previous, target, velocity, speeds, dt)
            if robot is not None:
                robot.move_pvt_stream(target_pulses=target, velocities=speeds, move_time=dt * 1000)
            previous, velocity = target, speeds
            now = time.perf_counter()
            if now >= next_print or keys != last_keys:
                outside = [section for section, angle, bound in zip("AC", bends, model_bounds)
                           if abs(math.radians(angle)) > bound + 1e-10]
                warning = f"  WARNING outside model range {','.join(outside)}" if outside else ""
                print(f"Command A {bends[0]:+7.2f} deg  C {bends[1]:+7.2f} deg  "
                      f"phi A/C {math.degrees(joint[2]):+g}/{math.degrees(joint[4]):+g} deg  "
                      f"target {target}{warning}", flush=True)
                next_print = now + 0.25
                last_keys = keys
            deadline += dt
            remaining = deadline - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            else:
                deadline = time.perf_counter()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Stopped.")
