"""Keyboard joint-space control with fixed bending planes and modeling telemetry.

Commands are cumulative model increments from the captured startup motor pose.
Default dry-run prints the axis mapping.
Hold Q/W for theta A, A/S for theta C, C/V for insertion. Shift slows motion.
"""
from contextlib import ExitStack
from dataclasses import asdict
import argparse
import math
import platform
import time
import uuid

import numpy as np
import zmq

from keyboard_reset_motor import KeyboardDevice
from continuum_sdk.control.axis_mapper import ContinuumAxisMapper
from continuum_sdk.core.config_loader import load_continuum_config
from continuum_sdk.core.factory import build_tendon_mapper
from pmac_sdk.controller.robot_api import PMACRobotController
from pmac_sdk.core.config_model import PMACConfig


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--pmac-ip', default='192.168.0.200')
    parser.add_argument('--config', default='config/continuum.yaml')
    parser.add_argument('--phi-a-deg', type=float, default=0.)
    parser.add_argument('--phi-c-deg', type=float, default=0.)
    parser.add_argument('--bend-deg-per-s', type=float, default=35.)
    parser.add_argument('--insertion-mm-per-s', type=float, default=5.)
    parser.add_argument('--max-theta-a-deg', type=float, help='Default from continuum geometry configuration.')
    parser.add_argument('--max-theta-c-deg', type=float, help='Default from continuum geometry configuration.')
    parser.add_argument('--max-d-mm', type=float, help='Default from continuum geometry configuration.')
    parser.add_argument('--rate-hz', type=float, default=50.)
    parser.add_argument('--feedback-hz', type=float, default=10.)
    parser.add_argument('--recording-port', type=int, default=5559)
    args = parser.parse_args(argv)
    for name, value in vars(args).items():
        if isinstance(value, float) and not math.isfinite(value):
            parser.error(f'{name} must be finite.')
    if not 2 <= args.rate_hz < 200 or args.feedback_hz <= 0:
        parser.error('Require 2 <= rate-hz < 200 and positive feedback-hz.')
    for name in ('bend_deg_per_s', 'insertion_mm_per_s', 'max_theta_a_deg', 'max_theta_c_deg', 'max_d_mm'):
        if getattr(args, name) is not None and getattr(args, name) < 0:
            parser.error(f'{name} must be nonnegative.')
    if not 1 <= args.recording_port <= 65535:
        parser.error('recording-port must be between 1 and 65535.')
    return args


def resolve_joint_limits(args, geometry):
    limits = {'max_theta_a_deg': math.degrees(geometry.theta_a_max_rad),
              'max_theta_c_deg': math.degrees(geometry.theta_c_max_rad),
              'max_d_mm': geometry.d_max_m * 1000.}
    for name, maximum in limits.items():
        value = getattr(args, name)
        if value is None:
            setattr(args, name, maximum)
        elif value > maximum:
            raise ValueError(f'{name} exceeds continuum configuration limit {maximum:g}.')
    args.min_d_mm = geometry.d_min_m * 1000.
    if args.max_d_mm < args.min_d_mm:
        raise ValueError('Maximum insertion must be at least the configured minimum.')
    return args


def update_joint(joint, pressed, args, interval):
    target = joint.copy()
    if 'space' in pressed:
        return target
    scale = .2 if 'shift' in pressed else 1.
    bend_step = math.radians(args.bend_deg_per_s) * interval * scale
    insertion_step = args.insertion_mm_per_s / 1000. * interval * scale
    target[1] += (int('w' in pressed) - int('q' in pressed)) * bend_step
    target[3] += (int('s' in pressed) - int('a' in pressed)) * bend_step
    target[0] += (int('v' in pressed) - int('c' in pressed)) * insertion_step
    target[1] = np.clip(target[1], 0, math.radians(args.max_theta_a_deg))
    target[3] = np.clip(target[3], 0, math.radians(args.max_theta_c_deg))
    target[0] = np.clip(target[0], args.min_d_mm / 1000., args.max_d_mm / 1000.)
    return target


def main(argv=None):
    args = parse_args(argv)
    config = load_continuum_config(args.config)
    resolve_joint_limits(args, config.geometry)
    tendon = build_tendon_mapper(config)
    pmac = PMACConfig(ip=args.pmac_ip)
    axis = ContinuumAxisMapper(pulses_per_rad=pmac.pulses_per_rad,
                               pulses_per_meter=pmac.pulses_per_meter,
                               axis_order=pmac.axis_order, axis_signs=pmac.axis_signs)
    joint = np.array([0., 0., math.radians(args.phi_a_deg), 0., math.radians(args.phi_c_deg)])
    interval = 1. / args.rate_hz
    print(f'Joint keyboard {"EXECUTE" if args.execute else "DRY-RUN"}', flush=True)
    print(f'Logical alpha1..4,d -> physical {[i+1 for i in pmac.axis_order]}, signs {pmac.axis_signs}')
    print(f'Fixed phi A/C = {args.phi_a_deg:g}/{args.phi_c_deg:g} deg. Commands are cumulative from startup.')
    print(f'Rates: bend {args.bend_deg_per_s:g} deg/s; insertion {args.insertion_mm_per_s:g} mm/s; Shift 0.2x.')
    print(f'Limits: theta A 0..{args.max_theta_a_deg:g} deg; theta C 0..{args.max_theta_c_deg:g} deg; '
          f'd {args.min_d_mm:g}..{args.max_d_mm:g} mm.')
    print('Q/W theta A -/+; A/S theta C -/+; C/V insertion -/+; Shift slow; Space hold; Esc quit.')
    with ExitStack() as cleanup:
        context = zmq.Context()
        cleanup.callback(context.term)
        publisher = context.socket(zmq.PUB)
        cleanup.callback(publisher.close)
        publisher.setsockopt(zmq.LINGER, 0)
        publisher.setsockopt(zmq.SNDHWM, 1000)
        publisher.bind(f'tcp://127.0.0.1:{args.recording_port}')
        robot = None
        base = [0] * 5
        if args.execute:
            robot = PMACRobotController(pmac)
            cleanup.callback(robot.close)
            robot.safe_boot_and_home()
            base = list(robot.base_positions)
        metadata = {
            'session_id': uuid.uuid4().hex, 'hostname': platform.node(),
            'execute': args.execute, 'source': 'keyboard_continuum_joint',
            'clock': 'time.perf_counter_ns on the same host',
            'joint_names': ['d', 'theta_a', 'phi_a', 'theta_c', 'phi_c'],
            'joint_units': ['m', 'rad', 'rad', 'rad', 'rad'],
            'physical_axis_order': [1, 2, 3, 4, 5], 'base_pulses': base,
            'axis_order': pmac.axis_order, 'axis_signs': pmac.axis_signs,
            'pulses_per_rad': pmac.pulses_per_rad, 'pulses_per_meter': pmac.pulses_per_meter,
            'continuum_config': asdict(config), 'control_hz': args.rate_hz,
            'feedback_hz': args.feedback_hz,
            'joint_reference': 'Cumulative model actuation increments from captured startup motor pose; initial physical shape unknown.',
            'joint_representation': 'd is relative insertion; theta and fixed phi parameterize bending-component increments.',
            'pulse_reference': 'Absolute PMAC counts; base_pulses stores the startup reference.',
            'ik_used': False, 'keyboard_settings': vars(args),
        }
        previous = np.asarray(axis.logical_to_pulses(base, tendon.to_axis_targets(joint)), dtype=float)
        feedback = list(base)
        sequence = feedback_sequence = 0
        feedback_start = feedback_end = 0
        next_feedback = next_print = 0.
        next_call = time.perf_counter()
        keyboard = cleanup.enter_context(KeyboardDevice())
        while not keyboard.stop_requested:
            cycle_ns = time.perf_counter_ns()
            joint = update_joint(joint, set(keyboard.pressed), args, interval)
            target = np.asarray(axis.logical_to_pulses(base, tendon.to_axis_targets(joint)), dtype=float)
            velocities = ((target - previous) / (interval * 1000)).tolist()
            submit_start = time.perf_counter_ns()
            if robot is not None:
                robot.move_pvt_stream(target_pulses=target.astype(int).tolist(),
                                      velocities=velocities, move_time=interval * 1000)
            submit_end = time.perf_counter_ns()
            if time.perf_counter() >= next_feedback:
                feedback_start = time.perf_counter_ns()
                feedback = robot.read_positions() if robot is not None else target.astype(int).tolist()
                feedback_end = time.perf_counter_ns()
                feedback_sequence += 1
                next_feedback = time.perf_counter() + 1. / args.feedback_hz
            message = {
                'kind': 'continuum_recording', 'version': 1, 'metadata': metadata,
                'sequence': sequence, 'cycle_ns': cycle_ns, 'published_ns': time.perf_counter_ns(),
                'submit_start_ns': submit_start, 'submit_end_ns': submit_end,
                'desired_joint': joint.tolist(), 'desired_joint_source': 'joint_keyboard',
                'target_pulses': target.astype(int).tolist(), 'encoder_pulses': list(feedback),
                'target_velocities_counts_ms': velocities, 'segment_duration_ms': interval * 1000,
                'feedback_sequence': feedback_sequence, 'feedback_start_ns': feedback_start,
                'feedback_end_ns': feedback_end, 'holding': bool(np.array_equal(target, previous)),
                'ik_converged': False, 'recenter_count': 0, 'straighten_count': 0, 'straighten_active': False,
            }
            try:
                publisher.send_json(message, flags=zmq.NOBLOCK)
            except zmq.Again:
                pass
            sequence += 1
            previous = target
            if time.perf_counter() >= next_print:
                print(f'd={joint[0]*1000:.2f} mm, theta A/C={np.degrees(joint[[1,3]])} deg', flush=True)
                next_print = time.perf_counter() + 1.
            next_call += interval
            time.sleep(max(0., next_call - time.perf_counter()))
            next_call = max(next_call, time.perf_counter())


if __name__ == '__main__':
    main()
