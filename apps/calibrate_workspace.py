"""Manual per-section joint-command calibration. Default dry-run; no DLS solving.

Execute mode owns PMAC exclusively and uses the existing PLC-reset startup.
No automatic homing, encoder zeroing or return movement. Each jog is bounded.
"""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import time
import threading
import queue

import numpy as np

from continuum_sdk.control.axis_mapper import ContinuumAxisMapper
from continuum_sdk.control.rotary_target_guard import RotaryTargetGuard
from continuum_sdk.control.workspace_calibration import (
    boundary_joint, calculate_scales, new_record, positive,
)
from continuum_sdk.core.config_loader import load_continuum_config
from continuum_sdk.core.factory import build_continuum_ik, build_tendon_mapper
from continuum_sdk.core.interface_config import load_robot_interface_config
from pmac_sdk.controller.robot_api import PMACRobotController
from pmac_sdk.core.config_model import PMACConfig


def plan_jog(start, end, tendon, axes, base, guard, *, duration=1., rate=50):
    """Precheck the whole bounded jog. Zero endpoint speeds avoid idle overshoot."""
    dt = 1. / rate
    steps = max(1, math.ceil(duration * rate))
    previous = axes.logical_to_pulses(base, tendon.to_axis_targets(start))
    frames = []
    for n in range(1, steps + 1):
        t = n / steps
        blend = t*t*(3-2*t)
        u = start + blend * (end-start)
        pulses = axes.logical_to_pulses(base, tendon.to_axis_targets(u))
        guard.check(previous, pulses, [0.]*5, [0.]*5, dt)
        if pulses[axes.axis_order[4]] != previous[axes.axis_order[4]]:
            raise ValueError('Calibration must keep insertion fixed.')
        frames.append(pulses)
        previous = pulses
    return frames


def stable_feedback(robot, target, tolerance, *, keepalive=None):
    if robot is None:
        return list(target)
    if keepalive is not None:
        keepalive()
    a = robot.read_positions()
    if keepalive is None:
        time.sleep(.1)
    else:
        # Stability sampling must not suspend the controller's PVT watchdog.
        deadline = time.perf_counter() + .1
        while time.perf_counter() < deadline:
            keepalive()
            time.sleep(min(.02, max(0., deadline-time.perf_counter())))
    b = robot.read_positions()
    if keepalive is not None:
        keepalive()
    if (not any(a) or not any(b)
            or any(abs(x-y) > tolerance for x,y in zip(a,b))
            or any(abs(x-y) > tolerance for x,y in zip(b,target))):
        raise ValueError('Feedback is not stable/near target; wait and retry recording.')
    return list(b)


HELP = '''Commands (Enter after each command):
  select A 0       choose A/C, local phi 0/90/180/270; only from neutral
  + / -           one bounded bend increment/decrement; wait for completion
  record          manually confirm observed usable boundary
  truncated       model cap reached without confirming physical boundary
  zero            explicitly return selected section to neutral
  save            save observations at neutral; incomplete records stay unusable
  quit            exit at current position; no automatic return
Directions are local phi, NOT assumed WORLD up/down/left/right.
This records joint COMMAND range, not actual angles or a validated safe workspace.'''


class CalibrationSession:
    """One owner for hardware and observations, shared by console and GUI."""

    def __init__(self, args):
        positive(args.margin, 'margin', 1)
        positive(args.step_rad, 'step-rad', .05)
        if args.reference_tolerance_pulses < 0:
            raise ValueError('Reference tolerance must be nonnegative.')
        if args.execute and not args.confirm_neutral:
            raise ValueError('Execute requires confirmation of physical neutral.')
        self.args = args
        self.cfg = load_continuum_config(args.config)
        self.interface = load_robot_interface_config(args.interface_config)
        self.pmac = PMACConfig(ip=args.pmac_ip)
        self.axes = ContinuumAxisMapper(self.pmac.pulses_per_rad, self.pmac.pulses_per_meter,
                                        self.pmac.axis_order, self.pmac.axis_signs)
        self.tendon = build_tendon_mapper(self.cfg)
        self.geometry = build_continuum_ik(self.cfg).geometry
        self.guard = RotaryTargetGuard(self.axes, self.interface.rotary_target_stop_rad_s)
        self.robot = None
        self.stop_requested = threading.Event()
        self.selected = None
        self.feedback = None
        self.closed = False
        self.faulted = False

    def open(self):
        try:
            if self.args.execute:
                self.robot = PMACRobotController(self.pmac)
                self.robot.safe_boot_and_home()
                neutral = stable_feedback(self.robot, self.robot.base_positions,
                                           self.args.reference_tolerance_pulses)
            else:
                neutral = list(self.interface.initial_position.reference_pulses or [0]*5)
            if self.stop_requested.is_set():
                raise InterruptedError('Session ended during startup.')
            self.neutral = neutral
            self.base = neutral.copy()
            if self.interface.initial_position.insertion_zero_pulses is not None:
                self.base[self.axes.axis_order[4]] = self.interface.initial_position.insertion_zero_pulses
            self.d = self.axes.pulses_to_logical(self.base, neutral)[4]
            if not self.geometry.d_min <= self.d <= self.geometry.d_max:
                raise ValueError('Startup insertion outside model bounds.')
            self.record = new_record(self.cfg, self.interface, self.pmac, neutral, self.d,
                                     self.args.margin, self.args.reference_tolerance_pulses,
                                     simulated=not self.args.execute)
            self.current = np.array([self.d, 0., 0., 0., 0.])
            self.feedback = neutral.copy() if self.robot is not None else None
        except BaseException:
            self.close()
            raise

    def close(self):
        self.stop_requested.set()
        self.closed = True
        if self.robot is not None:
            robot, self.robot = self.robot, None
            robot.close()

    def ensure_active(self):
        if self.closed or self.faulted or self.stop_requested.is_set():
            raise InterruptedError('Session ended; start a new session before moving.')

    def is_neutral(self):
        return self.current[1] == 0 and self.current[3] == 0

    def target(self):
        return self.axes.logical_to_pulses(self.base, self.tendon.to_axis_targets(self.current))

    def keepalive(self):
        """Hold the last joint target without IK or new motion input."""
        self.ensure_active()
        if self.robot is not None:
            try:
                self.robot.move_pvt_stream(target_pulses=self.target(), velocities=[0.]*5, move_time=20.)
            except BaseException:
                self.faulted = True
                self.close()
                raise

    def select(self, segment, direction):
        self.ensure_active()
        if not self.is_neutral():
            raise ValueError('Return to neutral before changing section/direction.')
        self.current = boundary_joint(self.d, segment, direction, 0.)
        self.selected = segment, direction

    def jog(self, operation):
        self.ensure_active()
        if self.selected is None:
            raise ValueError('Select a section/direction first.')
        if operation not in ('+', '-', 'zero'):
            raise ValueError('Invalid jog operation.')
        segment, direction = self.selected
        i = 1 if segment == 'A' else 3
        cap = self.geometry.curvature_caps(self.d)[0 if segment == 'A' else 1]
        theta = (0. if operation == 'zero' else float(np.clip(
            self.current[i] + (self.args.step_rad if operation == '+' else -self.args.step_rad), 0, cap)))
        end = boundary_joint(self.d, segment, direction, theta)
        duration = 1.
        if operation == 'zero' and hasattr(self.args, 'motor_deg_per_s'):
            speed = 2. * positive(self.args.motor_deg_per_s, 'motor speed')
            travel = float(np.max(np.abs(
                np.asarray(self.tendon.to_axis_targets(end)[:4]) -
                np.asarray(self.tendon.to_axis_targets(self.current)[:4]))))
            # Smoothstep peak is 1.5 times average; zero-endpoint PVT cubic
            # adds another factor of 1.5. Guard still checks rounded frames.
            duration = max(1., 2.25*travel/math.radians(speed))
        frames = plan_jog(self.current, end, self.tendon, self.axes, self.base, self.guard, duration=duration)
        try:
            for pulses in frames:
                self.ensure_active()
                if self.robot is not None:
                    self.robot.move_pvt_stream(target_pulses=pulses, velocities=[0.]*5, move_time=20.)
                    self.stop_requested.wait(.02)
            self.ensure_active()
        except BaseException:
            # Never continue from a possibly partially executed movement.
            self.faulted = True
            self.close()
            raise
        self.current = end
        self.feedback = None  # A target is not a measured encoder snapshot.

    def capture(self, *, truncated=False):
        self.ensure_active()
        if self.selected is None:
            raise ValueError('Select a section/direction first.')
        segment, direction = self.selected
        theta = float(self.current[1 if segment == 'A' else 3])
        positive(theta, 'boundary angle')
        cap = self.geometry.curvature_caps(self.d)[0 if segment == 'A' else 1]
        target = self.target()
        feedback = stable_feedback(self.robot, target, self.args.reference_tolerance_pulses,
                                   keepalive=self.keepalive if self.robot is not None else None)
        self.ensure_active()
        self.feedback = feedback if self.robot is not None else None
        self.record['boundaries'][f'{segment}:{direction}'] = dict(
            status='model_truncated' if truncated or theta >= cap-1e-9 else 'confirmed',
            theta_rad=theta, joint_command=self.current.tolist(),
            target_pulses=target, feedback_pulses=feedback)
        self.record['scales'] = None

    def hold_tick(self, direction, motor_deg_per_s=5., scale=1., dt=.02):
        """One timed section-jog frame, capped by maximum mapped motor speed.

        Like keyboard_reset_motor, integrate a fixed-rate command, never catch
        up missed wall time. All cubic endpoint velocities are zero so release
        holds the last target without a nonzero-velocity overshoot.
        """
        self.ensure_active()
        if self.selected is None or direction not in (-1, 0, 1):
            raise ValueError('Select a section/direction before continuous motion.')
        positive(motor_deg_per_s, 'motor speed')
        positive(scale, 'speed scale')
        if not math.isfinite(dt) or not .005 < dt <= .5:
            raise ValueError('Invalid continuous jog period.')
        segment, phi = self.selected
        i = 1 if segment == 'A' else 3
        # Fixed-phi joint-to-motor mapping is linear, including A pass-through.
        unit = boundary_joint(self.d, segment, phi, 1.)
        zero = boundary_joint(self.d, segment, phi, 0.)
        gain = float(np.max(np.abs(np.asarray(self.tendon.to_axis_targets(unit)[:4]) -
                                   np.asarray(self.tendon.to_axis_targets(zero)[:4]))))
        positive(gain, 'joint-to-motor gain')
        cap = self.geometry.curvature_caps(self.d)[0 if segment == 'A' else 1]
        theta = float(np.clip(self.current[i] + direction * math.radians(motor_deg_per_s)*scale*dt/gain, 0, cap))
        end = boundary_joint(self.d, segment, phi, theta)
        target = self.axes.logical_to_pulses(self.base, self.tendon.to_axis_targets(end))
        previous = self.target()
        self.guard.check(previous, target, [0.]*5, [0.]*5, dt)
        if target[self.axes.axis_order[4]] != previous[self.axes.axis_order[4]]:
            raise ValueError('Calibration must keep insertion fixed.')
        try:
            self.ensure_active()
            if self.robot is not None:
                self.robot.move_pvt_stream(target_pulses=target, velocities=[0.]*5, move_time=dt*1000)
        except BaseException:
            self.faulted = True
            self.close()
            raise
        self.current = end
        self.feedback = None

    def save(self, path):
        self.ensure_active()
        if not self.is_neutral():
            raise ValueError('Return to neutral and verify before saving.')
        feedback = stable_feedback(self.robot, self.neutral, self.args.reference_tolerance_pulses,
                                   keepalive=self.keepalive if self.robot is not None else None)
        self.ensure_active()
        self.feedback = feedback if self.robot is not None else None
        reason = None
        try:
            self.record['scales'] = list(calculate_scales(self.record, self.cfg))
        except ValueError as exc:
            self.record['scales'] = None
            reason = str(exc)
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open('x', encoding='utf-8') as stream:
            json.dump(self.record, stream, indent=2, allow_nan=False)
        return reason

    def snapshot(self):
        import copy
        return dict(current=self.current.tolist(), selected=self.selected, target=self.target(),
                    feedback=self.feedback, neutral=self.neutral.copy(),
                    caps=self.geometry.curvature_caps(self.d), record=copy.deepcopy(self.record))


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='config/continuum.yaml')
    parser.add_argument('--interface-config', default='config/robot_interface.yaml')
    parser.add_argument('--pmac-ip', default='192.168.0.200')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--confirm-neutral', action='store_true',
                        help='Operator confirms current physical pose is the intended straight neutral.')
    parser.add_argument('--margin', type=float, required=True)
    parser.add_argument('--reference-tolerance-pulses', type=int, required=True,
                        help='Explicit encoder tolerance for recording and later startup checks.')
    parser.add_argument('--step-rad', type=float, default=.02)
    parser.add_argument('--output', type=Path, required=True)
    return parser.parse_args(argv)


def read_command(session):
    """Console input blocks only a reader thread; PMAC stays on the owner thread."""
    result = queue.Queue(maxsize=1)
    def read():
        try:
            result.put((input('calibration> '), None))
        except BaseException as exc:
            result.put((None, exc))
    threading.Thread(target=read, name='calibration-input', daemon=True).start()
    while True:
        try:
            line, error = result.get(timeout=.02)
            if error is not None:
                raise error
            return line.strip().split()
        except queue.Empty:
            session.keepalive()


def main(argv=None):
    args = parse_args(argv)
    if args.output.exists():
        raise ValueError('Output already exists; choose a new file.')
    session = CalibrationSession(args)
    print('Logical -> physical mapping: ' + ', '.join(
        f'{name} -> #{session.axes.axis_order[i]+1} sign {session.axes.axis_signs[i]:+d}'
        for i,name in enumerate(('alpha1','alpha2','alpha3','alpha4','d'))))
    print('Stop driver/teleoperation before execute. Execute uses existing PLC-reset startup.')
    with ExitStack() as cleanup:
        cleanup.callback(session.close)
        session.open()
        print(HELP)
        print(f'Insertion fixed at {session.d*1000:.3f} mm; neutral encoder={session.neutral}')
        while True:
            command = read_command(session)
            if not command:
                continue
            try:
                op = command[0]
                if op == 'quit':
                    return
                if op == 'select' and len(command) == 3:
                    session.select(command[1], int(command[2]))
                elif op in ('+', '-', 'zero') and len(command) == 1:
                    session.jog(op)
                    print(f'Command={session.current.tolist()} | target={session.target()}')
                elif op in ('record', 'truncated') and len(command) == 1:
                    session.capture(truncated=op == 'truncated')
                    print('Recorded: ' + session.record['boundaries'][
                        f'{session.selected[0]}:{session.selected[1]}']['status'])
                elif op == 'save' and len(command) == 1:
                    reason = session.save(args.output)
                    if reason:
                        print(f'Observations only; NOT loadable: {reason}')
                    print(f'Saved {args.output.resolve()} | scales={session.record["scales"]}; review before enabling.')
                else:
                    raise ValueError('Unknown command.\n' + HELP)
            except (ValueError, FileExistsError) as exc:
                if session.closed:
                    raise
                print(f'Rejected: {exc}')


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print('\nExited; no automatic return.')
