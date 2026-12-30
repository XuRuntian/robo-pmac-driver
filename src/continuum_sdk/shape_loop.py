"""Adapt paired live shape packets to the driver's existing position + tool-axis goals."""

from pathlib import Path
import time

import numpy as np
import yaml

from .control.pose_feedback import FeedbackConfig, GoalLimiter, PoseCompensator
from .control.visual_state import joint_vector
from .transport.shape_feedback import ShapeInbox, subscribe


def configure_feedback(args):
    """Resolve and validate the optional interface before opening hardware."""
    if getattr(args, "shape_feedback", "off") == "off":
        return None
    if not args.acquisition_port:
        args.acquisition_port = 5559
    if not 1 <= args.shape_feedback_port <= 65535 or args.shape_feedback_port in (
        args.acquisition_port,
        args.command_port,
        args.state_port,
        args.visual_state_port,
        5560,
    ):
        raise ValueError("Use a distinct live shape feedback port (5560 is replay only)")
    values = {}
    if args.shape_feedback_config:
        values = yaml.safe_load(Path(args.shape_feedback_config).read_text(encoding="utf-8"))
        if not isinstance(values, dict):
            raise ValueError("Expected a feedback configuration mapping")
    return FeedbackConfig(**values)


class ShapeLoop:
    def __init__(self, mode, config, socket, run_ns, interface, ik, motor_model):
        if mode not in ("observe", "active"):
            raise ValueError("Expected observe or active")
        self.mode = mode
        self.socket = socket
        self.dt = 1.0 / interface.control_hz
        self.ik = ik
        self.motor_model = motor_model
        self.inbox = ShapeInbox(run_ns, ik.geometry.base_offset, config.max_age_ms, config.max_skew_ms)
        self.compensator = PoseCompensator(config)
        self.limiter = GoalLimiter(interface.command, interface.frame, self.dt)
        self.reset()

    @classmethod
    def connect(cls, context, cleanup, args, config, run_ns, interface, ik, motor_model):
        socket = subscribe(context, args.shape_feedback_port)
        cleanup.callback(socket.close)
        return cls(args.shape_feedback, config, socket, run_ns, interface, ik, motor_model)

    def reset(self):
        self.inbox.reset()
        self.compensator.reset()
        self.limiter.reset()
        self.diagnostic = dict(mode=self.mode, state="waiting")

    def _sample(self, now_ns):
        last = self.inbox.latest
        obs = self.inbox.poll(self.socket, now_ns)
        c = self.compensator
        if self.inbox.latest is None:
            c.invalidate()
            return self.inbox.status
        if obs is not None:
            if last and (
                obs.stream != last.stream or obs.image_ns - last.image_ns > self.inbox.max_age_ns
            ):
                c.invalidate()
            # Pass an explicit encoder pose: never mutate the committed IK seed.
            q = joint_vector(obs.axes, self.motor_model)
            # fk_tip clamps solver candidates. A clipped physical measurement
            # would turn the limit violation into a fictitious model bias.
            geometry = self.ik.geometry
            cap_a, cap_c = geometry.curvature_caps(q[0])
            if not geometry.d_min <= q[0] <= geometry.d_max or q[1] > cap_a or q[3] > cap_c:
                c.invalidate()
                return "encoder_out_of_range"
            p, r = self.ik.fk_tip(np.asarray(q))
            try:
                if not c.observe(obs.position, obs.axis, p, r[:, 2]):
                    return "jump"
            except ValueError:
                c.invalidate()
                return "bad_axis"
        return "tracking" if c.reference is not None else "initializing"

    def sync_hold_origin(self, center_p, center_r, p, z):
        # Stop-priority folds the last correction into the held operator target.
        # Clear it here so it cannot be applied twice upon resuming.
        self.limiter.sync(center_p, center_r, p, z)
        self.compensator.reset()

    def hold(self, *, now_ns=None):
        # Acquire a fresh reference at rest (startup/R/H). Never slew a goal in hold.
        state = self._sample(time.perf_counter_ns() if now_ns is None else now_ns)
        self.diagnostic = dict(mode=self.mode, state="holding", observation=state)

    def correct(self, center_p, center_r, p_goal, z_goal, *, now_ns=None):
        now_ns = time.perf_counter_ns() if now_ns is None else now_ns
        state = self._sample(now_ns)
        c = self.compensator
        candidate = c.step(p_goal, z_goal, self.dt)
        p, z = self.limiter.apply(center_p, center_r, *candidate)
        obs = self.inbox.latest
        self.diagnostic = dict(
            mode=self.mode,
            state=state,
            sequence=obs.sequence if obs else None,
            feedback_sequence=obs.feedback_sequence if obs else None,
            age_ms=(now_ns - obs.image_ns) / 1e6 if obs else None,
            position_bias_m=c.previous.position.tolist() if c.previous else None,
            swing_bias_rad=c.previous.swing.tolist() if c.previous else None,
            limited_position_m=c.position.tolist(),
            limited_swing_rad=c.rotation.tolist(),
            candidate_delta_m=(p - p_goal).tolist(),
            candidate_z=None if z is None else z.tolist(),
            nominal_z=None if z_goal is None else z_goal.tolist(),
        )
        return (p, z) if self.mode == "active" else (p_goal, z_goal)
