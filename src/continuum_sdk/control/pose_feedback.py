"""Relative position and tool-axis bias correction, independent of camera, IK and transport."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from continuum_sdk.kinematics.dls_ik import rotvec_to_matrix


@dataclass(frozen=True)
class FeedbackConfig:
    # Initial experiment parameters, not characterized actuator limits.
    position_gain: tuple[float, float, float] = (0.2, 0.2, 0.2)
    tilt_gain: float = 0.2
    max_position_m: float = 0.002
    max_tilt_rad: float = 0.05
    slew_m_s: float = 0.002
    slew_rad_s: float = 0.05
    max_age_ms: float = 120.0
    max_skew_ms: float = 40.0
    jump_m: float = 0.005
    jump_rad: float = 0.20
    settle_samples: int = 3

    def __post_init__(self):
        if not isinstance(self.position_gain, (tuple, list)) or len(self.position_gain) != 3:
            raise ValueError("expected three position gains")
        gains = (*self.position_gain, self.tilt_gain)
        limits = (
            self.max_position_m,
            self.max_tilt_rad,
            self.slew_m_s,
            self.slew_rad_s,
            self.max_age_ms,
            self.max_skew_ms,
            self.jump_m,
            self.jump_rad,
        )
        if (
            any(type(x) not in (float, int) or not math.isfinite(x) for x in (*gains, *limits))
            or not all(0 <= x <= 1 for x in gains)
            or min(limits) <= 0
            or self.max_tilt_rad >= math.pi / 2
            or self.jump_rad >= math.pi
            or type(self.settle_samples) is not int
            or self.settle_samples < 1
        ):
            raise ValueError("invalid pose feedback gains, limits or sample count")


@dataclass(frozen=True)
class Bias:
    position: np.ndarray
    swing: np.ndarray


def swing(a, b):
    """Shortest rotation vector from unit axis a to b in their common frame."""
    v = np.cross(a, b)
    n = np.linalg.norm(v)
    dot = float(a @ b)
    if n < 1e-9:
        if dot < 0:
            raise ValueError("ambiguous antipodal tool axes")
        return np.zeros(3)
    return v * (math.atan2(n, dot) / n)


def limit(v, maximum):
    norm = np.linalg.norm(v)
    return v if norm <= maximum else v * (maximum / norm)


class PoseCompensator:
    """Observe once per image. Advance bounded compensation once per control cycle."""

    def __init__(self, config: FeedbackConfig):
        self.cfg = config
        self.reset()

    def reset(self):
        self.reference = self.previous = None
        self.position = np.zeros(3)
        self.rotation = np.zeros(3)
        self.count = 0

    def invalidate(self):
        # Keep the applied correction for a rate-limited exit, discard the reference.
        self.reference = self.previous = None
        self.count = 0

    def observe(self, p, z, encoder_p, encoder_z):
        current = Bias(p - encoder_p, swing(encoder_z, z))
        if self.previous is not None and (
            np.linalg.norm(current.position - self.previous.position) > self.cfg.jump_m
            or np.linalg.norm(current.swing - self.previous.swing) > self.cfg.jump_rad
        ):
            self.invalidate()
            return False
        self.previous = current
        self.count += 1
        if self.reference is None and self.count >= self.cfg.settle_samples:
            self.reference = current
        return True

    def target(self, z_goal):
        if self.reference is None:
            return np.zeros(3), np.zeros(3)
        c, r = self.previous, self.reference
        position = -np.asarray(self.cfg.position_gain) * (c.position - r.position)
        # E takes the nominal axis to the observed axis. Undo the change E_k E_0^T
        # in robot coordinates. Only its effect on the requested axis matters.
        tilt = np.zeros(3)
        if z_goal is not None and self.cfg.tilt_gain:
            inverse = rotvec_to_matrix(r.swing) @ rotvec_to_matrix(-c.swing)
            tilt = self.cfg.tilt_gain * swing(z_goal, inverse @ z_goal)
        return limit(position, self.cfg.max_position_m), limit(tilt, self.cfg.max_tilt_rad)

    def step(self, p_goal, z_goal, dt):
        try:
            position, rotation = self.target(z_goal)
        except ValueError:
            self.invalidate()
            position, rotation = np.zeros(3), np.zeros(3)
        self.position += limit(position - self.position, dt * self.cfg.slew_m_s)
        self.rotation += limit(rotation - self.rotation, dt * self.cfg.slew_rad_s)
        z = None if z_goal is None else rotvec_to_matrix(self.rotation) @ z_goal
        return p_goal + self.position, z


class GoalLimiter:
    """Limit the combined goal using the driver's mapped Cartesian budgets."""

    def __init__(self, command, frame, dt):
        def mapped(values, order):
            return np.array([values["xyz".index(axis)] for axis in order], dtype=float)

        self.p_cap = mapped(command.max_delta_m, frame.translation_map)
        self.dp = mapped(command.max_speed_m_s, frame.translation_map) * dt
        caps = [np.inf if x is None else x for x in command.max_rotation_delta_rad]
        self.r_cap = mapped(caps, frame.rotation_map)[:2]
        self.dr = mapped(command.max_angular_speed_rad_s, frame.rotation_map)[:2] * dt
        self.reset()

    def reset(self):
        self.last_p = np.zeros(3)
        self.last_r = np.zeros(2)

    def sync(self, center_p, center_r, p, z):
        """Stop-priority mode replaces the operator goal with the committed FK."""
        self.last_p = p - center_p
        try:
            self.last_r = swing(np.array([0.0, 0.0, 1.0]), center_r.T @ z)[:2]
        except ValueError:
            self.last_r = np.array([np.pi, 0.0])

    def apply(self, center_p, center_r, p, z):
        offset = np.clip(p - center_p, -self.p_cap, self.p_cap)
        self.last_p += np.clip(offset - self.last_p, -self.dp, self.dp)
        if z is None:
            return center_p + self.last_p, None
        # Same two tilt coordinates as the operator, relative to the recenter pose.
        try:
            tilt = swing(np.array([0.0, 0.0, 1.0]), center_r.T @ z)[:2]
        except ValueError:
            tilt = self.last_r
        tilt = np.clip(tilt, -self.r_cap, self.r_cap)
        self.last_r += np.clip(tilt - self.last_r, -self.dr, self.dr)
        return center_p + self.last_p, center_r @ rotvec_to_matrix(np.r_[self.last_r, 0.0])[:, 2]
