from __future__ import annotations

import math

from continuum_sdk.control.tendon_mapper import ContinuumTendonMapper
from continuum_sdk.core.config import ContinuumConfig
from continuum_sdk.kinematics.dls_ik import DLSIK
from continuum_sdk.kinematics.geometry import ContinuumGeometry
from continuum_sdk.kinematics.joint_motor_model import TDRCJointMotorModel


def build_continuum_ik(cfg: ContinuumConfig, *, bend_limit_scales=(1.0, 1.0)) -> DLSIK:
    # Explicit per-instance policy; never change shared geometry/configuration.
    if (len(bend_limit_scales) != 2 or any(
            isinstance(k, bool) or not math.isfinite(k) or not 0 < k <= 1
            for k in bend_limit_scales)):
        raise ValueError('Bend limit scales must contain two finite values in (0, 1].')
    geometry = ContinuumGeometry(
        s_s=cfg.geometry.s_s,
        s_a=cfg.geometry.s_a,
        s_c=cfg.geometry.s_c,
        h_bc=cfg.geometry.h_bc,
        h_de=cfg.geometry.h_de,
        theta_a_max=cfg.geometry.theta_a_max_rad * bend_limit_scales[0],
        theta_c_max=cfg.geometry.theta_c_max_rad * bend_limit_scales[1],
        d_min=cfg.geometry.d_min_m,
        d_max=cfg.geometry.d_max_m,
        use_sheath=cfg.geometry.use_sheath,
        base_offset=cfg.geometry.base_offset_m,
    )

    ik = DLSIK(geometry=geometry, task_mode=cfg.ik.task_mode)
    ik.lmbda = cfg.ik.lambda_damping
    ik.alpha = cfg.ik.alpha
    ik.pos_tol = cfg.ik.pos_tol_m
    ik.dir_tol = cfg.ik.dir_tol
    ik.ori_tol = cfg.ik.ori_tol_rad
    ik.eps_j = cfg.ik.jacobian_eps
    ik.w_pos = cfg.ik.position_weight
    ik.w_dir = cfg.ik.direction_weight
    ik.w_ori = cfg.ik.orientation_weight
    ik.line_search_steps = cfg.ik.line_search_steps
    ik.gradient_fallback_step = cfg.ik.gradient_fallback_step
    ik.step_limit_enabled = cfg.ik.step_limit_enabled
    ik.max_du = cfg.ik.max_delta_u
    return ik


def build_tendon_mapper(cfg: ContinuumConfig) -> ContinuumTendonMapper:
    return ContinuumTendonMapper(
        hole_radius=cfg.actuation.hole_radius_m,
        spool_diameter=cfg.actuation.spool_diameter_m,
        motor_model=TDRCJointMotorModel(
            hole_radius=cfg.actuation.hole_radius_m,
            spool_diameter=cfg.actuation.spool_diameter_m,
            phi_a_sign=cfg.actuation.phi_a_sign,
            phi_c_sign=cfg.actuation.phi_c_sign,
        ),
    )
