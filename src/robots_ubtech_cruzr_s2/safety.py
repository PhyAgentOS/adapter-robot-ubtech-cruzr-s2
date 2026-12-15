# SPDX-License-Identifier: Apache-2.0
"""Kinematic and safety guards for UBTECH Cruzr S2 full-body control."""

from __future__ import annotations

import math
from typing import Mapping

from robots_ubtech_cruzr_s2.config import (
    GRIPPER_JOINTS,
    LIFTER_JOINTS,
    WHEEL_RADIUS_M,
    WHEEL_TRACK_M,
)

DEFAULT_MAX_TORSO_PITCH_RAD = 0.25


def validate_finite(label: str, value: float) -> float:
    fval = float(value)
    if not math.isfinite(fval):
        raise ValueError(f"{label} must be finite, got {value!r}")
    return fval


def compute_lifter_squat_angles(squat_rad: float) -> dict[str, float]:
    """Return coupled 3-DOF lifter angles keeping the torso upright (`q1 + q2 + q3 == 0`).

    In `cruzr_s2_v1.urdf`, `lifter_pitch_1`, `lifter_pitch_2`, and `lifter_pitch_3`
    share the same pitch axis `(0, -1, 0)`. Setting `(q1, q2, q3) = (+s, -2s, +s)`
    lowers the torso vertically while holding pitch net angle at 0 rad.
    """
    s = max(-0.45, min(0.65, validate_finite("squat_rad", squat_rad)))
    return {
        "lifter_pitch_1_joint": s,
        "lifter_pitch_2_joint": -2.0 * s,
        "lifter_pitch_3_joint": s,
    }


def compute_differential_wheel_rates(vx_mps: float, wz_rps: float) -> tuple[float, float]:
    """Convert planar body twist `(vx, wz)` into `(omega_left, omega_right)` in rad/s.

    Both `driving_wheel_left_joint` and `driving_wheel_right_joint` have world axis
    `[0, +1, 0]` at `q=0`, so positive angular rate rolls both wheels forward (`+X`).
    """
    vx = validate_finite("vx_mps", vx_mps)
    wz = validate_finite("wz_rps", wz_rps)
    half_track = 0.5 * WHEEL_TRACK_M
    v_left = vx - wz * half_track
    v_right = vx + wz * half_track
    return (v_left / WHEEL_RADIUS_M, v_right / WHEEL_RADIUS_M)


def check_coupled_constraints(
    positions: Mapping[str, float],
    *,
    max_torso_pitch_rad: float = DEFAULT_MAX_TORSO_PITCH_RAD,
) -> list[str]:
    """Check coupled full-body safety invariants; returns list of violation messages."""
    violations: list[str] = []
    if all(j in positions for j in LIFTER_JOINTS):
        net_pitch = (
            float(positions["lifter_pitch_1_joint"])
            + float(positions["lifter_pitch_2_joint"])
            + float(positions["lifter_pitch_3_joint"])
        )
        if abs(net_pitch) > max_torso_pitch_rad + 1e-6:
            violations.append(
                f"lifter net torso pitch |q1+q2+q3|={abs(net_pitch):.3f} rad exceeds {max_torso_pitch_rad:.3f} rad"
            )
    return violations


def project_coupled_constraints(
    positions: Mapping[str, float],
    *,
    max_torso_pitch_rad: float = DEFAULT_MAX_TORSO_PITCH_RAD,
) -> dict[str, float]:
    """Project `lifter_pitch_3_joint` so torso net pitch stays within `[-max_torso_pitch_rad, +max_torso_pitch_rad]`."""
    out = {k: validate_finite(k, v) for k, v in positions.items()}
    if all(j in out for j in LIFTER_JOINTS):
        q1 = out["lifter_pitch_1_joint"]
        q2 = out["lifter_pitch_2_joint"]
        q3 = out["lifter_pitch_3_joint"]
        net = q1 + q2 + q3
        if abs(net) > max_torso_pitch_rad:
            clamped_net = math.copysign(max_torso_pitch_rad, net)
            out["lifter_pitch_3_joint"] = max(-1.5708, min(1.5708, clamped_net - q1 - q2))
    return out


def apply_step_guard(
    current: Mapping[str, float],
    target: Mapping[str, float],
    *,
    max_joint_step_rad: float,
    max_gripper_step_m: float,
    mode: str = "clamp",
) -> dict[str, float]:
    """Limit single-tick joint displacement to prevent sudden jumps."""
    guarded: dict[str, float] = {}
    gripper_set = set(GRIPPER_JOINTS)
    for name, tgt in target.items():
        cur = float(current.get(name, tgt))
        delta = float(tgt) - cur
        lim = max_gripper_step_m if name in gripper_set else max_joint_step_rad
        if abs(delta) > lim:
            if mode == "reject":
                raise ValueError(
                    f"Joint {name!r} step {delta:+.4f} exceeds guard limit {lim:.4f}"
                )
            guarded[name] = cur + math.copysign(lim, delta)
        else:
            guarded[name] = float(tgt)
    return guarded
