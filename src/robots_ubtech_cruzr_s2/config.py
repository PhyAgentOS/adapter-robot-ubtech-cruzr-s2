# SPDX-License-Identifier: Apache-2.0
"""UBTECH Cruzr S2 (cruzr_s2_v1) 26-DOF joint specifications and YAML configuration."""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal, Mapping

import yaml

BackendKind = Literal["mock", "mujoco", "bridge"]
SafetyProfile = Literal["safe", "urdf_full"]
StepGuardMode = Literal["clamp", "reject"]

# Verified mechanical geometry from assets/urdf/cruzr_s2_v1.urdf & assets/mjcf/cruzr_s2.xml
WHEEL_RADIUS_M = 0.133
WHEEL_TRACK_M = 0.540  # left y=+0.270 m, right y=-0.270 m
BASE_ELEVATION_M = 0.133
PGC_OPEN_M = -0.035
PGC_CLOSED_M = 0.0


@dataclass(frozen=True)
class JointLimitSpec:
    """Hardware-verified joint specification from assets/urdf/cruzr_s2_v1.urdf."""

    name: str
    group: str
    kind: Literal["revolute", "prismatic"]
    urdf_min: float
    urdf_max: float
    safe_min: float
    safe_max: float
    max_velocity: float
    max_effort: float
    world_axis_q0: tuple[float, float, float]
    position_unit: str = "radians"


# Canonical full-body 26-joint order matching assets/mjcf/cruzr_s2.xml actuators.
CRUZR_S2_JOINT_SPECS: tuple[JointLimitSpec, ...] = (
    # Mobile differential-drive wheels (2)
    JointLimitSpec("driving_wheel_left_joint",  "wheels", "revolute", -1e9, 1e9, -1000.0, 1000.0, 15.0, 1000.0, (0.0, 1.0, 0.0)),
    JointLimitSpec("driving_wheel_right_joint", "wheels", "revolute", -1e9, 1e9, -1000.0, 1000.0, 15.0, 1000.0, (0.0, 1.0, 0.0)),
    # Articulated 3-DOF lifter + waist yaw (4)
    JointLimitSpec("lifter_pitch_1_joint", "lifter_waist", "revolute", -1.5708, 1.5708, -0.55, 0.75, 1.2, 600.0, (0.0, -1.0, 0.0)),
    JointLimitSpec("lifter_pitch_2_joint", "lifter_waist", "revolute", -2.6180, 2.6180, -1.50, 1.10, 1.2, 500.0, (0.0, -1.0, 0.0)),
    JointLimitSpec("lifter_pitch_3_joint", "lifter_waist", "revolute", -1.5708, 1.5708, -0.55, 0.75, 1.2, 400.0, (0.0, -1.0, 0.0)),
    JointLimitSpec("waist_yaw_joint",      "lifter_waist", "revolute", -2.9671, 2.9671, -2.60, 2.60, 1.5, 300.0, (0.0, 0.0, -1.0)),
    # Head pan-tilt (2)
    JointLimitSpec("head_yaw_joint",   "head", "revolute", -1.6580, 1.6580, -1.40, 1.40, 3.1416, 4.5, (0.0, 0.0, 1.0)),
    JointLimitSpec("head_pitch_joint", "head", "revolute", -0.7854, 0.5236, -0.65, 0.45, 3.1416, 4.5, (0.0, -1.0, 0.0)),
    # Left 7-DOF arm (7)
    JointLimitSpec("L_shoulder_pitch_joint", "left_arm", "revolute", -2.8623, 2.8623, -2.40, 2.40, 3.1416, 80.0, (0.0, -0.985, -0.174)),
    JointLimitSpec("L_shoulder_roll_joint",  "left_arm", "revolute", -1.8850, 0.1222, -1.75, 0.05, 3.1416, 80.0, (-1.0, 0.0, 0.0)),
    JointLimitSpec("L_shoulder_yaw_joint",   "left_arm", "revolute", -2.9322, 2.9322, -2.60, 2.60, 3.1416, 45.0, (0.0, 0.174, -0.985)),
    JointLimitSpec("L_elbow_roll_joint",     "left_arm", "revolute", -2.6529, 0.0349, -2.45, 0.00, 3.1416, 45.0, (1.0, 0.0, 0.0)),
    JointLimitSpec("L_elbow_yaw_joint",      "left_arm", "revolute", -2.9322, 2.9322, -2.60, 2.60, 3.1416, 20.0, (0.0, 0.174, -0.985)),
    JointLimitSpec("L_wrist_pitch_joint",    "left_arm", "revolute", -1.6580, 1.6580, -1.50, 1.50, 3.1416, 20.0, (0.0, -0.985, -0.174)),
    JointLimitSpec("L_wrist_roll_joint",     "left_arm", "revolute", -2.0245, 2.0245, -1.90, 1.90, 3.1416, 20.0, (-1.0, 0.0, 0.0)),
    # Left PGC parallel gripper (2 prismatic fingers, negative = open)
    JointLimitSpec("L_finger1_joint", "left_gripper", "prismatic", -0.1000, 0.1000, -0.038, 0.0, 0.25, 30.0, (-1.0, 0.0, 0.0), position_unit="meters"),
    JointLimitSpec("L_finger2_joint", "left_gripper", "prismatic", -0.1000, 0.1000, -0.038, 0.0, 0.25, 30.0, (1.0, 0.0, 0.0), position_unit="meters"),
    # Right 7-DOF arm (7)
    JointLimitSpec("R_shoulder_pitch_joint", "right_arm", "revolute", -2.8623, 2.8623, -2.40, 2.40, 3.1416, 80.0, (0.0, 0.985, -0.174)),
    JointLimitSpec("R_shoulder_roll_joint",  "right_arm", "revolute", -1.8850, 0.1222, -1.75, 0.05, 3.1416, 80.0, (1.0, 0.0, 0.0)),
    JointLimitSpec("R_shoulder_yaw_joint",   "right_arm", "revolute", -2.9322, 2.9322, -2.60, 2.60, 3.1416, 45.0, (0.0, -0.174, -0.985)),
    JointLimitSpec("R_elbow_roll_joint",     "right_arm", "revolute", -2.6529, 0.0349, -2.45, 0.00, 3.1416, 45.0, (-1.0, 0.0, 0.0)),
    JointLimitSpec("R_elbow_yaw_joint",      "right_arm", "revolute", -2.9322, 2.9322, -2.60, 2.60, 3.1416, 20.0, (0.0, -0.174, -0.985)),
    JointLimitSpec("R_wrist_pitch_joint",    "right_arm", "revolute", -1.6580, 1.6580, -1.50, 1.50, 3.1416, 20.0, (0.0, 0.985, -0.174)),
    JointLimitSpec("R_wrist_roll_joint",     "right_arm", "revolute", -2.0245, 2.0245, -1.90, 1.90, 3.1416, 20.0, (1.0, 0.0, 0.0)),
    # Right PGC parallel gripper (2 prismatic fingers, negative = open)
    JointLimitSpec("R_finger1_joint", "right_gripper", "prismatic", -0.1000, 0.1000, -0.038, 0.0, 0.25, 30.0, (1.0, 0.0, 0.0), position_unit="meters"),
    JointLimitSpec("R_finger2_joint", "right_gripper", "prismatic", -0.1000, 0.1000, -0.038, 0.0, 0.25, 30.0, (-1.0, 0.0, 0.0), position_unit="meters"),
)

CRUZR_S2_ACTUATOR_ORDER: tuple[str, ...] = tuple(s.name for s in CRUZR_S2_JOINT_SPECS)
CRUZR_S2_SPECS_MAP: dict[str, JointLimitSpec] = {s.name: s for s in CRUZR_S2_JOINT_SPECS}
WHEEL_JOINTS: tuple[str, ...] = ("driving_wheel_left_joint", "driving_wheel_right_joint")
GRIPPER_JOINTS: tuple[str, ...] = ("L_finger1_joint", "L_finger2_joint", "R_finger1_joint", "R_finger2_joint")
LIFTER_JOINTS: tuple[str, ...] = ("lifter_pitch_1_joint", "lifter_pitch_2_joint", "lifter_pitch_3_joint")

# Neutral collision-free standing standby pose (arms gently abducted, grippers half-open)
CRUZR_S2_STANDBY_POSE: dict[str, float] = {
    name: (
        -0.12 if name in ("L_shoulder_roll_joint", "R_shoulder_roll_joint") else
        -0.25 if name in ("L_elbow_roll_joint", "R_elbow_roll_joint") else
        -0.020 if name in GRIPPER_JOINTS else
        0.0
    )
    for name in CRUZR_S2_ACTUATOR_ORDER
}


def build_forge_actuator_specs(profile: SafetyProfile = "safe") -> list[Any]:
    """Build `forge_robot.ActuatorSpec` list for all 26 Cruzr S2 joints."""
    from forge_robot import ActuatorSpec

    specs = []
    for s in CRUZR_S2_JOINT_SPECS:
        lo = s.safe_min if profile == "safe" else s.urdf_min
        hi = s.safe_max if profile == "safe" else s.urdf_max
        kind = "linear" if s.kind == "prismatic" else "revolute"
        specs.append(
            ActuatorSpec(
                name=s.name,
                kind=kind,
                mode="position",
                position_unit=s.position_unit,
                velocity_unit="m/s" if s.kind == "prismatic" else "rad/s",
                effort_unit="N" if s.kind == "prismatic" else "Nm",
                min_position=lo,
                max_position=hi,
                max_velocity=s.max_velocity,
                max_effort=s.max_effort,
            )
        )
    return specs


def build_locomotion_spec(
    max_vx: float = 0.8,
    max_wz: float = 1.0,
) -> Any:
    """Build `forge_robot.LocomotionSpec` for Cruzr S2 differential-drive base."""
    from forge_robot import LocomotionSpec

    return LocomotionSpec(
        max_vx=max_vx,
        max_vy=0.0,
        max_wz=max_wz,
        allow_lateral=False,
    )


@dataclass
class CruzrS2NodeConfig:
    """Runtime configuration for `CruzrS2Driver` and the Forge 2 Dora node."""

    backend: BackendKind = "mock"
    safety_profile: SafetyProfile = "safe"
    output_enabled: bool = False
    chassis_output_enabled: bool = False
    step_guard_mode: StepGuardMode = "clamp"
    max_joint_step_rad: float = 0.20
    max_gripper_step_m: float = 0.015
    max_torso_pitch_rad: float = 0.25
    max_vx_mps: float = 0.8
    max_wz_rps: float = 1.0
    control_dt_sec: float = 0.02
    bridge_host: str = "192.168.100.10"
    bridge_port: int = 18080
    timeout_sec: float = 2.0
    mjcf_path: str = "assets/mjcf/scene.xml"
    active_joints: list[str] = field(default_factory=lambda: list(CRUZR_S2_ACTUATOR_ORDER))

    def resolved_mjcf_path(self) -> Path:
        p = Path(self.mjcf_path)
        if p.is_absolute():
            return p
        env_assets = os.environ.get("CRUZR_S2_ASSETS_DIR")
        if env_assets:
            # Handle both "assets/mjcf/scene.xml" and "mjcf/scene.xml"
            rel = p.relative_to("assets") if p.parts and p.parts[0] == "assets" else p
            cand = (Path(env_assets) / rel).resolve()
            if cand.is_file():
                return cand
        for base in (Path(__file__).resolve().parents[1], Path(__file__).resolve().parents[2]):
            cand = (base / p).resolve()
            if cand.is_file():
                return cand
        return (Path(__file__).resolve().parents[2] / p).resolve()


def _as_bool(val: Any, default: bool) -> bool:
    if val is None:
        return default
    if isinstance(val, bool):
        return val
    return str(val).strip().lower() in {"1", "true", "yes", "on"}


def load_config(config_path: str | Path | None = None, overrides: Mapping[str, Any] | None = None) -> CruzrS2NodeConfig:
    """Load `CruzrS2NodeConfig` from YAML + environment + explicit overrides."""
    raw: dict[str, Any] = {}
    env_path = os.environ.get("CRUZR_S2_CONFIG")
    target = Path(config_path) if config_path else (Path(env_path) if env_path else None)
    if target is not None and target.is_file():
        loaded = yaml.safe_load(target.read_text(encoding="utf-8")) or {}
        if not isinstance(loaded, dict):
            raise ValueError(f"Expected YAML mapping in {target}")
        raw.update(loaded)

    robot_blk = raw.get("robot", {}) if isinstance(raw.get("robot"), dict) else {}
    safety_blk = raw.get("safety", {}) if isinstance(raw.get("safety"), dict) else {}
    loco_blk = raw.get("locomotion", {}) if isinstance(raw.get("locomotion"), dict) else {}
    bridge_blk = raw.get("bridge", {}) if isinstance(raw.get("bridge"), dict) else {}
    sim_blk = raw.get("simulation", {}) if isinstance(raw.get("simulation"), dict) else {}

    cfg = CruzrS2NodeConfig(
        backend=str(raw.get("backend", robot_blk.get("backend", os.environ.get("CRUZR_S2_BACKEND", "mock")))),  # type: ignore[arg-type]
        safety_profile=str(safety_blk.get("profile", raw.get("safety_profile", "safe"))),  # type: ignore[arg-type]
        output_enabled=_as_bool(
            os.environ.get("CRUZR_S2_OUTPUT_ENABLED", safety_blk.get("output_enabled", raw.get("output_enabled"))),
            False,
        ),
        chassis_output_enabled=_as_bool(
            os.environ.get("CRUZR_S2_CHASSIS_OUTPUT_ENABLED", safety_blk.get("chassis_output_enabled", raw.get("chassis_output_enabled"))),
            False,
        ),
        step_guard_mode=str(safety_blk.get("step_guard_mode", "clamp")),  # type: ignore[arg-type]
        max_joint_step_rad=float(safety_blk.get("max_joint_step_rad", 0.20)),
        max_gripper_step_m=float(safety_blk.get("max_gripper_step_m", 0.015)),
        max_torso_pitch_rad=float(safety_blk.get("max_torso_pitch_rad", 0.25)),
        max_vx_mps=float(loco_blk.get("max_vx_mps", 0.8)),
        max_wz_rps=float(loco_blk.get("max_wz_rps", 1.0)),
        control_dt_sec=float(robot_blk.get("control_dt_sec", 0.02)),
        bridge_host=str(bridge_blk.get("host", "192.168.100.10")),
        bridge_port=int(bridge_blk.get("port", 18080)),
        timeout_sec=float(bridge_blk.get("timeout_sec", 2.0)),
        mjcf_path=str(sim_blk.get("mjcf_path", "assets/mjcf/scene.xml")),
    )

    if overrides:
        for k, v in overrides.items():
            if v is not None and hasattr(cfg, k):
                setattr(cfg, k, v)

    if cfg.backend not in {"mock", "mujoco", "bridge"}:
        raise ValueError(f"Unsupported backend: {cfg.backend!r}")
    if cfg.safety_profile not in {"safe", "urdf_full"}:
        raise ValueError(f"Unsupported safety_profile: {cfg.safety_profile!r}")
    return cfg
