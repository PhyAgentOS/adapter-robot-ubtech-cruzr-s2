# SPDX-License-Identifier: Apache-2.0
"""Forge 2.x full-body robot driver for UBTECH Cruzr S2 (`BaseRobotDriver` + `LocomotionRobotDriver`)."""

from __future__ import annotations

import logging
from typing import Any

from forge_msgs import JointCommand, JointState, LocomotionCommand
from forge_robot import (
    BaseRobotDriver,
    LocomotionRobotDriver,
    clip_and_validate_locomotion_command,
    clip_and_validate_position_command,
    specs_by_name,
)

from robots_ubtech_cruzr_s2.config import (
    CRUZR_S2_ACTUATOR_ORDER,
    CruzrS2NodeConfig,
    build_forge_actuator_specs,
    build_locomotion_spec,
)
from robots_ubtech_cruzr_s2.safety import (
    apply_step_guard,
    project_coupled_constraints,
    validate_finite,
)
from robots_ubtech_cruzr_s2.transport import (
    BridgeCruzrS2Transport,
    CruzrS2Transport,
    MockCruzrS2Transport,
    MujocoCruzrS2Transport,
)

logger = logging.getLogger(__name__)


def _create_transport(config: CruzrS2NodeConfig) -> CruzrS2Transport:
    if config.backend == "mock":
        return MockCruzrS2Transport(dt=config.control_dt_sec)
    if config.backend == "mujoco":
        return MujocoCruzrS2Transport(mjcf_path=config.resolved_mjcf_path(), dt=config.control_dt_sec)
    if config.backend == "bridge":
        return BridgeCruzrS2Transport(
            host=config.bridge_host,
            port=config.bridge_port,
            timeout_sec=config.timeout_sec,
        )
    raise ValueError(f"Unsupported backend: {config.backend!r}")


class CruzrS2Driver(BaseRobotDriver, LocomotionRobotDriver):
    """Full-body 26-DOF Forge 2 driver for UBTECH Cruzr S2.

    Safety guarantees:
      - `output_enabled=False` and `chassis_output_enabled=False` by default.
      - Every `JointCommand` is validated for finiteness, clipped against
        `forge_robot.ActuatorSpec` limits, projected onto the coupled lifter
        upright invariant (`|q1 + q2 + q3| <= max_torso_pitch_rad`), and
        step-guarded relative to the current measured state.
      - `LocomotionCommand` is clipped via `forge_robot.LocomotionSpec`
        (`allow_lateral=False` for differential drive) and gated by
        `chassis_output_enabled`.
    """

    def __init__(
        self,
        config: CruzrS2NodeConfig | None = None,
        *,
        transport: CruzrS2Transport | None = None,
        auto_connect: bool = False,
    ) -> None:
        self.config = config or CruzrS2NodeConfig()
        self._transport = transport or _create_transport(self.config)
        self._specs = specs_by_name(build_forge_actuator_specs(self.config.safety_profile))
        self._loco_spec = build_locomotion_spec(
            max_vx=self.config.max_vx_mps,
            max_wz=self.config.max_wz_rps,
        )
        self._joint_order = list(self.config.active_joints or CRUZR_S2_ACTUATOR_ORDER)
        self._connected = False
        self._estop = False
        self._last_positions: dict[str, float] = {}
        if auto_connect:
            self.connect()

    @property
    def joint_order(self) -> list[str]:
        return list(self._joint_order)

    def connect(self) -> None:
        self._transport.connect()
        self._connected = True
        self._estop = False
        snap = self._transport.read_state()
        self._last_positions = dict(snap.positions)
        logger.info(
            "[robots-ubtech-cruzr-s2] connected backend=%s joints=%d output_enabled=%s chassis_output_enabled=%s",
            self.config.backend,
            len(self._joint_order),
            self.config.output_enabled,
            self.config.chassis_output_enabled,
        )

    def disconnect(self) -> None:
        try:
            self._transport.disconnect()
        finally:
            self._connected = False
            logger.info("[robots-ubtech-cruzr-s2] disconnected")

    def stop(self) -> None:
        """Issue immediate stop and latch emergency-stop gate."""
        self._estop = True
        self._transport.stop()
        logger.warning("[robots-ubtech-cruzr-s2] emergency stop issued and latched")

    def get_state(self) -> JointState:
        if not self._connected:
            raise RuntimeError("CruzrS2Driver is not connected")
        snap = self._transport.read_state()
        self._last_positions = dict(snap.positions)
        return JointState(
            name=list(self._joint_order),
            position=[float(snap.positions.get(n, 0.0)) for n in self._joint_order],
            velocity=[float(snap.velocities.get(n, 0.0)) for n in self._joint_order],
            effort=[float(snap.efforts.get(n, 0.0)) for n in self._joint_order],
        )

    def set_command(self, command: JointCommand) -> None:
        if not self._connected:
            raise RuntimeError("CruzrS2Driver is not connected")
        if self._estop:
            logger.warning("[robots-ubtech-cruzr-s2] command ignored: emergency stop latched")
            return
        if not self.config.output_enabled:
            logger.debug("[robots-ubtech-cruzr-s2] command gated: output_enabled=false")
            return

        # 1. Validate & clip against Forge 2 ActuatorSpec hardware/safe limits
        clipped = clip_and_validate_position_command(command, self._specs)
        target_map: dict[str, float] = {}
        for name, pos in zip(clipped.name, clipped.position or []):
            target_map[name] = validate_finite(f"joint[{name}]", pos)

        # 2. Merge with current state to project coupled lifter upright constraint
        merged = dict(self._last_positions)
        merged.update(target_map)
        projected = project_coupled_constraints(
            merged, max_torso_pitch_rad=self.config.max_torso_pitch_rad
        )
        filtered = {k: projected[k] for k in target_map}

        # 3. Step guard against sudden jumps
        guarded = apply_step_guard(
            self._last_positions,
            filtered,
            max_joint_step_rad=self.config.max_joint_step_rad,
            max_gripper_step_m=self.config.max_gripper_step_m,
            mode=self.config.step_guard_mode,
        )
        self._transport.send_joint_positions(guarded)

    def set_locomotion_command(self, command: LocomotionCommand) -> None:
        if not self._connected:
            raise RuntimeError("CruzrS2Driver is not connected")
        if self._estop:
            logger.warning("[robots-ubtech-cruzr-s2] locomotion ignored: emergency stop latched")
            return
        if not self.config.chassis_output_enabled:
            logger.debug("[robots-ubtech-cruzr-s2] locomotion gated: chassis_output_enabled=false")
            return
        clipped = clip_and_validate_locomotion_command(command, self._loco_spec)
        self._transport.send_base_twist(
            validate_finite("locomotion.vx", clipped.vx),
            validate_finite("locomotion.vy", clipped.vy),
            validate_finite("locomotion.wz", clipped.wz),
        )
