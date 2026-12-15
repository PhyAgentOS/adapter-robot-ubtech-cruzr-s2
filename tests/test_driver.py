# SPDX-License-Identifier: Apache-2.0
"""Unit tests for CruzrS2Driver (Forge 2 BaseRobotDriver + LocomotionRobotDriver)."""

from __future__ import annotations

import unittest

from forge_msgs import JointCommand, LocomotionCommand
from forge_robot import BaseRobotDriver, LocomotionRobotDriver

from robots_ubtech_cruzr_s2.config import (
    CRUZR_S2_ACTUATOR_ORDER,
    CRUZR_S2_STANDBY_POSE,
    load_config,
)
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver


class TestCruzrS2Driver(unittest.TestCase):
    def test_defaults_are_safe_disabled(self) -> None:
        cfg = load_config()
        self.assertEqual(cfg.backend, "mock")
        self.assertFalse(cfg.output_enabled)
        self.assertFalse(cfg.chassis_output_enabled)
        self.assertEqual(len(cfg.active_joints), 26)

    def test_implements_forge_robot_protocols(self) -> None:
        drv = CruzrS2Driver(config=load_config(), auto_connect=True)
        try:
            self.assertIsInstance(drv, BaseRobotDriver)
            self.assertIsInstance(drv, LocomotionRobotDriver)
            st = drv.get_state()
            self.assertEqual(list(st.name), list(CRUZR_S2_ACTUATOR_ORDER))
            self.assertEqual(len(st.position), 26)
        finally:
            drv.disconnect()

    def test_output_gating_and_safe_clipping_and_estop(self) -> None:
        # 1. With output disabled, commands do not alter state
        drv_ro = CruzrS2Driver(config=load_config(overrides={"backend": "mock", "output_enabled": False}), auto_connect=True)
        try:
            st0 = drv_ro.get_state()
            drv_ro.set_command(JointCommand(name=["head_yaw_joint"], mode="position", position=[0.5]))
            st1 = drv_ro.get_state()
            self.assertEqual(st0.position, st1.position)
        finally:
            drv_ro.disconnect()

        # 2. With output enabled, extreme target is clipped & step-guarded; estop latches
        cfg = load_config(
            overrides={
                "backend": "mock",
                "output_enabled": True,
                "chassis_output_enabled": True,
                "max_joint_step_rad": 0.15,
            }
        )
        drv = CruzrS2Driver(config=cfg, auto_connect=True)
        try:
            drv.set_command(JointCommand(name=["head_yaw_joint"], mode="position", position=[9.0]))
            st = drv.get_state()
            idx = st.name.index("head_yaw_joint")
            self.assertAlmostEqual(st.position[idx], 0.15, places=4)

            # Differential locomotion spins wheels proportionally
            drv.set_locomotion_command(LocomotionCommand(vx=0.50, vy=0.99, wz=0.0))
            st2 = drv.get_state()
            self.assertGreater(st2.position[0], 0.0)
            self.assertAlmostEqual(st2.position[0], st2.position[1], places=5)

            # Emergency stop blocks further motion
            drv.stop()
            pos_before = list(drv.get_state().position)
            drv.set_command(JointCommand(name=["head_yaw_joint"], mode="position", position=[-0.5]))
            drv.set_locomotion_command(LocomotionCommand(vx=0.50, vy=0.0, wz=0.50))
            self.assertEqual(drv.get_state().position, pos_before)
        finally:
            drv.disconnect()

    def test_mujoco_backend_closed_loop(self) -> None:
        try:
            import mujoco  # noqa: F401
        except ImportError:
            self.skipTest("mujoco not installed")
        cfg = load_config(
            overrides={
                "backend": "mujoco",
                "output_enabled": True,
                "chassis_output_enabled": True,
                "max_joint_step_rad": 0.30,
            }
        )
        drv = CruzrS2Driver(config=cfg, auto_connect=True)
        try:
            cmd = JointCommand(name=["head_yaw_joint"], mode="position", position=[0.25])
            for _ in range(15):
                drv.set_command(cmd)
                st = drv.get_state()
            idx = st.name.index("head_yaw_joint")
            self.assertGreater(st.position[idx], 0.10)
            self.assertEqual(len(CRUZR_S2_STANDBY_POSE), 26)
        finally:
            drv.disconnect()


if __name__ == "__main__":
    unittest.main()
