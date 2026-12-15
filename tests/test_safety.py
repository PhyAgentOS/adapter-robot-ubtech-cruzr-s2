# SPDX-License-Identifier: Apache-2.0
"""Unit tests for Cruzr S2 kinematic and safety invariants."""

from __future__ import annotations

import math
import unittest

from robots_ubtech_cruzr_s2.safety import (
    apply_step_guard,
    check_coupled_constraints,
    compute_differential_wheel_rates,
    compute_lifter_squat_angles,
    project_coupled_constraints,
    validate_finite,
)


class TestCruzrS2Safety(unittest.TestCase):
    def test_coupled_lifter_squat_keeps_torso_vertical(self) -> None:
        sq = compute_lifter_squat_angles(0.40)
        net = sq["lifter_pitch_1_joint"] + sq["lifter_pitch_2_joint"] + sq["lifter_pitch_3_joint"]
        self.assertAlmostEqual(net, 0.0, places=6)
        self.assertEqual(check_coupled_constraints(sq), [])

    def test_project_coupled_constraints_clamps_excessive_torso_pitch(self) -> None:
        bad = {
            "lifter_pitch_1_joint": 0.60,
            "lifter_pitch_2_joint": 0.00,
            "lifter_pitch_3_joint": 0.40,
        }
        self.assertTrue(len(check_coupled_constraints(bad, max_torso_pitch_rad=0.25)) > 0)
        proj = project_coupled_constraints(bad, max_torso_pitch_rad=0.25)
        self.assertEqual(check_coupled_constraints(proj, max_torso_pitch_rad=0.25), [])

    def test_differential_drive_kinematics(self) -> None:
        wl, wr = compute_differential_wheel_rates(0.266, 0.0)
        self.assertAlmostEqual(wl, 2.0, places=5)
        self.assertAlmostEqual(wr, 2.0, places=5)
        wl_t, wr_t = compute_differential_wheel_rates(0.0, 1.0)
        self.assertAlmostEqual(wl_t, -wr_t, places=5)
        self.assertGreater(wr_t, 0.0)  # +wz turns left -> right wheel forward

    def test_step_guard_clamp_and_reject(self) -> None:
        clamped = apply_step_guard(
            {"head_yaw_joint": 0.0, "L_finger1_joint": 0.0},
            {"head_yaw_joint": 1.0, "L_finger1_joint": -0.04},
            max_joint_step_rad=0.10,
            max_gripper_step_m=0.01,
            mode="clamp",
        )
        self.assertAlmostEqual(clamped["head_yaw_joint"], 0.10)
        self.assertAlmostEqual(clamped["L_finger1_joint"], -0.01)

        with self.assertRaises(ValueError):
            apply_step_guard(
                {"head_yaw_joint": 0.0},
                {"head_yaw_joint": 1.0},
                max_joint_step_rad=0.10,
                max_gripper_step_m=0.01,
                mode="reject",
            )

    def test_validate_finite_rejects_nan_and_inf(self) -> None:
        with self.assertRaises(ValueError):
            validate_finite("x", math.nan)
        with self.assertRaises(ValueError):
            validate_finite("x", math.inf)


if __name__ == "__main__":
    unittest.main()
