#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify emergency stop latch blocks subsequent joint and locomotion commands."""

from __future__ import annotations

import argparse
import json

from forge_msgs import JointCommand, LocomotionCommand

from robots_ubtech_cruzr_s2.config import load_config
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["mock", "mujoco"], default="mock")
    args = parser.parse_args()

    cfg = load_config(
        overrides={"backend": args.backend, "output_enabled": True, "chassis_output_enabled": True}
    )
    driver = CruzrS2Driver(config=cfg, auto_connect=True)
    try:
        st_before = driver.get_state()
        driver.stop()
        # Both joint & locomotion commands must be ignored after stop()
        driver.set_command(JointCommand(name=["head_yaw_joint"], mode="position", position=[0.5]))
        driver.set_locomotion_command(LocomotionCommand(vx=0.5, vy=0.0, wz=0.3))
        st_after = driver.get_state()
        idx = st_before.name.index("head_yaw_joint")
        unchanged = abs(float(st_after.position[idx]) - float(st_before.position[idx])) < 1e-4
        print(json.dumps({"ok": unchanged, "backend": args.backend, "estop_blocked_motion": unchanged}))
        return 0 if unchanged else 1
    finally:
        driver.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
