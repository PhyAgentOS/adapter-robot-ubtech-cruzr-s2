#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Differential-drive mobile base LocomotionCommand test (vx, wz -> wheel rates)."""

from __future__ import annotations

import argparse
import json

from forge_msgs import LocomotionCommand

from robots_ubtech_cruzr_s2.config import load_config
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["mock", "mujoco", "bridge"], default="mujoco")
    parser.add_argument("--confirm-real", action="store_true")
    args = parser.parse_args()

    allow = args.backend != "bridge" or args.confirm_real
    cfg = load_config(overrides={"backend": args.backend, "chassis_output_enabled": allow})
    driver = CruzrS2Driver(config=cfg, auto_connect=True)
    try:
        st0 = driver.get_state()
        q0_l, q0_r = float(st0.position[0]), float(st0.position[1])
        if not allow:
            print(json.dumps({"mode": "dry_run", "wheel_q0": [round(q0_l, 4), round(q0_r, 4)]}))
            return 0
        # Forward drive then in-place yaw turn
        for vx, wz in ((0.40, 0.0), (0.0, 0.50), (0.0, 0.0)):
            cmd = LocomotionCommand(vx=vx, vy=0.0, wz=wz)
            for _ in range(10):
                driver.set_locomotion_command(cmd)
                st = driver.get_state()
        print(
            json.dumps(
                {
                    "ok": True,
                    "backend": args.backend,
                    "wheel_q0_rad": [round(q0_l, 4), round(q0_r, 4)],
                    "wheel_q1_rad": [round(float(st.position[0]), 4), round(float(st.position[1]), 4)],
                }
            )
        )
    finally:
        driver.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
