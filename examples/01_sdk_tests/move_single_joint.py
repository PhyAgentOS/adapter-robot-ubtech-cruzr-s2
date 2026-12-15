#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Minimal single-joint command test with strict hardware safety gate."""

from __future__ import annotations

import argparse
import json

from forge_msgs import JointCommand

from robots_ubtech_cruzr_s2.config import CRUZR_S2_ACTUATOR_ORDER, load_config
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["mock", "mujoco", "bridge"], default="mujoco")
    parser.add_argument("--joint", default="head_yaw_joint", choices=list(CRUZR_S2_ACTUATOR_ORDER))
    parser.add_argument("--delta", type=float, default=0.10, help="Relative step in rad (or m for fingers)")
    parser.add_argument("--steps", type=int, default=15)
    parser.add_argument("--confirm-real", action="store_true", help="Required for bridge (real hardware) motion")
    args = parser.parse_args()

    allow = args.backend != "bridge" or args.confirm_real
    cfg = load_config(overrides={"backend": args.backend, "output_enabled": allow})
    driver = CruzrS2Driver(config=cfg, auto_connect=True)
    try:
        st0 = driver.get_state()
        idx = st0.name.index(args.joint)
        start = float(st0.position[idx])
        target = start + args.delta
        if not allow:
            print(json.dumps({"mode": "dry_run", "joint": args.joint, "start": round(start, 4), "target": round(target, 4)}))
            return 0
        cmd = JointCommand(name=[args.joint], mode="position", position=[target])
        for _ in range(args.steps):
            driver.set_command(cmd)
            st = driver.get_state()
        achieved = float(st.position[idx])
        print(
            json.dumps(
                {
                    "ok": True,
                    "backend": args.backend,
                    "joint": args.joint,
                    "start": round(start, 4),
                    "target": round(target, 4),
                    "achieved": round(achieved, 4),
                }
            )
        )
    finally:
        driver.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
