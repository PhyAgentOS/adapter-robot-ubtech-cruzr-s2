#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Safe-range sweep across all 26 Cruzr S2 joints via CruzrS2Driver."""

from __future__ import annotations

import argparse
import json

from forge_msgs import JointCommand

from robots_ubtech_cruzr_s2.config import (
    CRUZR_S2_JOINT_SPECS,
    CRUZR_S2_STANDBY_POSE,
    LIFTER_JOINTS,
    WHEEL_JOINTS,
    load_config,
)
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver
from robots_ubtech_cruzr_s2.safety import compute_lifter_squat_angles


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["mock", "mujoco", "bridge"], default="mock")
    parser.add_argument("--confirm-real", action="store_true")
    args = parser.parse_args()

    allow = args.backend != "bridge" or args.confirm_real
    cfg = load_config(overrides={"backend": args.backend, "output_enabled": allow, "max_joint_step_rad": 0.4})
    driver = CruzrS2Driver(config=cfg, auto_connect=True)
    try:
        if not allow:
            print(json.dumps({"mode": "dry_run", "joints": len(CRUZR_S2_JOINT_SPECS)}))
            return 0
        tested = 0
        for spec in CRUZR_S2_JOINT_SPECS:
            base = CRUZR_S2_STANDBY_POSE[spec.name]
            if spec.name in WHEEL_JOINTS:
                waypoints = [base + 0.5, base - 0.5, base]
            elif spec.name in LIFTER_JOINTS:
                # Sweep coupled upright lifter posture
                for s in (0.25, -0.10, 0.0):
                    sq = compute_lifter_squat_angles(s)
                    cmd = JointCommand(name=list(sq.keys()), mode="position", position=list(sq.values()))
                    for _ in range(6):
                        driver.set_command(cmd)
                        driver.get_state()
                tested += 1
                continue
            else:
                lo = max(spec.safe_min, base - 0.30) if spec.kind == "revolute" else spec.safe_min
                hi = min(spec.safe_max, base + 0.30) if spec.kind == "revolute" else spec.safe_max
                waypoints = [lo, hi, base]
            for wp in waypoints:
                cmd = JointCommand(name=[spec.name], mode="position", position=[wp])
                for _ in range(6):
                    driver.set_command(cmd)
                    driver.get_state()
            tested += 1
        print(json.dumps({"ok": True, "backend": args.backend, "joints_swept": tested}))
    finally:
        driver.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
