#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Read-only 26-DOF full-body state sampling via CruzrS2Driver."""

from __future__ import annotations

import argparse
import json
import time

from robots_ubtech_cruzr_s2.config import load_config
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["mock", "mujoco", "bridge"], default="mujoco")
    parser.add_argument("--samples", type=int, default=3)
    parser.add_argument("--interval", type=float, default=0.05)
    args = parser.parse_args()

    cfg = load_config(overrides={"backend": args.backend, "output_enabled": False, "chassis_output_enabled": False})
    driver = CruzrS2Driver(config=cfg, auto_connect=True)
    try:
        for i in range(1, args.samples + 1):
            st = driver.get_state()
            print(
                json.dumps(
                    {
                        "sample": i,
                        "backend": args.backend,
                        "joint_count": len(st.name),
                        "sample_joints": {
                            k: round(float(v), 4)
                            for k, v in list(zip(st.name, st.position))[:8]
                        },
                        "left_arm_rad": [round(float(x), 4) for x in st.position[8:15]],
                        "right_arm_rad": [round(float(x), 4) for x in st.position[17:24]],
                    }
                )
            )
            if i < args.samples:
                time.sleep(args.interval)
    finally:
        driver.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
