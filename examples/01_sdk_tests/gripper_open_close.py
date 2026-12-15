#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Open and close both left and right PGC parallel grippers."""

from __future__ import annotations

import argparse
import json

from forge_msgs import JointCommand

from robots_ubtech_cruzr_s2.config import GRIPPER_JOINTS, PGC_CLOSED_M, PGC_OPEN_M, load_config
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["mock", "mujoco", "bridge"], default="mujoco")
    parser.add_argument("--confirm-real", action="store_true")
    args = parser.parse_args()

    allow = args.backend != "bridge" or args.confirm_real
    cfg = load_config(overrides={"backend": args.backend, "output_enabled": allow})
    driver = CruzrS2Driver(config=cfg, auto_connect=True)
    try:
        if not allow:
            print(json.dumps({"mode": "dry_run", "grippers": list(GRIPPER_JOINTS)}))
            return 0
        results = {}
        for phase, pos in (("open", PGC_OPEN_M), ("close", PGC_CLOSED_M)):
            cmd = JointCommand(name=list(GRIPPER_JOINTS), mode="position", position=[pos] * len(GRIPPER_JOINTS))
            for _ in range(15):
                driver.set_command(cmd)
                st = driver.get_state()
            results[phase] = {n: round(float(st.position[st.name.index(n)]), 5) for n in GRIPPER_JOINTS}
        print(json.dumps({"ok": True, "backend": args.backend, **results}))
    finally:
        driver.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
