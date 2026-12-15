#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Dora state monitor verifying 26-DOF JointState reception from cruzr_s2_driver."""

from __future__ import annotations

import json

from dora import Node
from forge_msgs import JointState


def main() -> int:
    node = Node()
    count = 0
    last_head_yaw = 0.0
    last_wheel_l = 0.0
    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] == "INPUT" and event["id"] == "state":
            st = JointState.from_arrow(event["value"])
            count += 1
            by_name = dict(zip(st.name, st.position))
            last_head_yaw = float(by_name.get("head_yaw_joint", 0.0))
            last_wheel_l = float(by_name.get("driving_wheel_left_joint", 0.0))
            if count <= 3 or count % 15 == 0:
                print(
                    json.dumps(
                        {
                            "event": "joint_state",
                            "count": count,
                            "dof": len(st.name),
                            "head_yaw_rad": round(last_head_yaw, 4),
                            "wheel_l_rad": round(last_wheel_l, 4),
                            "l_shoulder_pitch_rad": round(float(by_name.get("L_shoulder_pitch_joint", 0.0)), 4),
                        }
                    ),
                    flush=True,
                )
    print(
        json.dumps(
            {
                "summary": "state_sink_done",
                "states_received": count,
                "final_head_yaw_rad": round(last_head_yaw, 4),
                "final_wheel_l_rad": round(last_wheel_l, 4),
            }
        ),
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
