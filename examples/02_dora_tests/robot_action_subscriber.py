#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Dora 1.x robot_action_subscriber harness (§9.2): consumes JointState & publishes JointCommand + LocomotionCommand."""

from __future__ import annotations

import json
import math

from dora import Node
from forge_msgs import JointCommand, JointState, LocomotionCommand

from robots_ubtech_cruzr_s2.config import CRUZR_S2_ACTUATOR_ORDER, CRUZR_S2_STANDBY_POSE


def main() -> int:
    node = Node()
    states_seen = 0
    cmds_sent = 0
    last_head_yaw = 0.0
    last_wheel_l = 0.0

    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] != "INPUT":
            continue
        if event["id"] == "state":
            st = JointState.from_arrow(event["value"])
            states_seen += 1
            by_name = dict(zip(st.name, st.position))
            last_head_yaw = float(by_name.get("head_yaw_joint", 0.0))
            last_wheel_l = float(by_name.get("driving_wheel_left_joint", 0.0))
            if states_seen <= 3 or states_seen % 20 == 0:
                print(
                    json.dumps(
                        {
                            "event": "joint_state",
                            "count": states_seen,
                            "dof": len(st.name),
                            "head_yaw_rad": round(last_head_yaw, 4),
                            "wheel_l_rad": round(last_wheel_l, 4),
                        }
                    ),
                    flush=True,
                )
        elif event["id"] == "tick":
            cmds_sent += 1
            pos = dict(CRUZR_S2_STANDBY_POSE)
            phase = 0.25 * math.sin(cmds_sent * 0.4)
            pos["head_yaw_joint"] = phase
            pos["L_shoulder_pitch_joint"] = -0.35 + 0.15 * math.sin(cmds_sent * 0.4)
            pos["R_shoulder_pitch_joint"] = -0.35 + 0.15 * math.sin(cmds_sent * 0.4)
            cmd = JointCommand(
                name=list(CRUZR_S2_ACTUATOR_ORDER),
                mode="position",
                position=[pos[n] for n in CRUZR_S2_ACTUATOR_ORDER],
            )
            node.send_output("action", cmd.to_arrow())
            node.send_output("locomotion_command", LocomotionCommand(vx=0.20, vy=0.0, wz=0.15).to_arrow())
            if cmds_sent <= 3:
                print(json.dumps({"event": "action_sent", "count": cmds_sent, "head_yaw_rad": round(phase, 3)}), flush=True)

    print(
        json.dumps(
            {
                "summary": "robot_action_subscriber_done",
                "states_received": states_seen,
                "commands_sent": cmds_sent,
                "final_head_yaw_rad": round(last_head_yaw, 4),
                "final_wheel_l_rad": round(last_wheel_l, 4),
            }
        ),
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
