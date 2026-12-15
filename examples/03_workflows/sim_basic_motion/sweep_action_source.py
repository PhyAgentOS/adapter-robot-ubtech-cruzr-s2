#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Dora 1.x closed-loop full-body waypoint source for Cruzr S2 MuJoCo simulation."""

from __future__ import annotations

import json

from dora import Node
from forge_msgs import JointCommand, JointState, LocomotionCommand

from robots_ubtech_cruzr_s2.config import CRUZR_S2_ACTUATOR_ORDER, CRUZR_S2_STANDBY_POSE
from robots_ubtech_cruzr_s2.safety import compute_lifter_squat_angles


def _build_waypoints() -> list[tuple[str, dict[str, float], tuple[float, float]]]:
    wps: list[tuple[str, dict[str, float], tuple[float, float]]] = []

    p = dict(CRUZR_S2_STANDBY_POSE)
    wps.append(("standby", dict(p), (0.0, 0.0)))

    p = dict(CRUZR_S2_STANDBY_POSE)
    p.update(compute_lifter_squat_angles(0.25))
    wps.append(("lifter_squat", p, (0.25, 0.0)))

    p = dict(CRUZR_S2_STANDBY_POSE)
    p["waist_yaw_joint"] = 0.45
    p["head_yaw_joint"] = -0.35
    wps.append(("waist_and_head", p, (0.0, 0.40)))

    p = dict(CRUZR_S2_STANDBY_POSE)
    p["L_shoulder_roll_joint"] = -0.55
    p["L_elbow_roll_joint"] = -0.85
    p["L_finger1_joint"] = -0.036
    p["L_finger2_joint"] = -0.036
    wps.append(("left_arm_and_gripper", p, (0.0, 0.0)))

    p = dict(CRUZR_S2_STANDBY_POSE)
    p["R_shoulder_roll_joint"] = -0.55
    p["R_elbow_roll_joint"] = -0.85
    p["R_finger1_joint"] = -0.036
    p["R_finger2_joint"] = -0.036
    wps.append(("right_arm_and_gripper", p, (0.0, 0.0)))

    return wps


def main() -> int:
    node = Node()
    waypoints = _build_waypoints()
    wp_idx = 0
    sent = 0
    states_seen = 0
    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] != "INPUT":
            continue
        if event["id"] == "state":
            st = JointState.from_arrow(event["value"])
            states_seen += 1
            if states_seen in (1, 40, 80):
                print(
                    json.dumps(
                        {
                            "event": "sim_state",
                            "count": states_seen,
                            "dof": len(st.name),
                            "waist_yaw": round(float(st.position[5]), 4),
                            "l_elbow": round(float(st.position[11]), 4),
                        }
                    ),
                    flush=True,
                )
        elif event["id"] == "tick":
            label, qmap, (vx, wz) = waypoints[wp_idx % len(waypoints)]
            wp_idx += 1
            sent += 1
            cmd = JointCommand(
                name=list(CRUZR_S2_ACTUATOR_ORDER),
                mode="position",
                position=[qmap[n] for n in CRUZR_S2_ACTUATOR_ORDER],
            )
            node.send_output("action", cmd.to_arrow())
            node.send_output("locomotion_command", LocomotionCommand(vx=vx, vy=0.0, wz=wz).to_arrow())
            if sent <= 6:
                print(json.dumps({"event": "sim_waypoint", "index": sent, "label": label}), flush=True)
    print(json.dumps({"summary": "sim_sweep_source_done", "waypoints_sent": sent, "states_seen": states_seen}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
