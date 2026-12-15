#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Dora 1.x end_effector_test node (§9.2): cycles left & right PGC parallel grippers open/closed."""

from __future__ import annotations

import json

from dora import Node
from forge_msgs import JointCommand, JointState

from robots_ubtech_cruzr_s2.config import GRIPPER_JOINTS, PGC_CLOSED_M, PGC_OPEN_M


def main() -> int:
    node = Node()
    toggles = 0
    last_fingers: dict[str, float] = {}
    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] != "INPUT":
            continue
        if event["id"] == "state":
            st = JointState.from_arrow(event["value"])
            by_name = dict(zip(st.name, st.position))
            last_fingers = {n: round(float(by_name.get(n, 0.0)), 5) for n in GRIPPER_JOINTS}
        elif event["id"] == "tick":
            toggles += 1
            pos = PGC_OPEN_M if toggles % 2 == 1 else PGC_CLOSED_M
            cmd = JointCommand(name=list(GRIPPER_JOINTS), mode="position", position=[pos] * len(GRIPPER_JOINTS))
            node.send_output("action", cmd.to_arrow())
            if toggles <= 3:
                print(json.dumps({"event": "end_effector_cmd", "count": toggles, "target_m": pos}), flush=True)
    print(json.dumps({"summary": "end_effector_test_done", "commands_sent": toggles, "last_fingers_m": last_fingers}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
