#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Dora 1.x safety clipper node enforcing Cruzr S2 safe limits & coupled lifter constraint."""

from __future__ import annotations

import json

from dora import Node
from forge_msgs import JointCommand
from forge_robot import clip_and_validate_position_command, specs_by_name

from robots_ubtech_cruzr_s2.config import build_forge_actuator_specs
from robots_ubtech_cruzr_s2.safety import project_coupled_constraints


def main() -> int:
    node = Node()
    specs = specs_by_name(build_forge_actuator_specs("safe"))
    forwarded = 0
    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] == "INPUT" and event["id"] == "raw_action":
            cmd = JointCommand.from_arrow(event["value"])
            clipped = clip_and_validate_position_command(cmd, specs)
            pos_map = project_coupled_constraints(dict(zip(clipped.name, clipped.position or [])))
            safe_cmd = JointCommand(
                name=list(clipped.name),
                mode=clipped.mode,
                position=[pos_map[n] for n in clipped.name],
            )
            node.send_output("safe_action", safe_cmd.to_arrow())
            forwarded += 1
    print(json.dumps({"summary": "safety_clip_done", "commands_forwarded": forwarded}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
