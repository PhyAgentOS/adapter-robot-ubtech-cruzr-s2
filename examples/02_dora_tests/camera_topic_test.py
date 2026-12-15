#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Synthetic RGB camera topic test node for Dora 1.x image pipeline checks."""

from __future__ import annotations

import json

import numpy as np
import pyarrow as pa
from dora import Node


def main() -> int:
    node = Node()
    frames = 0
    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] == "INPUT" and event["id"] == "tick":
            frames += 1
            img = np.zeros((64, 64, 3), dtype=np.uint8)
            img[:, :, 1] = (frames * 25) % 255
            node.send_output("image", pa.array(img.reshape(-1)), metadata={"height": 64, "width": 64, "encoding": "rgb8"})
            if frames <= 3:
                print(json.dumps({"event": "camera_topic_frame", "frame": frames, "shape": [64, 64, 3]}), flush=True)
    print(json.dumps({"summary": "camera_topic_done", "frames": frames}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
