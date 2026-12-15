#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Minimal camera read test (§9.1): captures RGB frame from MuJoCo scene camera."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SCENE = REPO_ROOT / "assets" / "mjcf" / "scene.xml"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    parser.add_argument("--camera", default="angle", choices=["front", "angle", "side", "top"])
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    parser.add_argument("--save", type=Path, default=None)
    args = parser.parse_args()

    import mujoco

    model = mujoco.MjModel.from_xml_path(str(args.scene))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), args.width)
    model.vis.global_.offheight = max(int(model.vis.global_.offheight), args.height)

    renderer = mujoco.Renderer(model, height=args.height, width=args.width)
    try:
        renderer.update_scene(data, camera=args.camera)
        rgb = renderer.render()
    finally:
        renderer.close()

    if args.save is not None:
        from PIL import Image  # type: ignore

        args.save.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(rgb).save(args.save)

    print(
        json.dumps(
            {
                "ok": True,
                "source": "mujoco_scene",
                "camera": args.camera,
                "shape": list(rgb.shape),
                "dtype": str(rgb.dtype),
                "mean_rgb": [round(float(rgb[:, :, c].mean()), 2) for c in range(3)],
            }
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
