#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Self-contained bundle verification for `robots_ubtech_cruzr_s2`."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--app-dir", type=Path, default=None)
    args = parser.parse_args()
    if args.app_dir is not None and str(args.app_dir) not in sys.path:
        sys.path.insert(0, str(args.app_dir))

    from robots_ubtech_cruzr_s2 import __version__
    from robots_ubtech_cruzr_s2.config import load_config
    from robots_ubtech_cruzr_s2.driver import CruzrS2Driver
    from robots_ubtech_cruzr_s2.tool_endpoint import CruzrS2ToolService, create_cruzr_binding

    cfg = load_config(overrides={"backend": "mujoco", "output_enabled": False})
    drv = CruzrS2Driver(config=cfg, auto_connect=True)
    try:
        st = drv.get_state()
        assert len(st.name) == 26
        svc = CruzrS2ToolService(drv)
        binding = create_cruzr_binding(svc)
        ops = [op.name for op in binding.handler.descriptor.operations]
        print(json.dumps({"ok": True, "version": __version__, "backend": "mujoco", "dof": len(st.name), "ops": ops}))
    finally:
        drv.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
