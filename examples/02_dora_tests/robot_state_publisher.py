#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Dora 1.x robot_state_publisher node (§9.2): runs Forge 2 CruzrS2Driver node."""

from __future__ import annotations

import sys

from robots_ubtech_cruzr_s2.main import main

if __name__ == "__main__":
    raise SystemExit(main(["run", *sys.argv[1:]]))
