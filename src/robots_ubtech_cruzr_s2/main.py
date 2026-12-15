#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""CLI and Forge 2.x Dora node entrypoint for UBTECH Cruzr S2."""

from __future__ import annotations

import argparse
import json
import logging
import signal
import sys
from pathlib import Path

from robots_ubtech_cruzr_s2 import __version__
from robots_ubtech_cruzr_s2.config import load_config
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver


def _install_signal_handlers(driver: CruzrS2Driver) -> None:
    def _handle(signum: int, _frame: object) -> None:
        print(f"[robots-ubtech-cruzr-s2] signal {signum} received; disconnecting", flush=True)
        driver.disconnect()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, _handle)
    signal.signal(signal.SIGTERM, _handle)


def _cmd_run(args: argparse.Namespace) -> int:
    from forge_robot import run_dora_robot_node

    overrides = {}
    if args.backend:
        overrides["backend"] = args.backend
    if args.enable_output:
        overrides["output_enabled"] = True
    if args.enable_chassis:
        overrides["chassis_output_enabled"] = True

    cfg = load_config(config_path=args.config, overrides=overrides)
    driver = CruzrS2Driver(config=cfg, auto_connect=True)
    _install_signal_handlers(driver)
    print(
        f"[robots-ubtech-cruzr-s2] running Dora node | version={__version__} "
        f"backend={cfg.backend} joints={len(driver.joint_order)} "
        f"output_enabled={cfg.output_enabled} chassis_output_enabled={cfg.chassis_output_enabled}",
        flush=True,
    )
    try:
        return int(
            run_dora_robot_node(
                driver,
                joint_order=driver.joint_order,
                is_follower=bool(cfg.output_enabled or cfg.chassis_output_enabled),
                debug=bool(args.debug),
            )
        )
    finally:
        driver.disconnect()


def _cmd_probe(args: argparse.Namespace) -> int:
    overrides = {"backend": args.backend} if args.backend else {}
    cfg = load_config(config_path=args.config, overrides=overrides)
    driver = CruzrS2Driver(config=cfg, auto_connect=True)
    try:
        state = driver.get_state()
        payload = {
            "ok": True,
            "version": __version__,
            "backend": cfg.backend,
            "joint_count": len(state.name),
            "name": list(state.name),
            "position": [round(float(x), 5) for x in state.position],
            "velocity": [round(float(x), 5) for x in (state.velocity or [])],
            "effort": [round(float(x), 5) for x in (state.effort or [])],
        }
        print(json.dumps(payload, indent=2))
        return 0
    finally:
        driver.disconnect()


def main(argv: list[str] | None = None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    parser = argparse.ArgumentParser(
        prog="robots-ubtech-cruzr-s2",
        description="PhyAgentOS Forge 2 full-body Dora robot node for UBTECH Cruzr S2",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    parser.add_argument("--config", type=Path, default=None, help="YAML configuration file")
    parser.add_argument("--backend", choices=["mock", "mujoco", "bridge"], default=None)
    parser.add_argument("--enable-output", action="store_true", help="Enable joint command output")
    parser.add_argument("--enable-chassis", action="store_true", help="Enable mobile base twist output")
    parser.add_argument("--debug", action="store_true")

    sub = parser.add_subparsers(dest="command")
    p_run = sub.add_parser("run", help="Run the Forge 2 Dora robot node (default)")
    p_run.add_argument("--config", type=Path, default=None)
    p_run.add_argument("--backend", choices=["mock", "mujoco", "bridge"], default=None)
    p_run.add_argument("--enable-output", action="store_true")
    p_run.add_argument("--enable-chassis", action="store_true")
    p_run.add_argument("--debug", action="store_true")

    p_probe = sub.add_parser("probe", help="Connect read-only and dump 26-DOF JointState JSON")
    p_probe.add_argument("--config", type=Path, default=None)
    p_probe.add_argument("--backend", choices=["mock", "mujoco", "bridge"], default=None)

    p_tools = sub.add_parser("serve-tools", help="Run Forge 2 Gateway ToolEndpoint (robot.ubtech_cruzr_s2)")
    p_tools.add_argument("--config", type=Path, default=None)
    p_tools.add_argument("--backend", choices=["mock", "mujoco", "bridge"], default=None)
    p_tools.add_argument("--enable-output", action="store_true")
    p_tools.add_argument("--enable-chassis", action="store_true")

    args = parser.parse_args(argv)
    if args.command == "probe":
        return _cmd_probe(args)
    if args.command == "serve-tools":
        from robots_ubtech_cruzr_s2.tool_endpoint import run_tool_endpoint_node

        overrides = {}
        if args.backend:
            overrides["backend"] = args.backend
        if args.enable_output:
            overrides["output_enabled"] = True
        if args.enable_chassis:
            overrides["chassis_output_enabled"] = True
        cfg = load_config(config_path=args.config, overrides=overrides)
        return run_tool_endpoint_node(cfg)
    return _cmd_run(args)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
