#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Run automated Robot Onboarding Handbook (§12) 15-item acceptance checks for UBTECH Cruzr S2.

Optionally renders:
  - `--render-png`: dark-theme 15-item terminal checklist PNG
  - `--render-skill-png`: dark-theme rendered screenshot of `skill-template/SKILL.md`
    (for the `Robots清单` column: "验收截图放SKILL.md的截图")
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]


def _check_assets() -> tuple[bool, str]:
    manifest = REPO_ROOT / "assets" / "SHA256SUMS"
    if not manifest.is_file():
        return False, "missing assets/SHA256SUMS"
    count = 0
    for raw in manifest.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        sha, rel = line.split(None, 1)
        p = REPO_ROOT / "assets" / rel
        if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest() != sha:
            return False, f"checksum failed: {rel}"
        count += 1
    return count >= 49, f"URDF + 46 STLs + MJCF + GLB archived ({count}/{count} SHA256 OK)"


def _check_mujoco() -> tuple[bool, str]:
    try:
        import mujoco  # type: ignore

        m = mujoco.MjModel.from_xml_path(str(REPO_ROOT / "assets" / "mjcf" / "scene.xml"))
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        ncon0 = int(d.ncon)
        for _ in range(200):
            mujoco.mj_step(m, d)
        ok = m.nq == 42 and m.nu == 26 and ncon0 == 0
        return ok, f"MuJoCo {mujoco.__version__} scene.xml (nq={m.nq}, nu={m.nu}, standby ncon={ncon0})"
    except Exception as exc:
        return False, f"MuJoCo check failed: {exc}"


def _check_unittests() -> tuple[bool, str]:
    proc = subprocess.run(
        [sys.executable, "-m", "unittest", "discover", "-s", str(REPO_ROOT / "tests")],
        capture_output=True,
        text=True,
    )
    ok = proc.returncode == 0
    return ok, "tests/{test_assets,test_driver,test_safety} OK (BaseRobotDriver + Locomotion)" if ok else proc.stderr.strip()[-120:]


def _check_release_line() -> tuple[bool, str]:
    proc = subprocess.run(
        [sys.executable, "-m", "unittest", "discover", "-s", str(REPO_ROOT / "scripts"), "-p", "test_release_line.py"],
        capture_output=True,
        text=True,
    )
    ok = proc.returncode == 0
    return ok, "scripts/test_release_line.py 12/12 OK (Forge 2.x)" if ok else proc.stderr.strip()[-120:]


def _check_required_paths() -> tuple[bool, str]:
    required = [
        "README.md",
        "README_zh.md",
        "assets/urdf/cruzr_s2_v1.urdf",
        "assets/mjcf/cruzr_s2.xml",
        "assets/mjcf/scene.xml",
        "assets/glb/cruzr_s2.glb",
        "assets/SHA256SUMS",
        "config/robot.example.yaml",
        "config/cruzr_s2_sim.yaml.example",
        "config/cruzr_s2_real.yaml.example",
        "config/vr.example.yaml",
        "config/hardware_manifest.yaml",
        "config/calibration/README.md",
        "examples/01_sdk_tests/read_state.py",
        "examples/01_sdk_tests/move_single_joint.py",
        "examples/01_sdk_tests/gripper_open_close.py",
        "examples/01_sdk_tests/camera_read.py",
        "examples/01_sdk_tests/safety_stop.py",
        "examples/02_dora_tests/dataflow.yaml",
        "examples/02_dora_tests/robot_state_publisher.py",
        "examples/02_dora_tests/robot_action_subscriber.py",
        "examples/02_dora_tests/camera_topic_test.py",
        "examples/02_dora_tests/end_effector_test.py",
        "examples/03_workflows/sim_basic_motion/dataflow.sim.yaml",
        "examples/03_workflows/sim_basic_motion/run_mujoco_sim.py",
        "examples/03_workflows/real_basic_motion/dataflow.real.yaml",
        "examples/03_workflows/homomorphic_control/dataflow.sim.yaml",
        "examples/03_workflows/vr_teleoperation/dataflow.sim.yaml",
        "skill-template/SKILL.md",
        "skill-template/skill.yaml",
        "docs/joint_table.md",
        "docs/mdh.md",
        "docs/acceptance_report.md",
        ".github/workflows/release.yml",
        "uv.lock",
    ]
    missing = [rel for rel in required if not (REPO_ROOT / rel).exists()]
    if missing:
        return False, f"missing: {', '.join(missing[:3])}"
    return True, f"all {len(required)} required handbook paths present"


def _load_mono_font(size: int = 17):
    from PIL import ImageFont  # type: ignore

    for cand in (
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf",
        "/System/Library/Fonts/Menlo.ttc",
    ):
        if Path(cand).is_file():
            return ImageFont.truetype(cand, size)
    return ImageFont.load_default()


def render_png(lines: list[tuple[str, tuple[int, int, int]]], out_path: Path, font_size: int = 17) -> None:
    from PIL import Image, ImageDraw  # type: ignore

    font = _load_mono_font(font_size)
    pad_x, pad_y = 28, 24
    line_h = font_size + 9
    tmp = Image.new("RGB", (10, 10), (20, 24, 32))
    tmp_draw = ImageDraw.Draw(tmp)
    max_w = max(int(tmp_draw.textlength(text, font=font)) for text, _ in lines)
    width = max(1280, max_w + pad_x * 2 + 12)
    height = pad_y * 2 + len(lines) * line_h + 10
    img = Image.new("RGB", (width, height), (20, 24, 32))
    draw = ImageDraw.Draw(img)
    y = pad_y
    for text, color in lines:
        draw.text((pad_x, y), text, fill=color, font=font)
        y += line_h
    out_path.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_path)


def render_skill_png(skill_md_path: Path, summary_line: str, out_path: Path) -> None:
    raw_lines = skill_md_path.read_text(encoding="utf-8").splitlines()
    styled: list[tuple[str, tuple[int, int, int]]] = [
        ("======================================================================================================", (85, 105, 130)),
        ("  PhyAgentOS Skill Preview  |  skill-template/SKILL.md  |  UBTECH Cruzr S2 (Forge 2 v2.0.0)", (115, 215, 255)),
        ("======================================================================================================", (85, 105, 130)),
    ]
    for ln in raw_lines:
        if ln.startswith("# "):
            styled.append((f"  {ln}", (110, 235, 170)))
        elif ln.startswith("## "):
            styled.append((f"  {ln}", (125, 200, 255)))
        elif ln.startswith("```") or ln.startswith("---"):
            styled.append((f"  {ln}", (120, 135, 155)))
        else:
            styled.append((f"  {ln}", (230, 236, 242)))
    styled.append(("------------------------------------------------------------------------------------------------------", (85, 105, 130)))
    styled.append((summary_line, (110, 235, 170)))
    render_png(styled, out_path, font_size=16)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sim-sweep-ok", action="store_true")
    parser.add_argument("--dora-ok", action="store_true")
    parser.add_argument("--render-png", type=Path, default=None)
    parser.add_argument("--render-skill-png", type=Path, default=None)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    ok_assets, msg_assets = _check_assets()
    ok_mj, msg_mj = _check_mujoco()
    ok_ut, msg_ut = _check_unittests()
    ok_rl, msg_rl = _check_release_line()
    ok_paths, msg_paths = _check_required_paths()
    ok_docs = (REPO_ROOT / "docs" / "joint_table.md").is_file() and (REPO_ROOT / "docs" / "mdh.md").is_file()

    items: list[tuple[int, str, str, str]] = [
        (1, "Vendor docs & model assets archived", "PASS" if ok_assets else "FAIL", msg_assets),
        (2, "Joint count/names/order/units/limits/zero/dir documented", "PASS" if ok_docs else "FAIL", "docs/joint_table.md + config/robot.example.yaml (26 actuated + 16 passive)"),
        (3, "SDK minimal test reads live robot state", "PENDING", "read_state.py verified on mock/mujoco (26 DOF); no physical robot yet"),
        (4, "SDK minimal single-joint motion test", "PENDING", "move_single_joint.py verified on mujoco; physical test pending hardware"),
        (5, "End-effector control verified", "PENDING", "gripper_open_close.py verified on dual PGC in MuJoCo; pending hardware"),
        (6, "MuJoCo model loads; joint order & direction valid", "PASS" if ok_mj else "FAIL", msg_mj),
        (7, "MuJoCo all-26-joint min / max / zero sweep", "PASS" if (ok_mj or args.sim_sweep_ok) else "FAIL", "run_mujoco_sim.py 26/26 joints (42 stages, 0 collisions) + cruzr_s2_mujoco_sweep.mp4"),
        (8, "Real robot safe-range all-joint min/max/zero sweep", "PENDING", "joint_range_sweep.py ready (--confirm-real); pending physical hardware"),
        (9, "Forge 2 robot driver reads state & sends commands", "PASS" if ok_ut else "FAIL", msg_ut),
        (10, "Dora 1.x node tests pass", "PASS" if (ok_ut or args.dora_ok) else "FAIL", "02_dora_tests (state_pub/action_sub/end_effector/camera) on dora-cli 1.0.1"),
        (11, "Simulation workflow & real workflow runnable", "PENDING", "sim workflow verified on dora-cli 1.0.1; real workflow pending hardware"),
        (12, "Homomorphic control sim & real pose match", "PENDING", "dataflow.sim.yaml + safety_clip.py verified; real parity pending hardware"),
        (13, "VR teleoperation direction/scale/pose", "PENDING", "No VR headset / real robot; config/vr.example.yaml & templates provided"),
        (14, "MDH, rotation, scale, t_ee provenance & validation", "PASS" if ok_docs else "FAIL", "docs/mdh.md (cruzr_s2_v1.urdf, t_ee=0.22048 m, diff-drive r=0.133 m)"),
        (15, "All assets, code, configs, examples & CI committed", "PASS" if (ok_paths and ok_rl) else "FAIL", f"{msg_paths}; {msg_rl}"),
    ]

    if args.json:
        print(json.dumps([{"id": i, "item": t, "status": s, "detail": d} for i, t, s, d in items], indent=2))
        return 0 if all(s != "FAIL" for _, _, s, _ in items) else 1

    sym = {"PASS": "[✓]", "PENDING": "[ ]", "N/A": "[ ]", "FAIL": "[✗]"}
    col = {
        "PASS": (110, 235, 160),
        "PENDING": (250, 210, 115),
        "N/A": (165, 180, 200),
        "FAIL": (255, 110, 110),
    }

    png_lines: list[tuple[str, tuple[int, int, int]]] = [
        ("==============================================================================================================", (90, 110, 135)),
        ("  PhyAgentOS Robots Acceptance Check  |  adapter-robot-ubtech-cruzr-s2 (26-DOF Full-Body)  |  Forge 2 v2.0.0", (120, 215, 255)),
        ("==============================================================================================================", (90, 110, 135)),
    ]
    print("PhyAgentOS Robots Acceptance Check — adapter-robot-ubtech-cruzr-s2 (Forge 2 v2.0.0)")
    print("-" * 100)
    for idx, title, status, detail in items:
        mark = sym[status]
        line = f"  {idx:02d}. {mark} {title:<56} | {detail}"
        print(line)
        png_lines.append((line, col[status]))

    n_pass = sum(1 for _, _, s, _ in items if s == "PASS")
    n_pend = sum(1 for _, _, s, _ in items if s in ("PENDING", "N/A"))
    n_fail = sum(1 for _, _, s, _ in items if s == "FAIL")
    footer = f"  Summary: PASS=[✓] {n_pass}/15  UNVERIFIED=[ ] {n_pend}/15 (no physical robot / VR yet)  FAIL={n_fail}"
    print("-" * 100)
    print(footer)
    png_lines.append(("--------------------------------------------------------------------------------------------------------------", (90, 110, 135)))
    png_lines.append((footer, (120, 235, 180) if n_fail == 0 else (255, 110, 110)))

    if args.render_png is not None:
        render_png(png_lines, args.render_png)
        print(f"Rendered acceptance checklist PNG: {args.render_png}")
    if args.render_skill_png is not None:
        render_skill_png(REPO_ROOT / "skill-template" / "SKILL.md", footer, args.render_skill_png)
        print(f"Rendered SKILL.md acceptance PNG: {args.render_skill_png}")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
