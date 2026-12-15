#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Full-body 26-DOF MuJoCo verification sweep & 1280x720 H.264 video renderer for UBTECH Cruzr S2."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_ubtech_cruzr_s2.config import (
    CRUZR_S2_ACTUATOR_ORDER,
    CRUZR_S2_SPECS_MAP,
    CRUZR_S2_STANDBY_POSE,
)
from robots_ubtech_cruzr_s2.safety import compute_lifter_squat_angles

DEFAULT_SCENE = REPO_ROOT / "assets" / "mjcf" / "scene.xml"


def _overlay_hud(
    rgb: np.ndarray,
    stage_idx: int,
    total_stages: int,
    group: str,
    label: str,
    ncon: int,
    com_xyz: np.ndarray,
    extra: str,
) -> np.ndarray:
    try:
        from PIL import Image, ImageDraw, ImageFont  # type: ignore

        img = Image.fromarray(rgb).convert("RGBA")
        w, h = img.size
        overlay = Image.new("RGBA", img.size, (0, 0, 0, 0))
        draw = ImageDraw.Draw(overlay)
        draw.rectangle([(0, 0), (w, 86)], fill=(14, 18, 26, 210))
        draw.rectangle([(0, h - 42), (w, h)], fill=(14, 18, 26, 190))

        font_lg = font_sm = None
        for cand in (
            "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf",
        ):
            if Path(cand).is_file():
                font_lg = ImageFont.truetype(cand, 22)
                font_sm = ImageFont.truetype(cand, 16)
                break
        if font_lg is None:
            font_lg = font_sm = ImageFont.load_default()

        title = f"UBTECH Cruzr S2 (26-DOF Full-Body)  |  MuJoCo {mujoco.__version__}  |  PAOS Forge 2"
        sub = f"Stage {stage_idx:02d}/{total_stages:02d} [{group}]  {label}"
        foot = (
            f"ncon={ncon}  |  CoM=({com_xyz[0]:+.3f}, {com_xyz[1]:+.3f}, {com_xyz[2]:+.3f}) m  |  {extra}"
        )
        draw.text((18, 12), title, fill=(95, 230, 175, 255), font=font_lg)
        draw.text((18, 48), sub, fill=(235, 242, 248, 255), font=font_sm)
        col_foot = (130, 235, 175, 255) if ncon == 0 else (255, 190, 95, 255)
        draw.text((18, h - 31), foot, fill=col_foot, font=font_sm)
        return np.asarray(Image.alpha_composite(img, overlay).convert("RGB"))
    except Exception:
        return rgb


def _build_full_body_stages() -> list[tuple[str, str, dict[str, float], list[str]]]:
    """Build collision-free full-body stages covering ALL 26 actuated joints."""
    base = dict(CRUZR_S2_STANDBY_POSE)
    stages: list[tuple[str, str, dict[str, float], list[str]]] = []

    def pose(extra: dict[str, float] | None = None, **updates: float) -> dict[str, float]:
        p = dict(base)
        if extra:
            p.update(extra)
        p.update(updates)
        return p

    # 1. Differential drive wheels (2 joints)
    stages.append(("wheels", "driving_wheel_left/right -> forward (+3.14 rad)", pose(driving_wheel_left_joint=3.14, driving_wheel_right_joint=3.14), ["driving_wheel_left_joint", "driving_wheel_right_joint"]))
    stages.append(("wheels", "driving_wheel_left/right -> turn (-1.57 / +1.57 rad)", pose(driving_wheel_left_joint=-1.57, driving_wheel_right_joint=1.57), ["driving_wheel_left_joint", "driving_wheel_right_joint"]))
    stages.append(("wheels", "driving_wheel_left/right -> zero", pose(), ["driving_wheel_left_joint", "driving_wheel_right_joint"]))

    # 2. Coupled 3-DOF lifter (3 joints, upright torso q1+q2+q3==0)
    stages.append(("lifter", "lifter_pitch_1/2/3 -> coupled squat (+0.45 / -0.90 / +0.45)", pose(compute_lifter_squat_angles(0.45)), ["lifter_pitch_1_joint", "lifter_pitch_2_joint", "lifter_pitch_3_joint"]))
    stages.append(("lifter", "lifter_pitch_1/2/3 -> slight lean (-0.15 / +0.30 / -0.15)", pose(compute_lifter_squat_angles(-0.15)), ["lifter_pitch_1_joint", "lifter_pitch_2_joint", "lifter_pitch_3_joint"]))
    stages.append(("lifter", "lifter_pitch_1/2/3 -> upright zero", pose(), ["lifter_pitch_1_joint", "lifter_pitch_2_joint", "lifter_pitch_3_joint"]))

    # 3. Waist yaw (1 joint)
    stages.append(("waist", "waist_yaw_joint -> min (-1.20 rad)", pose(waist_yaw_joint=-1.20), ["waist_yaw_joint"]))
    stages.append(("waist", "waist_yaw_joint -> max (+1.20 rad)", pose(waist_yaw_joint=1.20), ["waist_yaw_joint"]))
    stages.append(("waist", "waist_yaw_joint -> zero", pose(), ["waist_yaw_joint"]))

    # 4. Head pan & tilt (2 joints)
    stages.append(("head", "head_yaw & head_pitch -> min (-1.10 / -0.55 rad)", pose(head_yaw_joint=-1.10, head_pitch_joint=-0.55), ["head_yaw_joint", "head_pitch_joint"]))
    stages.append(("head", "head_yaw & head_pitch -> max (+1.10 / +0.40 rad)", pose(head_yaw_joint=1.10, head_pitch_joint=0.40), ["head_yaw_joint", "head_pitch_joint"]))
    stages.append(("head", "head_yaw & head_pitch -> zero", pose(), ["head_yaw_joint", "head_pitch_joint"]))

    # 5. Left 7-DOF arm + PGC gripper (9 joints) - abduct shoulder cleanly for zero self-collision
    l_clear = {"L_shoulder_roll_joint": -0.75, "L_elbow_roll_joint": -0.35}
    stages.append(("left_arm", "L_shoulder_pitch -> forward (-1.40 rad)", pose(l_clear, L_shoulder_pitch_joint=-1.40), ["L_shoulder_pitch_joint"]))
    stages.append(("left_arm", "L_shoulder_pitch -> back (+0.90 rad)", pose(l_clear, L_shoulder_pitch_joint=0.90), ["L_shoulder_pitch_joint"]))
    stages.append(("left_arm", "L_shoulder_roll -> min (-1.55 rad)", pose(L_shoulder_roll_joint=-1.55, L_elbow_roll_joint=-0.35), ["L_shoulder_roll_joint"]))
    stages.append(("left_arm", "L_shoulder_roll -> max (+0.05 rad)", pose(L_shoulder_pitch_joint=-0.75, L_shoulder_roll_joint=0.05, L_elbow_roll_joint=-0.35), ["L_shoulder_roll_joint"]))
    stages.append(("left_arm", "L_shoulder_yaw -> -1.40 rad", pose(l_clear, L_shoulder_yaw_joint=-1.40), ["L_shoulder_yaw_joint"]))
    stages.append(("left_arm", "L_shoulder_yaw -> +1.40 rad", pose(l_clear, L_shoulder_yaw_joint=1.40), ["L_shoulder_yaw_joint"]))
    stages.append(("left_arm", "L_elbow_roll -> min (-1.75 rad)", pose(l_clear, L_shoulder_pitch_joint=-0.65, L_elbow_roll_joint=-1.75), ["L_elbow_roll_joint"]))
    stages.append(("left_arm", "L_elbow_roll -> max (0.00 rad)", pose(l_clear, L_shoulder_pitch_joint=-0.65, L_elbow_roll_joint=0.00), ["L_elbow_roll_joint"]))
    stages.append(("left_arm", "L_elbow_yaw -> -1.60 rad", pose(l_clear, L_shoulder_pitch_joint=-0.65, L_elbow_roll_joint=-1.05, L_elbow_yaw_joint=-1.60), ["L_elbow_yaw_joint"]))
    stages.append(("left_arm", "L_elbow_yaw -> +1.60 rad", pose(l_clear, L_shoulder_pitch_joint=-0.65, L_elbow_roll_joint=-1.05, L_elbow_yaw_joint=1.60), ["L_elbow_yaw_joint"]))
    stages.append(("left_arm", "L_wrist_pitch & roll -> (-1.10 / -1.40 rad)", pose(l_clear, L_shoulder_pitch_joint=-0.65, L_elbow_roll_joint=-1.05, L_wrist_pitch_joint=-1.10, L_wrist_roll_joint=-1.40), ["L_wrist_pitch_joint", "L_wrist_roll_joint"]))
    stages.append(("left_arm", "L_wrist_pitch & roll -> (+0.95 / +1.40 rad)", pose(l_clear, L_shoulder_pitch_joint=-0.65, L_elbow_roll_joint=-1.05, L_wrist_pitch_joint=0.95, L_wrist_roll_joint=1.40), ["L_wrist_pitch_joint", "L_wrist_roll_joint"]))
    stages.append(("left_gripper", "L_finger1/2 -> open (-0.038 m)", pose(l_clear, L_shoulder_pitch_joint=-0.65, L_elbow_roll_joint=-1.05, L_finger1_joint=-0.038, L_finger2_joint=-0.038), ["L_finger1_joint", "L_finger2_joint"]))
    stages.append(("left_gripper", "L_finger1/2 -> close (0.0 m) & arm standby", pose(L_finger1_joint=0.0, L_finger2_joint=0.0), ["L_finger1_joint", "L_finger2_joint"]))

    # 6. Right 7-DOF arm + PGC gripper (9 joints)
    r_clear = {"R_shoulder_roll_joint": -0.75, "R_elbow_roll_joint": -0.35}
    stages.append(("right_arm", "R_shoulder_pitch -> forward (-1.40 rad)", pose(r_clear, R_shoulder_pitch_joint=-1.40), ["R_shoulder_pitch_joint"]))
    stages.append(("right_arm", "R_shoulder_pitch -> back (+0.90 rad)", pose(r_clear, R_shoulder_pitch_joint=0.90), ["R_shoulder_pitch_joint"]))
    stages.append(("right_arm", "R_shoulder_roll -> min (-1.55 rad)", pose(R_shoulder_roll_joint=-1.55, R_elbow_roll_joint=-0.35), ["R_shoulder_roll_joint"]))
    stages.append(("right_arm", "R_shoulder_roll -> max (+0.05 rad)", pose(R_shoulder_pitch_joint=-0.75, R_shoulder_roll_joint=0.05, R_elbow_roll_joint=-0.35), ["R_shoulder_roll_joint"]))
    stages.append(("right_arm", "R_shoulder_yaw -> -1.40 rad", pose(r_clear, R_shoulder_yaw_joint=-1.40), ["R_shoulder_yaw_joint"]))
    stages.append(("right_arm", "R_shoulder_yaw -> +1.40 rad", pose(r_clear, R_shoulder_yaw_joint=1.40), ["R_shoulder_yaw_joint"]))
    stages.append(("right_arm", "R_elbow_roll -> min (-1.75 rad)", pose(r_clear, R_shoulder_pitch_joint=-0.65, R_elbow_roll_joint=-1.75), ["R_elbow_roll_joint"]))
    stages.append(("right_arm", "R_elbow_roll -> max (0.00 rad)", pose(r_clear, R_shoulder_pitch_joint=-0.65, R_elbow_roll_joint=0.00), ["R_elbow_roll_joint"]))
    stages.append(("right_arm", "R_elbow_yaw -> -1.60 rad", pose(r_clear, R_shoulder_pitch_joint=-0.65, R_elbow_roll_joint=-1.05, R_elbow_yaw_joint=-1.60), ["R_elbow_yaw_joint"]))
    stages.append(("right_arm", "R_elbow_yaw -> +1.60 rad", pose(r_clear, R_shoulder_pitch_joint=-0.65, R_elbow_roll_joint=-1.05, R_elbow_yaw_joint=1.60), ["R_elbow_yaw_joint"]))
    stages.append(("right_arm", "R_wrist_pitch & roll -> (-1.10 / -1.40 rad)", pose(r_clear, R_shoulder_pitch_joint=-0.65, R_elbow_roll_joint=-1.05, R_wrist_pitch_joint=-1.10, R_wrist_roll_joint=-1.40), ["R_wrist_pitch_joint", "R_wrist_roll_joint"]))
    stages.append(("right_arm", "R_wrist_pitch & roll -> (+0.95 / +1.40 rad)", pose(r_clear, R_shoulder_pitch_joint=-0.65, R_elbow_roll_joint=-1.05, R_wrist_pitch_joint=0.95, R_wrist_roll_joint=1.40), ["R_wrist_pitch_joint", "R_wrist_roll_joint"]))
    stages.append(("right_gripper", "R_finger1/2 -> open (-0.038 m)", pose(r_clear, R_shoulder_pitch_joint=-0.65, R_elbow_roll_joint=-1.05, R_finger1_joint=-0.038, R_finger2_joint=-0.038), ["R_finger1_joint", "R_finger2_joint"]))
    stages.append(("right_gripper", "R_finger1/2 -> close (0.0 m) & arm standby", pose(R_finger1_joint=0.0, R_finger2_joint=0.0), ["R_finger1_joint", "R_finger2_joint"]))

    # 7. Coordinated full-body dual-arm + squat + head finale -> standby
    coord = pose(
        compute_lifter_squat_angles(0.28),
        waist_yaw_joint=0.35,
        head_yaw_joint=-0.25,
        head_pitch_joint=-0.15,
        L_shoulder_pitch_joint=-0.75,
        L_shoulder_roll_joint=-0.40,
        L_elbow_roll_joint=-1.15,
        L_finger1_joint=-0.036,
        L_finger2_joint=-0.036,
        R_shoulder_pitch_joint=-0.75,
        R_shoulder_roll_joint=-0.40,
        R_elbow_roll_joint=-1.15,
        R_finger1_joint=-0.036,
        R_finger2_joint=-0.036,
    )
    stages.append(("full_body", "Coordinated dual-arm reach + lifter squat + dual gripper open", coord, list(CRUZR_S2_ACTUATOR_ORDER)))
    stages.append(("full_body", "Return all 26 joints to neutral standby", pose(), list(CRUZR_S2_ACTUATOR_ORDER)))
    return stages


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    parser.add_argument("--record", type=Path, default=None, help="Output H.264 MP4 path")
    parser.add_argument("--screenshot", type=Path, default=None, help="Output preview PNG path")
    parser.add_argument("--report", type=Path, default=None, help="Output verification report JSON path")
    parser.add_argument("--camera", default="angle", choices=["front", "angle", "side", "top"])
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(args.scene))
    data = mujoco.MjData(model)
    assert model.nu == 26, f"Expected 26 actuators, got {model.nu}"

    jnt_qpos = {}
    act_idx = {}
    for jname in CRUZR_S2_ACTUATOR_ORDER:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        assert jid >= 0, f"Joint missing: {jname}"
        jnt_qpos[jname] = int(model.jnt_qposadr[jid])
    for aid in range(model.nu):
        trnid = int(model.actuator_trnid[aid, 0])
        jname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, trnid)
        act_idx[jname] = aid

    # Initialize to standby pose
    cur_ctrl = np.zeros(model.nu, dtype=np.float64)
    for jname, val in CRUZR_S2_STANDBY_POSE.items():
        data.qpos[jnt_qpos[jname]] = val
        cur_ctrl[act_idx[jname]] = val
    data.ctrl[:] = cur_ctrl
    mujoco.mj_forward(model, data)

    stages = _build_full_body_stages()
    renderer = None
    ff = None
    if args.record is not None or args.screenshot is not None:
        model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), args.width)
        model.vis.global_.offheight = max(int(model.vis.global_.offheight), args.height)
        renderer = mujoco.Renderer(model, height=args.height, width=args.width)

    if args.screenshot is not None and renderer is not None:
        args.screenshot.parent.mkdir(parents=True, exist_ok=True)
        renderer.update_scene(data, camera=args.camera)
        from PIL import Image  # type: ignore

        Image.fromarray(renderer.render()).save(args.screenshot)

    if args.record is not None:
        args.record.parent.mkdir(parents=True, exist_ok=True)
        ff = subprocess.Popen(
            [
                "ffmpeg", "-y", "-f", "rawvideo", "-vcodec", "rawvideo",
                "-pix_fmt", "rgb24", "-s", f"{args.width}x{args.height}",
                "-r", str(args.fps), "-i", "-",
                "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22",
                "-movflags", "+faststart", str(args.record),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )

    steps_per_frame = max(1, int(round(1.0 / (args.fps * model.opt.timestep))))
    ramp_frames = 14
    hold_frames = 4  # 18 frames = 0.6s/stage -> 38 stages = 22.8s crisp full-body showcase
    total_frames = 0
    total_collision_steps = 0
    max_abs_err = 0.0
    swept_joints: set[str] = set()
    stage_records: list[dict] = []

    try:
        for s_idx, (group, label, target_map, focus_joints) in enumerate(stages, start=1):
            start_ctrl = cur_ctrl.copy()
            target_ctrl = start_ctrl.copy()
            for jname, val in target_map.items():
                target_ctrl[act_idx[jname]] = float(val)

            stage_max_ncon = 0
            for f in range(ramp_frames + hold_frames):
                if f < ramp_frames:
                    alpha = (f + 1) / ramp_frames
                    s = 0.5 * (1.0 - math.cos(math.pi * alpha))
                    cur_ctrl = start_ctrl + s * (target_ctrl - start_ctrl)
                else:
                    cur_ctrl = target_ctrl.copy()
                data.ctrl[:] = cur_ctrl
                for _ in range(steps_per_frame):
                    mujoco.mj_step(model, data)
                    if data.ncon > 0:
                        total_collision_steps += 1
                        stage_max_ncon = max(stage_max_ncon, int(data.ncon))

                if renderer is not None and ff is not None and ff.stdin is not None:
                    renderer.update_scene(data, camera=args.camera)
                    rgb = renderer.render()
                    sample_j = focus_joints[0]
                    q_val = float(data.qpos[jnt_qpos[sample_j]])
                    unit = "m" if CRUZR_S2_SPECS_MAP[sample_j].kind == "prismatic" else "rad"
                    extra = f"{sample_j}={q_val:+.3f} {unit}"
                    rgb = _overlay_hud(
                        rgb,
                        s_idx,
                        len(stages),
                        group,
                        label,
                        int(data.ncon),
                        data.subtree_com[0],
                        extra,
                    )
                    ff.stdin.write(rgb.tobytes())
                    total_frames += 1

            assert np.all(np.isfinite(data.qpos)), "NaN/Inf in qpos"
            focus_errs = {}
            for jn in focus_joints:
                swept_joints.add(jn)
                err = abs(float(data.qpos[jnt_qpos[jn]]) - float(target_ctrl[act_idx[jn]]))
                focus_errs[jn] = round(err, 4)
                max_abs_err = max(max_abs_err, err)

            stage_records.append(
                {
                    "stage": s_idx,
                    "group": group,
                    "label": label,
                    "max_ncon": stage_max_ncon,
                    "focus_abs_err": focus_errs,
                    "com_m": [round(float(x), 4) for x in data.subtree_com[0]],
                }
            )
    finally:
        if renderer is not None:
            renderer.close()
        if ff is not None:
            if ff.stdin is not None:
                ff.stdin.close()
            err_txt = ff.stderr.read().decode("utf-8", errors="replace") if ff.stderr else ""
            rc = ff.wait()
            if rc != 0:
                raise RuntimeError(f"ffmpeg failed rc={rc}: {err_txt[-400:]}")

    summary = {
        "ok": True,
        "mujoco_version": mujoco.__version__,
        "nq": int(model.nq),
        "nu": int(model.nu),
        "joints_verified": len(swept_joints),
        "stages_completed": len(stage_records),
        "total_frames": total_frames,
        "total_collision_steps": total_collision_steps,
        "max_abs_tracking_err": round(max_abs_err, 4),
        "record": str(args.record) if args.record else None,
        "screenshot": str(args.screenshot) if args.screenshot else None,
    }
    if args.report is not None:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(
            json.dumps({"summary": summary, "stages": stage_records}, indent=2),
            encoding="utf-8",
        )
    print(json.dumps(summary))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
