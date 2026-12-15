---
name: ubtech-cruzr-s2
description: >
  PAOS Forge 2 full-body simulation and driver skill for the UBTECH Cruzr S2
  (cruzr_s2_v1) 26-DOF wheeled dual-arm humanoid robot.
---

# UBTECH Cruzr S2 — PAOS Forge 2 Skill (`ubtech-cruzr-s2`)

## Capabilities & Architecture

- **Robot Model**: UBTECH Cruzr S2 (`cruzr_s2_v1`) — 1.77 m wheeled dual-arm humanoid (`176.8 kg` URDF mass, `15 kg` dual-arm / `7.5 kg` single-arm rated payload).
- **Actuated Degrees of Freedom (26)**:
  - Mobile differential drive (`2`): `driving_wheel_left_joint`, `driving_wheel_right_joint` (`LocomotionCommand(vx, vy, wz)`, `r=0.133 m`, `track=0.540 m`)
  - Coupled 3-DOF lifter + waist yaw (`4`): `lifter_pitch_1/2/3_joint`, `waist_yaw_joint`
  - Head pan/tilt (`2`): `head_yaw_joint`, `head_pitch_joint`
  - Left 7-DOF arm + 6-axis F/T + PGC gripper (`7 + 2`): `L_shoulder_*`, `L_elbow_*`, `L_wrist_*`, `L_finger1/2_joint`
  - Right 7-DOF arm + 6-axis F/T + PGC gripper (`7 + 2`): `R_shoulder_*`, `R_elbow_*`, `R_wrist_*`, `R_finger1/2_joint`
- **Forge 2 Standard Driver**: `robots_ubtech_cruzr_s2` implements `forge_robot.BaseRobotDriver` + `LocomotionRobotDriver` over **Dora 1.0.1** (`forge-msgs 2.2.0` `JointState` / `JointCommand` / `LocomotionCommand`).
- **Backends**: `mock` (offline CI), `mujoco` (live 26-DOF physics in `assets/mjcf/scene.xml`), and `bridge` (TCP JSON hardware bridge template for future physical Cruzr S2 deployment).

## Safety Rules

1. Default hardware profile keeps `output_enabled: false` and `chassis_output_enabled: false`.
2. Coupled lifter upright constraint enforces `|lifter_pitch_1 + lifter_pitch_2 + lifter_pitch_3| <= 0.25 rad`.
3. Single-tick step guard clamps sudden position jumps; `stop()` latches emergency stop immediately.
4. Current verification scope: **Simulation-only** (no physical Cruzr S2 robot connected yet).

## Quick Verification

```bash
# 1. Run full-body 26-DOF MuJoCo verification sweep + MP4
MUJOCO_GL=egl uv run --extra test python examples/03_workflows/sim_basic_motion/run_mujoco_sim.py \
  --record validation_output/cruzr_s2_mujoco_sweep.mp4

# 2. Run Forge 2 / Dora 1.0.1 full-body node test
cd examples/02_dora_tests && dora run dataflow.yaml --stop-after 4s

# 3. Run 15-item Robots acceptance checklist
uv run --extra test python scripts/run_acceptance_check.py --sim-sweep-ok --dora-ok
```
