# adapter-robot-ubtech-cruzr-s2

**PAOS Forge 2** full-body robot adapter, MuJoCo 4.1 simulation suite, and Dora 1.x node package for the **UBTECH Cruzr S2** (`cruzr_s2_v1`) 26-DOF wheeled dual-arm humanoid robot.

> [中文文档 (README_zh.md)](README_zh.md) · [Joint Table](docs/joint_table.md) · [Kinematics & MDH](docs/mdh.md) · [Acceptance Report](docs/acceptance_report.md) · [Skill Definition](skill-template/SKILL.md)

---

## 1. Robot Model & Configuration

- **Vendor / Model**: UBTECH Robotics (`优必选`) — **Cruzr S2** (`cruzr_s2_v1`, wheeled dual-arm humanoid)
- **Standing Height / Mass**: `1.7728 m` (`base_link` elevated `+0.133 m` so all wheels rest flush on `z = 0`) / `176.78 kg` (URDF total mass)
- **Rated Payload**: `15 kg` dual-arm / `7.5 kg` single-arm
- **Actuated DOF (26)** + **Passive DOF (16)**: differential base (`2`) + articulated lifter & waist (`4`) + head (`2`) + dual 7-DOF arms (`14`) + dual PGC parallel grippers (`4`) + 16 passive casters/anti-tip rollers
- **Current Stage**: Simulation-only onboarding (`no physical Cruzr S2 unit attached yet`)

## 2. Model Assets

- `assets/urdf/cruzr_s2_v1.urdf` — portable relative mesh URDF (51 joints)
- `assets/meshes/cruzr_s2_v1/` — **46 URDF-referenced STL meshes** (`43.05 MB`; 13 unreferenced bipedal leg/orphan STLs trimmed)
- `assets/mjcf/cruzr_s2.xml` & `assets/mjcf/scene.xml` — 42-joint, **26-actuator** MuJoCo 4.1 model (`implicitfast`, harmonic-drive `armature`/`damping`, 56 adjacent contact exclusions, studio lighting, 4 cameras)
- `assets/glb/cruzr_s2.glb` — standalone glTF 2.0 Y-up visualization model (`scripts/export_glb_from_mjcf.py`)
- `assets/SHA256SUMS` — verify all 50 assets via `(cd assets && sha256sum --check SHA256SUMS)`

## 3. Joint Names, Order, Units, Limits, Zero & Directions

Canonical 26-DOF actuator order (unified SI units: `radians` for revolute, `meters` for prismatic fingers):
- **Wheels (`2`)**: `driving_wheel_left_joint`, `driving_wheel_right_joint` (`±1000 rad`, axis `(0,+1,0)` forward `+X`)
- **Lifter & Waist (`4`)**: `lifter_pitch_1_joint` (`[-1.5708, +1.5708]`), `lifter_pitch_2_joint` (`[-2.618, +2.618]`), `lifter_pitch_3_joint` (`[-1.5708, +1.5708]`), `waist_yaw_joint` (`[-2.9671, +2.9671]`)
- **Head (`2`)**: `head_yaw_joint` (`[-1.658, +1.658]`), `head_pitch_joint` (`[-0.7854, +0.5236]`)
- **Left Arm (`7`)**: `L_shoulder_{pitch,roll,yaw}`, `L_elbow_{roll,yaw}`, `L_wrist_{pitch,roll}`
- **Left Gripper (`2`)**: `L_finger1_joint`, `L_finger2_joint` (safe `[-0.038, 0.0] m`, negative = open)
- **Right Arm (`7`)**: `R_shoulder_{pitch,roll,yaw}`, `R_elbow_{roll,yaw}`, `R_wrist_{pitch,roll}`
- **Right Gripper (`2`)**: `R_finger1_joint`, `R_finger2_joint` (safe `[-0.038, 0.0] m`, negative = open)

Full hardware/safe limits, world axes at `q=0`, torques, and zero poses: see [`docs/joint_table.md`](docs/joint_table.md).

## 4. End-Effectors

- **Force/Torque Sensors**: Left & Right 6-axis F/T flanges (`L_sixforce_link`, `R_sixforce_link`, fixed `0.07712 m` past `*_wrist_roll_link`).
- **Grippers**: Left & Right PGC parallel two-finger grippers (`L_pgc_base_link`, `R_pgc_base_link`), prismatic fingers `L/R_finger1/2_joint` in meters (`0.0 m` = closed, `-0.038 m` = open, max effort `30 N`).
- **Fingertip Offset (`t_ee`)**: `[0.0, 0.0, 0.22048] m` from `*_pgc_base_link` (from `cruzr_s2_v1.urdf`).

## 5. SDK Installation & Connection

```bash
uv sync --frozen --extra test
uv run --extra test python -m unittest discover -s tests -v
```

- **Forge 2 Stack**: Python `3.12`, `dora-rs==1.0.1`, `forge-robot==2.0.0`, `forge-msgs==2.2.0`, `forge-common==2.1.0`, `mujoco>=3.3.0`.
- **Backends** (`config/robot.example.yaml`):
  - `mock`: deterministic offline 26-DOF simulator
  - `mujoco`: in-process live MuJoCo physics (`config/cruzr_s2_sim.yaml.example`)
  - `bridge`: TCP JSON bridge (`192.168.100.10:18080`, `config/cruzr_s2_real.yaml.example`) ready for real Cruzr S2 hardware

## 6. SDK Minimal Test Commands (`examples/01_sdk_tests/`)

```bash
uv run --extra test python examples/01_sdk_tests/read_state.py --backend mujoco --samples 3
uv run --extra test python examples/01_sdk_tests/move_single_joint.py --backend mujoco --joint L_elbow_roll_joint --delta -0.10
uv run --extra test python examples/01_sdk_tests/gripper_open_close.py --backend mujoco
MUJOCO_GL=egl uv run --extra test python examples/01_sdk_tests/camera_read.py --camera angle
uv run --extra test python examples/01_sdk_tests/base_locomotion.py --backend mujoco
uv run --extra test python examples/01_sdk_tests/safety_stop.py --backend mock
uv run --extra test python examples/01_sdk_tests/joint_range_sweep.py --backend mock
```

## 7. Dora Node Test Commands (`examples/02_dora_tests/`)

Runs all four §9.2 handbook nodes (`robot_state_publisher`, `robot_action_subscriber`, `end_effector_test`, `camera_topic_test`) under **Dora 1.0.1**:

```bash
cd examples/02_dora_tests
dora run dataflow.yaml --stop-after 4s
```

## 8. Simulation Workflow Commands (`examples/03_workflows/sim_basic_motion/`)

```bash
# 1. Offline 26-DOF all-joint min/max/zero sweep + 1280x720 H.264 MP4 (zero collisions)
MUJOCO_GL=egl uv run --extra test python examples/03_workflows/sim_basic_motion/run_mujoco_sim.py \
  --record validation_output/cruzr_s2_mujoco_sweep.mp4 \
  --screenshot validation_output/cruzr_s2_preview.png \
  --report validation_output/mujoco_26joint_sweep_report.json

# 2. Dora 1.0.1 closed-loop MuJoCo workflow
cd examples/03_workflows/sim_basic_motion
dora run dataflow.sim.yaml --stop-after 4s
```

## 9. Real-Robot Workflow Commands (`examples/03_workflows/real_basic_motion/`)

Template ready for future physical Cruzr S2 bring-up (defaults to read-only `output_enabled: false`, `chassis_output_enabled: false`):

```bash
cd examples/03_workflows/real_basic_motion
dora run dataflow.real.yaml
```

## 10. Homomorphic Control & VR Teleoperation Commands

```bash
# Homomorphic control simulation (leader -> safety_clip -> MuJoCo follower)
(cd examples/03_workflows/homomorphic_control && dora run dataflow.sim.yaml --stop-after 4s)

# VR teleoperation simulation template (replace vr_pose_source with OpenXR IK node)
(cd examples/03_workflows/vr_teleoperation && dora run dataflow.sim.yaml --stop-after 4s)
```

Real-hardware templates: `examples/03_workflows/homomorphic_control/dataflow.real.yaml` and `examples/03_workflows/vr_teleoperation/dataflow.real.yaml`.

## 11. VR Parameter Provenance & Calibration Method

All MDH link offsets, 10° shoulder cant, differential wheelbase (`r=0.133 m, track=0.540 m`), PGC fingertip offset `t_ee = [0.0, 0.0, 0.22048] m`, and OpenXR `rotation` / `scale` template matrices are documented in [`docs/mdh.md`](docs/mdh.md) and [`config/vr.example.yaml`](config/vr.example.yaml). Site calibration files belong in `config/calibration/`.

## 12. Safety Guidelines & Emergency Stop

See [`SAFETY.md`](SAFETY.md):
- Real hardware templates enforce `output_enabled: false` and `chassis_output_enabled: false` by default.
- Coupled lifter guard projects `|lifter_pitch_1 + lifter_pitch_2 + lifter_pitch_3| <= 0.25 rad` to keep the 177 kg torso upright.
- Finite checks, safe soft-limit clipping (`forge_robot.ActuatorSpec`), and per-step clamping prevent abrupt motion.
- Calling `driver.stop()` immediately halts commands and latches an emergency stop; physical bring-up requires a cleared cell and human operator on the physical E-stop.

## 13. Known Limitations

- **No physical Cruzr S2 unit yet**: Real-robot SDK tests (#3, #4, #5, #8), real workflow (#11), live FK cross-check, and real homomorphic parity (#12) are honestly marked `[ ]` in [`docs/acceptance_report.md`](docs/acceptance_report.md) pending physical hardware arrival.
- **No VR headset on site**: VR teleoperation (#13) is provided as simulation/config templates only.
- **Automated acceptance check**: `uv run --extra test python scripts/run_acceptance_check.py --sim-sweep-ok --dora-ok`.
