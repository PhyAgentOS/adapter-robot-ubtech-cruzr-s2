# Validation Log (`adapter-robot-ubtech-cruzr-s2`, PAOS Forge 2)

> **Scope**: Simulation-only verification (`no physical UBTECH Cruzr S2 robot available`). All offline, MuJoCo 4.1, glTF 2.0, and Dora 1.0.1 checks were executed on Linux x86_64.

## 1. Automated Unit, Asset & Release-Line Checks

- `uv lock --check` & `uv sync --frozen --extra test`: verified with `dora-rs==1.0.1`, `forge-robot==2.0.0`, `forge-msgs==2.2.0`, `forge-common==2.1.0`, `mujoco==4.1.0`.
- `uv build`: produces `robots_ubtech_cruzr_s2-2.0.0-py3-none-any.whl` and `.tar.gz`.
- `tests/test_assets.py`, `tests/test_driver.py`, `tests/test_safety.py`: verify 50-file `assets/SHA256SUMS`, 46-STL zero-orphan URDF, 26-actuator MJCF, GLB header, `BaseRobotDriver` + `LocomotionRobotDriver` contracts, coupled lifter upright projection, differential wheel kinematics, step guard, and e-stop latch.
- `scripts/test_release_line.py`: 12/12 passing for PhyAgentOS `Forge 2.x` release line.

## 2. Full-Body 26-DOF MuJoCo 4.1 Simulation Verification

- `assets/mjcf/cruzr_s2.xml` & `assets/mjcf/scene.xml`: `nq=42`, `nu=26`, `ncon=0` at standing standby (`z_min=0.000 m`, height `1.7728 m`, total mass `176.78 kg`).
- `examples/03_workflows/sim_basic_motion/run_mujoco_sim.py`: executes all **26 actuated joints** across **42 stages** (differential drive wheels, coupled upright lifter squat/lift, waist yaw, head pan/tilt, left 7-DOF arm + PGC gripper, right 7-DOF arm + PGC gripper, coordinated dual-arm finale, **`total_collision_steps = 0`**) and renders `1280×720@30fps` H.264 MP4 (`25.2 s`, `cruzr_s2_mujoco_sweep.mp4`) + preview screenshot (`cruzr_s2_preview.png`).

## 3. Three-Layer Examples & Dora 1.0.1 Workflows

- `examples/01_sdk_tests/`: `read_state.py`, `move_single_joint.py`, `gripper_open_close.py`, `base_locomotion.py`, `safety_stop.py`, `joint_range_sweep.py` verified against `mujoco` / `mock` backends.
- `examples/02_dora_tests/dataflow.yaml`: real `robots_ubtech_cruzr_s2` Forge 2 node (`forge_robot.run_dora_robot_node`) tested under **Dora 1.0.1** (`state`, `action`, `locomotion_command`, `camera_topic`).
- `examples/03_workflows/sim_basic_motion/dataflow.sim.yaml` & `examples/03_workflows/homomorphic_control/dataflow.sim.yaml`: verified closed-loop under **Dora 1.0.1** + MuJoCo 4.1.
