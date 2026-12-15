# Changelog

## 2.0.0 (2026-12-15)

- Initial **PAOS Forge 2** full-body 26-DOF onboarding release for **UBTECH Cruzr S2** (`cruzr_s2_v1`):
  - Archived `assets/urdf/cruzr_s2_v1.urdf` + 46 referenced STL meshes (pruned 13 unused bipedal leg/orphan STLs), physics-tuned 26-actuator `assets/mjcf/cruzr_s2.xml` + studio `assets/mjcf/scene.xml`, glTF 2.0 `assets/glb/cruzr_s2.glb`, and `assets/SHA256SUMS`.
  - Implemented `CruzrS2Driver` (`forge_robot.BaseRobotDriver` + `LocomotionRobotDriver`) on `dora-rs==1.0.1`, `forge-robot==2.0.0`, `forge-msgs==2.2.0`, `forge-common==2.1.0` with `mock`, `mujoco`, and `bridge` transports, coupled upright lifter guard, differential drive kinematics, step guard, and e-stop latch.
  - Added 3-layer runnable `examples/` (`01_sdk_tests/`, `02_dora_tests/`, `03_workflows/`), full-body 26-DOF MuJoCo verification sweep & MP4 renderer (`run_mujoco_sim.py`), Forge 2 `skill-template/` (`SKILL.md`, `skill.yaml`), 13-section bilingual READMEs, 15-item acceptance checker (`scripts/run_acceptance_check.py`), and PhyAgentOS `Forge 2.x` CI & release workflows.
