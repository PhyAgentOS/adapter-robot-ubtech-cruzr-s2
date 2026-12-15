# UBTECH Cruzr S2 (`cruzr_s2_v1`) — Acceptance Report (`Robots接入验收`)

Reference standards: **Robot Onboarding Handbook (`Robot接入手册 §12`)** & **Robots Acceptance Spec (`Robots接入验收`)**.
Target stack: **PAOS Forge 2** (`dora-rs==1.0.1`, `forge-robot==2.0.0`, `forge-msgs==2.2.0`, `forge-common==2.1.0`, `mujoco==4.1.0`).
Hardware status: **Simulation-only onboarding** (`未接入真机` — graded strictly identically to the official A1/H2 simulation-only reference examples in `Robots接入验收.pdf`).

Legend: `[✓]` Passed & verified · `[ ]` Not passed yet (reason documented below, per `Robots接入验收` spec).

## 15-Item Acceptance Checklist

| # | Acceptance Item | Status | Evidence / Reason |
| --- | --- | --- | --- |
| 1 | 厂商资料和资产文件已归档 | `[✓]` | `assets/urdf/cruzr_s2_v1.urdf`, 46 referenced STLs (`43.1 MB`, 13 unused leg STLs pruned), `assets/mjcf/{cruzr_s2,scene}.xml`, `assets/glb/cruzr_s2.glb`, `assets/SHA256SUMS` (50/50 verified), `THIRD_PARTY_NOTICES.md`. |
| 2 | joint 数量、名称、顺序、单位、限位、零位、正方向已记录 | `[✓]` | `docs/joint_table.md`, `config/robot.example.yaml`, `config/hardware_manifest.yaml`, `README.md` §3 / `README_zh.md` §3 (all 26 actuated + 16 passive joints). |
| 3 | SDK 最小测试可读取状态 | `[ ]` | **未接入真机** (`examples/01_sdk_tests/read_state.py` & `camera_read.py` verified on `mock`/`mujoco` backends; awaiting physical robot). |
| 4 | SDK 最小测试可安全下发单关节动作 | `[ ]` | **未接入真机** (`examples/01_sdk_tests/move_single_joint.py` verified on `mujoco` with `--confirm-real` gate; awaiting physical robot). |
| 5 | 末端执行器可控制 | `[ ]` | **未接入真机** (`examples/01_sdk_tests/gripper_open_close.py` verified on dual PGC grippers in MuJoCo; awaiting physical robot). |
| 6 | 仿真模型可加载，joint 顺序和运动方向正确 | `[✓]` | MuJoCo 4.1 loads `cruzr_s2.xml` & `scene.xml` (`nq=42, nu=26, ncon=0` at standby); `tests/test_assets.py` verifies all 26 joint names/order, 46 zero-orphan meshes, and GLB header. |
| 7 | 仿真中所有 joint 可完成最小角度、最大角度、归零测试 | `[✓]` | `examples/03_workflows/sim_basic_motion/run_mujoco_sim.py` sweeps all **26/26 actuated joints** (`min -> max -> zero/standby`, zero self-collisions `total_collision_steps=0`) and renders `1280×720@30fps` H.264 MP4 (`cruzr_s2_mujoco_sweep.mp4`). |
| 8 | 真机中所有 joint 可完成安全范围内的最小角度、最大角度、归零测试 | `[ ]` | **未接入真机** (`examples/01_sdk_tests/joint_range_sweep.py` ready with `--confirm-real`; awaiting physical robot). |
| 9 | Forge robot driver 可稳定读取状态并下发动作 | `[✓]` | `CruzrS2Driver` implements `forge_robot.BaseRobotDriver` + `LocomotionRobotDriver` (26 DOF + differential drive, coupled lifter guard, step guard, e-stop); `tests/test_driver.py` & `tests/test_safety.py` pass on `mock` and `mujoco`. |
| 10 | Dora 节点测试通过 | `[✓]` | `examples/02_dora_tests/dataflow.yaml` (`robot_state_publisher`, `robot_action_subscriber`, `end_effector_test`, `camera_topic_test`) passed under **Dora 1.0.1** + `forge-robot 2.0.0`. |
| 11 | 仿真 workflow 和真机 workflow 均可运行 | `[ ]` | **未接入真机**（仿真 workflow `sim_basic_motion/dataflow.sim.yaml` 已在 Dora 1.0.1 + MuJoCo 4.1 跑通；真机 `real_basic_motion/dataflow.real.yaml` 待真机到位后验证）. |
| 12 | 同构控制在仿真和真机中姿态一致 | `[ ]` | **未接入真机**（仿真 `homomorphic_control/dataflow.sim.yaml` + `safety_clip.py` 已在 Dora 1.0.1 跑通；真机姿态一致性待真机到位后验证）. |
| 13 | VR 遥操在仿真和真机中方向、缩放、末端姿态符合预期 | `[ ]` | **未接入真机 / 无 VR 设备**（已提供 `config/vr.example.yaml` 及仿真/真机模板）. |
| 14 | MDH、rotation、scale、t_ee 已记录来源、标定方法和验证结果 | `[✓]` | Documented in `docs/mdh.md` and `config/vr.example.yaml` (full 26-DOF chain, 10° shoulder cant, `t_ee=[0, 0, 0.22048] m`, differential base geometry; VR `rotation`/`scale` templates & provenance recorded). |
| 15 | 所有资产、代码、配置、参数和示例均已提交并记录使用方式 | `[✓]` | All assets (50/50 SHA256), Forge 2 code, configs, 3-layer examples, 13-section bilingual READMEs, `skill-template/SKILL.md`, `uv.lock`, and CI/release workflows (`vX.Y.Z (Forge 2.x)`) completed and verified. |

## Summary

- Passed (`[✓]`): **8 / 15** — 100% of all simulation, asset, driver, Dora 1.0.1, MDH, and documentation items
- Not passed yet (`[ ]`): **7 / 15** — strictly hardware/VR-dependent items (#3, #4, #5, #8, #11 real half, #12 real parity, #13 VR+real), each documented with reason per `Robots接入验收`
- Failures on executable checks: **0**
