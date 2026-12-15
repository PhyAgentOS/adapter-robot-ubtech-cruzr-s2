# adapter-robot-ubtech-cruzr-s2

**优必选（UBTECH）Cruzr S2**（`cruzr_s2_v1`）26 自由度全尺寸轮式双臂人形机器人的 **PAOS Forge 2** 全身接入仓库，包含标准化模型资产、MuJoCo 4.1 仿真套件、`forge-robot 2.0` 标准驱动、三层示例与验收工具。

> [English README](README.md) · [关节参数表](docs/joint_table.md) · [运动学与 MDH](docs/mdh.md) · [15 项验收报告](docs/acceptance_report.md) · [Skill 定义](skill-template/SKILL.md)

---

## 1. 机器人型号和构型说明

- **厂商与型号**：优必选（UBTECH）**Cruzr S2**（`cruzr_s2_v1`，轮式双臂人形机器人）
- **站立高度与整机质量**：站立高度 `1.7728 m`（`base_link` 抬高 `+0.133 m` 使轮底贴合 `z = 0`）；URDF 总质量 `176.78 kg`
- **额定负载**：双臂 `15 kg`（单臂 `7.5 kg`）
- **全身构型**：26 个可驱动关节（2 差速轮 + 3 升降俯仰 + 1 腰部偏航 + 2 头部 + 2×7 双臂 + 2×2 双 PGC 夹爪）+ 16 个从动万向/防倾轮
- **当前阶段**：纯仿真接入验证（现场暂未配备物理真机）

## 2. 资产文件说明

- `assets/urdf/cruzr_s2_v1.urdf`：相对路径可移植 URDF（51 关节）
- `assets/meshes/cruzr_s2_v1/`：**46 个 URDF 实际引用的 STL 网格**（`43.05 MB`，已清理 13 个未引用的双足腿部/冗余 STL，省去 `10.1 MB`）
- `assets/mjcf/cruzr_s2.xml` 与 `assets/mjcf/scene.xml`：42 关节、**26 执行器** MuJoCo 4.1 模型（`implicitfast`、谐波阻尼/电枢惯量、56 组邻接排除、四机位渲染场景）
- `assets/glb/cruzr_s2.glb`：glTF 2.0 Y-up 独立可视化模型（`scripts/export_glb_from_mjcf.py` 导出）
- `assets/SHA256SUMS`：全部 50 个资产文件校验清单，执行 `(cd assets && sha256sum --check SHA256SUMS)` 校验

## 3. joint 名称、顺序、单位、范围、零位和正方向

统一采用 SI 单位（旋转关节 `radians`，平行夹爪 `meters`），26 轴标准顺序如下：
- **底盘驱动轮（2）**：`driving_wheel_left_joint`、`driving_wheel_right_joint`（`±1000 rad`，轴 `(0,+1,0)`，正向滚向 `+X`）
- **三段升降与腰部（4）**：`lifter_pitch_1_joint`（`±1.5708`）、`lifter_pitch_2_joint`（`±2.618`）、`lifter_pitch_3_joint`（`±1.5708`）、`waist_yaw_joint`（`±2.9671`）
- **头部（2）**：`head_yaw_joint`（`±1.658`）、`head_pitch_joint`（`[-0.7854, +0.5236]`）
- **左臂（7）**：`L_shoulder_{pitch,roll,yaw}`、`L_elbow_{roll,yaw}`、`L_wrist_{pitch,roll}`
- **左夹爪（2）**：`L_finger1_joint`、`L_finger2_joint`（安全行程 `[-0.038, 0.0] m`，负值张开）
- **右臂（7）**：`R_shoulder_{pitch,roll,yaw}`、`R_elbow_{roll,yaw}`、`R_wrist_{pitch,roll}`
- **右夹爪（2）**：`R_finger1_joint`、`R_finger2_joint`（安全行程 `[-0.038, 0.0] m`，负值张开）

完整限位、力矩、世界系轴向、零位定义与 16 个从动轮详见 [`docs/joint_table.md`](docs/joint_table.md)。

## 4. 末端执行器说明

- **六维力传感器**：左右腕部均配六维力传感器法兰（`L_sixforce_link` / `R_sixforce_link`，距 `*_wrist_roll_link` `0.07712 m`）
- **双 PGC 平行夹爪**：`L_pgc_base_link` / `R_pgc_base_link`，滑动关节 `L/R_finger1/2_joint` 单位为 `meters`（`0.0 m` 闭合、`-0.038 m` 张开，最大推力 `30 N`）
- **末端外参（`t_ee`）**：`[0.0, 0.0, 0.22048] m`（自 `*_pgc_base_link` 到指尖，取自 `cruzr_s2_v1.urdf`）

## 5. SDK 安装和连接方式

```bash
uv sync --frozen --extra test
uv run --extra test python -m unittest discover -s tests -v
```

- **Forge 2 依赖基线**：Python `3.12`、`dora-rs==1.0.1`、`forge-robot==2.0.0`、`forge-msgs==2.2.0`、`forge-common==2.1.0`、`mujoco>=3.3.0`
- **连接后端**（[`config/robot.example.yaml`](config/robot.example.yaml)）：
  - `mock`：离线确定性 26 轴仿真后端
  - `mujoco`：进程内实时 MuJoCo 物理后端（[`config/cruzr_s2_sim.yaml.example`](config/cruzr_s2_sim.yaml.example)）
  - `bridge`：真机 TCP JSON 桥接后端（`192.168.100.10:18080`，[`config/cruzr_s2_real.yaml.example`](config/cruzr_s2_real.yaml.example)）

## 6. SDK 最小测试命令（`examples/01_sdk_tests/`）

```bash
uv run --extra test python examples/01_sdk_tests/read_state.py --backend mujoco --samples 3
uv run --extra test python examples/01_sdk_tests/move_single_joint.py --backend mujoco --joint L_elbow_roll_joint --delta -0.10
uv run --extra test python examples/01_sdk_tests/gripper_open_close.py --backend mujoco
MUJOCO_GL=egl uv run --extra test python examples/01_sdk_tests/camera_read.py --camera angle
uv run --extra test python examples/01_sdk_tests/base_locomotion.py --backend mujoco
uv run --extra test python examples/01_sdk_tests/safety_stop.py --backend mock
uv run --extra test python examples/01_sdk_tests/joint_range_sweep.py --backend mock
```

## 7. Dora 节点测试命令（`examples/02_dora_tests/`）

完整包含手册 §9.2 四个节点（`robot_state_publisher`、`robot_action_subscriber`、`end_effector_test`、`camera_topic_test`）：

```bash
cd examples/02_dora_tests
dora run dataflow.yaml --stop-after 4s
```

## 8. 仿真 workflow 启动命令（`examples/03_workflows/sim_basic_motion/`）

```bash
# 1. 离线全 26 轴 min/max/zero 扫描 + 1280x720 H.264 视频（零自碰撞）
MUJOCO_GL=egl uv run --extra test python examples/03_workflows/sim_basic_motion/run_mujoco_sim.py \
  --record validation_output/cruzr_s2_mujoco_sweep.mp4 \
  --screenshot validation_output/cruzr_s2_preview.png \
  --report validation_output/mujoco_26joint_sweep_report.json

# 2. Dora 1.0.1 MuJoCo 闭环仿真 workflow
cd examples/03_workflows/sim_basic_motion
dora run dataflow.sim.yaml --stop-after 4s
```

## 9. 真机 workflow 启动命令（`examples/03_workflows/real_basic_motion/`）

已预置真机桥接模板（默认只读安全锁 `output_enabled: false`、`chassis_output_enabled: false`），待真机到位后启动：

```bash
cd examples/03_workflows/real_basic_motion
dora run dataflow.real.yaml
```

## 10. 同构控制和 VR 遥操启动命令

```bash
# 同构控制仿真链路（leader -> safety_clip -> MuJoCo follower）
(cd examples/03_workflows/homomorphic_control && dora run dataflow.sim.yaml --stop-after 4s)

# VR 遥操仿真模板（接入 OpenXR IK 节点即可驱动真机/仿真）
(cd examples/03_workflows/vr_teleoperation && dora run dataflow.sim.yaml --stop-after 4s)
```

真机模板位于 `examples/03_workflows/homomorphic_control/dataflow.real.yaml` 与 `examples/03_workflows/vr_teleoperation/dataflow.real.yaml`。

## 11. VR 参数来源和标定方法

完整的 MDH/连杆偏置、双臂 10° 肩部外倾、差速底盘参数（`r=0.133 m, track=0.540 m`）、`t_ee = [0.0, 0.0, 0.22048] m` 及 OpenXR `rotation` / `scale` 映射矩阵来源与标定说明见 [`docs/mdh.md`](docs/mdh.md) 和 [`config/vr.example.yaml`](config/vr.example.yaml)。现场标定结果存放于 `config/calibration/`。

## 12. 安全注意事项和急停方式

详见 [`SAFETY.md`](SAFETY.md)：
- 真机配置默认关闭 `output_enabled: false` 与 `chassis_output_enabled: false`。
- 升降机构强制执行耦合直立约束 `|lifter_pitch_1 + lifter_pitch_2 + lifter_pitch_3| <= 0.25 rad`，防止 177 kg 整机倾倒。
- 内置有限值校验、安全软限位裁剪（`forge_robot.ActuatorSpec`）与单步位移限幅。
- 调用 `driver.stop()` 立即归零速度并锁存急停状态；真机联调前必须清场并由现场人员手握物理急停开关。

## 13. 已知限制

- **暂无物理真机**：涉及真机的验收项（#3、#4、#5、#8、#11 真机部分、#12 真机一致性）在 [`docs/acceptance_report.md`](docs/acceptance_report.md) 中均如实标为 `[ ] 未接入真机`，待真机到位后补验。
- **暂无 VR 设备**：VR 遥操（#13）当前仅提供配置文件与仿真/真机模板。
- **自动验收命令**：`uv run --extra test python scripts/run_acceptance_check.py --sim-sweep-ok --dora-ok`。
