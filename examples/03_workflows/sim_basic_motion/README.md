# Simulation Basic Motion Workflow (`examples/03_workflows/sim_basic_motion/`)

1. **Offline Full-Body 26-DOF MuJoCo Verification & Video**:
```bash
MUJOCO_GL=egl uv run --extra test python examples/03_workflows/sim_basic_motion/run_mujoco_sim.py \
  --record validation_output/cruzr_s2_mujoco_sweep.mp4 \
  --screenshot validation_output/cruzr_s2_preview.png \
  --report validation_output/mujoco_26joint_sweep_report.json
```

2. **Dora 1.0.1 Closed-Loop MuJoCo Workflow**:
```bash
cd examples/03_workflows/sim_basic_motion
dora run dataflow.sim.yaml --stop-after 5s
```
