# 03 — End-to-End Workflows (`examples/03_workflows/`)

| Workflow | Simulation (`dataflow.sim.yaml`) | Real Hardware (`dataflow.real.yaml`) |
| --- | --- | --- |
| [`sim_basic_motion/`](sim_basic_motion/README.md) | Dora 1.0.1 + MuJoCo 4.1 26-DOF closed-loop & offline MP4 full-body sweep | — |
| [`real_basic_motion/`](real_basic_motion/README.md) | — | Real bridge read-only template (awaiting physical robot) |
| [`homomorphic_control/`](homomorphic_control/README.md) | Leader → `safety_clip.py` → MuJoCo follower Dora 1.0.1 loop | Bridge template |
| [`vr_teleoperation/`](vr_teleoperation/README.md) | Dual-arm VR teleop simulation template | Bridge template |
