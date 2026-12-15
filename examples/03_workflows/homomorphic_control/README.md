# Homomorphic Control Workflow (`examples/03_workflows/homomorphic_control/`)

Demonstrates leader → `safety_clip.py` → follower (`cruzr_s2_follower` via MuJoCo backend) full-body 26-DOF pose mirroring under **Dora 1.0.1**:

```bash
cd examples/03_workflows/homomorphic_control
dora run dataflow.sim.yaml --stop-after 4s
```

`dataflow.real.yaml` provides the bridge template once a physical Cruzr S2 unit and master teleoperation rig are deployed.
