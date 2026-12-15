# Examples — UBTECH Cruzr S2 (`adapter-robot-ubtech-cruzr-s2`)

Three-layer verification structure following the PhyAgentOS Robot Onboarding Handbook (`Robot接入手册 §9`):

1. [`01_sdk_tests/`](01_sdk_tests/README.md) — Direct driver / SDK minimal tests (read state, single-joint step, dual PGC grippers, differential base twist, emergency stop, safe full-body sweep). Runs in `mock` or `mujoco` mode without real hardware, and enforces `--confirm-real` for future physical bridge bring-up.
2. [`02_dora_tests/`](02_dora_tests/README.md) — Standalone **Dora 1.0.1** node tests wiring `robots-ubtech-cruzr-s2` (`forge-robot 2.0.0`) with `state`, `action`, `locomotion_command`, and synthetic camera topic verification.
3. [`03_workflows/`](03_workflows/README.md) — End-to-end simulation & real-robot workflows:
   - `sim_basic_motion/` — Full-body 26-DOF MuJoCo simulation sweep, MP4 renderer, and Dora 1.0.1 closed-loop workflow.
   - `real_basic_motion/` — Real hardware bridge template (gated read-only by default).
   - `homomorphic_control/` — Leader-follower Dora 1.0.1 simulation pipeline with `safety_clip.py` + real template.
   - `vr_teleoperation/` — Dual-arm VR teleoperation simulation & real templates.
