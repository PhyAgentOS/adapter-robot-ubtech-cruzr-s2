# 01 — SDK / Driver Minimal Tests (`examples/01_sdk_tests/`)

Standalone driver scripts that bypass Dora to verify `CruzrS2Driver` (`mock`, `mujoco`, or future `bridge` backend):

- `read_state.py` — Read 26-DOF full-body `JointState` samples (always read-only).
- `move_single_joint.py` — Small safe step on a single joint (e.g. `head_yaw_joint` or `L_elbow_roll_joint`).
- `gripper_open_close.py` — Open / close both left and right PGC parallel grippers (`L_finger1/2`, `R_finger1/2`).
- `camera_read.py` — Capture an RGB frame from the MuJoCo scene camera (`front`/`angle`/`side`/`top`).
- `base_locomotion.py` — Exercise `LocomotionCommand(vx, vy, wz)` differential-drive wheel mapping.
- `safety_stop.py` — Verify emergency stop latch blocks subsequent joint and base commands.
- `joint_range_sweep.py` — Safe-range sweep across all 26 full-body joints (requires `--confirm-real` on `bridge` backend).

Example:
```bash
uv run --extra test python examples/01_sdk_tests/read_state.py --backend mujoco --samples 3
uv run --extra test python examples/01_sdk_tests/move_single_joint.py --backend mujoco --joint L_elbow_roll_joint --delta -0.10
uv run --extra test python examples/01_sdk_tests/gripper_open_close.py --backend mujoco
uv run --extra test python examples/01_sdk_tests/base_locomotion.py --backend mujoco
uv run --extra test python examples/01_sdk_tests/safety_stop.py --backend mock
```
